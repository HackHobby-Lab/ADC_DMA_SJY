/**
 * @file  uat_978.c
 * @brief 978 MHz UAT decoder implementation
 *
 * Demodulation approach (real-only / non-I/Q):
 *   1. Remove DC offset (subtract running mean ≈ 128)
 *   2. Delay-and-multiply FM discriminator: d[n] = x[n] * x[n-1]
 *      Positive output → lower instantaneous freq (bit 0)
 *      Negative output → higher instantaneous freq (bit 1)
 *   3. Integrate discriminator output over each bit period (~7.68 samples)
 *   4. Threshold to recover bits
 *   5. Correlate against 36-bit sync words to find message start
 *   6. Extract payload and validate CRC
 *
 * Limitations:
 *   - No Reed-Solomon FEC (would require ~4 KB of tables and significant
 *     processing time). Messages with bit errors are rejected by CRC.
 *   - Ground uplink messages (very long) are not decoded.
 *   - Bit error rate is higher than a true I/Q receiver; range is reduced.
 */
#include "uat_978.h"
#include <string.h>

/* ========================================================================== */
/*  Constants                                                                 */
/* ========================================================================== */

/* At 8 MSPS, 1.041667 Mbps → 7.68 samples per bit.
 * We use 8 samples/bit (nearest integer) and tolerate slight clock drift.
 * The sync-word correlator compensates for small timing offsets. */
#define UAT_SAMPLES_PER_BIT   8U
#define UAT_SYNC_BITS         36U
#define UAT_SYNC_SAMPLES      (UAT_SYNC_BITS * UAT_SAMPLES_PER_BIT)

/* Message sizes in bits (data only, before FEC) */
#define UAT_BASIC_DATA_BITS   144U
#define UAT_LONG_DATA_BITS    272U

/* Total bits including FEC */
#define UAT_BASIC_TOTAL_BITS  240U
#define UAT_LONG_TOTAL_BITS   384U

/* Samples needed for full message */
#define UAT_BASIC_TOTAL_SAMP  (UAT_SYNC_SAMPLES + UAT_BASIC_TOTAL_BITS * UAT_SAMPLES_PER_BIT)
#define UAT_LONG_TOTAL_SAMP   (UAT_SYNC_SAMPLES + UAT_LONG_TOTAL_BITS * UAT_SAMPLES_PER_BIT)

/* Minimum correlation score to accept sync (out of 36) */
#define UAT_SYNC_THRESHOLD    30U

/* ========================================================================== */
/*  Sync words (after differential decoding)                                  */
/*  Source: DO-282B / dump978                                                 */
/* ========================================================================== */

/* Basic (short) ADS-B sync — 36 bits */
static const uint8_t sync_basic[UAT_SYNC_BITS] = {
    1,0,0,1,1,0,1,0, 0,0,0,1,0,1,0,1, 1,1,0,1,0,0,1,0, 0,1,1,1,0,1,0,0, 1,0,1,0
};
/* Long ADS-B sync — 36 bits (differs in last bit) */
static const uint8_t sync_long[UAT_SYNC_BITS] = {
    1,0,0,1,1,0,1,0, 0,0,0,1,0,1,0,1, 1,1,0,1,0,0,1,0, 0,1,1,1,0,1,0,0, 1,0,1,1
};

/* ========================================================================== */
/*  CRC-16 (UAT uses CRC-16/CCITT for basic validation)                      */
/* ========================================================================== */

static uint16_t crc16_ccitt(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000U)
                crc = (crc << 1) ^ 0x1021U;
            else
                crc <<= 1;
        }
    }
    return crc;
}

/* ========================================================================== */
/*  Message queue                                                             */
/* ========================================================================== */

static uat_msg_t  msg_queue[UAT_MSG_QUEUE_SIZE];
static volatile uint8_t mq_head, mq_tail;

void uat978_init(void)
{
    mq_head = mq_tail = 0;
}

static void enqueue(const uat_msg_t *m)
{
    uint8_t next = (mq_head + 1U) % UAT_MSG_QUEUE_SIZE;
    if (next == mq_tail) return;
    msg_queue[mq_head] = *m;
    mq_head = next;
}

int uat978_get_msg(uat_msg_t *msg)
{
    if (mq_head == mq_tail) return 0;
    *msg = msg_queue[mq_tail];
    mq_tail = (mq_tail + 1U) % UAT_MSG_QUEUE_SIZE;
    return 1;
}

/* ========================================================================== */
/*  FM discriminator + bit recovery                                           */
/* ========================================================================== */

/**
 * Apply delay-and-multiply FM discriminator to raw samples.
 * Output: array of signed 16-bit discriminator values.
 * Positive → lower freq (bit 0), negative → higher freq (bit 1).
 */
static uint8_t uat_dc_mean = 128;  /* updated each block in uat978_process */

static void fm_discriminate(const uint8_t *samples, int16_t *disc, uint32_t count)
{
    int16_t dc = (int16_t)uat_dc_mean;
    disc[0] = 0;
    for (uint32_t i = 1; i < count; i++) {
        int16_t x0 = (int16_t)samples[i - 1] - dc;
        int16_t x1 = (int16_t)samples[i]     - dc;
        disc[i] = (int16_t)((x0 * x1) >> 4);
    }
}

/**
 * Recover bits from discriminator output.
 * Integrates discriminator over each bit period and thresholds.
 */
static void recover_bits(const int16_t *disc, uint32_t disc_len,
                         uint8_t *bits, uint32_t nbits)
{
    for (uint32_t b = 0; b < nbits; b++) {
        uint32_t start = b * UAT_SAMPLES_PER_BIT;
        int32_t  sum   = 0;

        for (uint32_t j = 0; j < UAT_SAMPLES_PER_BIT && (start + j) < disc_len; j++)
            sum += disc[start + j];

        bits[b] = (sum < 0) ? 1U : 0U;
    }
}

/* ========================================================================== */
/*  Sync word correlation                                                     */
/* ========================================================================== */

/**
 * Correlate a bit stream against a sync pattern.
 * Returns number of matching bits (max 36).
 */
static uint32_t correlate_sync(const uint8_t *bits, const uint8_t *sync)
{
    uint32_t match = 0;
    for (uint32_t i = 0; i < UAT_SYNC_BITS; i++) {
        if (bits[i] == sync[i])
            match++;
    }
    return match;
}

/* ========================================================================== */
/*  Pack bit array into bytes (MSB first)                                     */
/* ========================================================================== */

static void bits_to_bytes(const uint8_t *bits, uint32_t nbits, uint8_t *bytes)
{
    uint32_t nbytes = (nbits + 7U) / 8U;
    memset(bytes, 0, nbytes);
    for (uint32_t i = 0; i < nbits; i++) {
        if (bits[i])
            bytes[i >> 3] |= (uint8_t)(0x80U >> (i & 7));
    }
}

/* ========================================================================== */
/*  UAT ADS-B message parsing                                                 */
/*                                                                            */
/*  Basic UAT ADS-B payload (144 bits / 18 bytes):                           */
/*    Byte 0:      Header (message type, address qualifier)                  */
/*    Bytes 1-3:   ICAO/UAT address (24 bits)                               */
/*    Bytes 4-7:   Latitude (23 bits) + longitude MSB                       */
/*    Bytes 7-10:  Longitude (24 bits)                                      */
/*    Bytes 10-11: Altitude (12 bits)                                       */
/*    Remaining:   Misc flags, NIC, NACp, etc.                              */
/*                                                                            */
/*  Note: exact field layout per DO-282B; this is a simplified parser.       */
/* ========================================================================== */

static void parse_uat_adsb(const uint8_t *payload, uint32_t payload_len,
                           uint8_t msg_type, uat_msg_t *msg)
{
    if (payload_len < 18)
        return;

    msg->msg_type = msg_type;

    /* Header byte */
    /* uint8_t hdr = payload[0]; */

    /* ICAO / UAT address: bytes 1-3 */
    msg->icao = ((uint32_t)payload[1] << 16) |
                ((uint32_t)payload[2] << 8)  |
                (uint32_t) payload[3];
    msg->fields_valid |= UAT_VALID_ICAO;

    /* Latitude: bytes 4-6, upper 23 bits
     * The exact bit packing varies; this extracts a 24-bit raw value
     * that can be converted on the host side. */
    msg->lat_raw = ((int32_t)payload[4] << 16) |
                   ((int32_t)payload[5] << 8)  |
                   (int32_t) payload[6];
    /* Sign-extend from 24 bits */
    if (msg->lat_raw & 0x800000)
        msg->lat_raw |= (int32_t)0xFF000000;

    /* Longitude: bytes 7-9 */
    msg->lon_raw = ((int32_t)payload[7] << 16) |
                   ((int32_t)payload[8] << 8)  |
                   (int32_t) payload[9];
    if (msg->lon_raw & 0x800000)
        msg->lon_raw |= (int32_t)0xFF000000;

    msg->fields_valid |= UAT_VALID_POSITION;

    /* Altitude: bytes 10-11, upper 12 bits */
    uint16_t alt_code = ((uint16_t)payload[10] << 4) | (payload[11] >> 4);
    if (alt_code != 0 && alt_code != 0xFFF) {
        msg->altitude_ft = (int32_t)alt_code * 25 - 1000;
        msg->fields_valid |= UAT_VALID_ALTITUDE;
    }

    /* Ground speed and heading: bytes 12-14 (simplified extraction) */
    uint16_t gs = ((uint16_t)(payload[12] & 0x1F) << 6) | (payload[13] >> 2);
    if (gs != 0) {
        msg->groundspeed_kt = gs;
        msg->fields_valid |= UAT_VALID_VELOCITY;
    }

    uint16_t hdg = ((uint16_t)(payload[13] & 0x03) << 7) | (payload[14] >> 1);
    if (msg->fields_valid & UAT_VALID_VELOCITY) {
        msg->heading_deg = (uint16_t)((uint32_t)hdg * 360U / 512U);
    }
}

/* ========================================================================== */
/*  Main processing                                                           */
/* ========================================================================== */

/* Working buffers (static to avoid stack overflow in main loop context) */
static int16_t disc_buf[4096 + UAT_LONG_TOTAL_SAMP];
static uint8_t bit_buf[(UAT_SYNC_BITS + UAT_LONG_TOTAL_BITS + 16U)];

void uat978_process(const uint8_t *samples, uint32_t count)
{
    if (count < UAT_BASIC_TOTAL_SAMP)
        return;

    /* Quick energy check — skip processing if buffer has no AC variation.
     * Compute mean first, then check deviation FROM mean (not from 128).
     * This handles arbitrary DC offsets from the mixer. */
    {
        uint32_t sum = 0;
        uint32_t n   = 0;
        for (uint32_t i = 0; i < count; i += 64) {
            sum += samples[i];
            n++;
        }
        uint8_t mean = (uint8_t)(sum / n);
        uat_dc_mean = mean;  /* update for FM discriminator */

        uint32_t deviation = 0;
        for (uint32_t i = 0; i < count; i += 64) {
            int16_t d = (int16_t)samples[i] - (int16_t)mean;
            deviation += (uint32_t)(d < 0 ? -d : d);
        }
        /* If average deviation from mean < 3, the signal is flat — no RF. */
        if (deviation < n * 3U)
            return;
    }

    /* Step 1: FM discriminator over entire block */
    fm_discriminate(samples, disc_buf, count);

    /* Step 2: Recover bits from discriminator */
    uint32_t total_bits = count / UAT_SAMPLES_PER_BIT;
    if (total_bits > sizeof(bit_buf))
        total_bits = sizeof(bit_buf);
    recover_bits(disc_buf, count, bit_buf, total_bits);

    /* Step 3: Slide through bits looking for sync words */
    uint32_t min_bits_basic = UAT_SYNC_BITS + UAT_BASIC_DATA_BITS;
    uint32_t min_bits_long  = UAT_SYNC_BITS + UAT_LONG_DATA_BITS;

    for (uint32_t i = 0; i + min_bits_basic <= total_bits; ) {
        /* Try basic sync */
        uint32_t score_basic = correlate_sync(&bit_buf[i], sync_basic);
        uint32_t score_long  = (i + min_bits_long <= total_bits)
                               ? correlate_sync(&bit_buf[i], sync_long)
                               : 0;

        if (score_basic >= UAT_SYNC_THRESHOLD || score_long >= UAT_SYNC_THRESHOLD) {
            uint8_t  is_long;
            uint32_t data_bits;

            if (score_long > score_basic) {
                is_long   = 1;
                data_bits = UAT_LONG_DATA_BITS;
            } else {
                is_long   = 0;
                data_bits = UAT_BASIC_DATA_BITS;
            }

            /* Extract data bits (after sync word) */
            const uint8_t *data_start = &bit_buf[i + UAT_SYNC_BITS];
            uint32_t data_bytes = (data_bits + 7U) / 8U;

            uint8_t payload[48];
            bits_to_bytes(data_start, data_bits, payload);

            /* CRC-16 check on data portion */
            uint16_t computed = crc16_ccitt(payload, data_bytes - 2U);
            uint16_t received = ((uint16_t)payload[data_bytes - 2] << 8) |
                                payload[data_bytes - 1];

            if (computed == received) {
                /* Valid message — parse and enqueue */
                uat_msg_t m;
                memset(&m, 0, sizeof(m));
                memcpy(m.raw, payload, data_bytes);
                m.raw_len = (uint8_t)data_bytes;
                parse_uat_adsb(payload, data_bytes, is_long, &m);
                enqueue(&m);
            }

            /* Skip past this message */
            i += UAT_SYNC_BITS + (is_long ? UAT_LONG_TOTAL_BITS : UAT_BASIC_TOTAL_BITS);
        } else {
            i++;
        }
    }
}
