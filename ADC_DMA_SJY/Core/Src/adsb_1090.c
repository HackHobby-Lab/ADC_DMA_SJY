/**
 * @file  adsb_1090.c
 * @brief 1090 MHz Mode-S / ADS-B decoder implementation
 *
 * Processing pipeline:
 *   1. Threshold scan — skip noise samples quickly
 *   2. Preamble detection — match the 8 us Mode-S preamble pattern
 *   3. PPM bit extraction — compare first/second half of each 1 us bit
 *   4. CRC-24 validation
 *   5. DF17 field parsing (callsign, altitude, CPR position, velocity)
 */
#include "adsb_1090.h"
#include <string.h>

/* ========================================================================== */
/*  CRC-24 (Mode S)                                                           */
/*  Generator polynomial: 0xFFF409                                            */
/* ========================================================================== */

static uint32_t crc24(const uint8_t *data, int len)
{
    uint32_t crc = 0;
    for (int i = 0; i < len; i++) {
        crc ^= (uint32_t)data[i] << 16;
        for (int j = 0; j < 8; j++) {
            crc <<= 1;
            if (crc & 0x1000000U)
                crc ^= 0xFFF409U;
        }
    }
    return crc & 0xFFFFFFU;
}

/* ========================================================================== */
/*  AIS charset for callsign decoding (6-bit encoding)                        */
/* ========================================================================== */

static const char ais_charset[64] =
    "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### "
    "###########0123456789######";

/* ========================================================================== */
/*  Message queue (lock-free single-producer / single-consumer ring)          */
/* ========================================================================== */

static adsb_msg_t  msg_queue[ADSB_MSG_QUEUE_SIZE];
static volatile uint8_t mq_head;   /* written by producer (process) */
static volatile uint8_t mq_tail;   /* written by consumer (get_msg) */

/* ========================================================================== */
/*  Overlap buffer — carries tail of previous block for boundary messages     */
/* ========================================================================== */

#define OVERLAP_SIZE  ADSB_LONG_MSG_SAMPLES  /* 960 samples */
static uint8_t  overlap_buf[OVERLAP_SIZE];
static uint32_t overlap_len;

/* ========================================================================== */
/*  Adaptive DC offset + threshold                                            */
/*  The MAX1195 outputs a non-zero DC level (varies per channel).             */
/*  We compute the block mean and only trigger preamble checks when a         */
/*  sample deviates significantly above the mean (signal pulse).              */
/* ========================================================================== */

#define SIGNAL_THRESHOLD  15U  /* sample must exceed DC mean by this much    */

static uint8_t dc_mean = 128; /* running DC estimate, updated each block    */

/* ========================================================================== */
/*  Init / queue helpers                                                      */
/* ========================================================================== */

void adsb1090_init(void)
{
    mq_head = mq_tail = 0;
    overlap_len = 0;
}

static void enqueue(const adsb_msg_t *m)
{
    uint8_t next = (mq_head + 1U) % ADSB_MSG_QUEUE_SIZE;
    if (next == mq_tail)
        return;  /* queue full — drop oldest-unsent */
    msg_queue[mq_head] = *m;
    mq_head = next;
}

int adsb1090_get_msg(adsb_msg_t *msg)
{
    if (mq_head == mq_tail)
        return 0;
    *msg = msg_queue[mq_tail];
    mq_tail = (mq_tail + 1U) % ADSB_MSG_QUEUE_SIZE;
    return 1;
}

/* ========================================================================== */
/*  Preamble detection                                                        */
/*                                                                            */
/*  Mode-S preamble (8 us at 8 MSPS = 64 samples):                          */
/*                                                                            */
/*    Pulse 0:  samples  0 -  3   (0.0 - 0.5 us)                            */
/*    Gap:      samples  4 -  7   (0.5 - 1.0 us)                            */
/*    Pulse 1:  samples  8 - 11   (1.0 - 1.5 us)                            */
/*    Gap:      samples 12 - 27   (1.5 - 3.5 us)                            */
/*    Pulse 2:  samples 28 - 31   (3.5 - 4.0 us)                            */
/*    Gap:      samples 32 - 35   (4.0 - 4.5 us)                            */
/*    Pulse 3:  samples 36 - 39   (4.5 - 5.0 us)                            */
/*    Gap:      samples 40 - 63   (5.0 - 8.0 us)                            */
/* ========================================================================== */

static int detect_preamble(const uint8_t *p, uint32_t avail)
{
    if (avail < ADSB_LONG_MSG_SAMPLES)
        return 0;

    /* Sum the four pulse regions (4 samples each) */
    uint32_t p0 = (uint32_t)p[0]  + p[1]  + p[2]  + p[3];
    uint32_t p1 = (uint32_t)p[8]  + p[9]  + p[10] + p[11];
    uint32_t p2 = (uint32_t)p[28] + p[29] + p[30] + p[31];
    uint32_t p3 = (uint32_t)p[36] + p[37] + p[38] + p[39];

    /* Sum selected gap regions */
    uint32_t g0 = (uint32_t)p[4]  + p[5]  + p[6]  + p[7];   /* gap 0.5-1.0 us */
    uint32_t g1 = (uint32_t)p[12] + p[13] + p[14] + p[15];  /* gap 1.5-2.0 us */
    uint32_t g2 = (uint32_t)p[16] + p[17] + p[18] + p[19];  /* gap 2.0-2.5 us */
    uint32_t g3 = (uint32_t)p[24] + p[25] + p[26] + p[27];  /* gap 3.0-3.5 us */
    uint32_t g4 = (uint32_t)p[32] + p[33] + p[34] + p[35];  /* gap 4.0-4.5 us */
    uint32_t g5 = (uint32_t)p[40] + p[41] + p[42] + p[43];  /* gap 5.0-5.5 us */

    uint32_t pulse_sum = p0 + p1 + p2 + p3;          /* 16 samples */
    uint32_t gap_sum   = g0 + g1 + g2 + g3 + g4 + g5; /* 24 samples */

    /* Average pulse must be > 2x average gap:
     * (pulse_sum / 16) > 2 * (gap_sum / 24)
     * pulse_sum * 24 > gap_sum * 32                                          */
    if (pulse_sum * 24U < gap_sum * 32U)
        return 0;

    /* Minimum signal strength: pulses must exceed DC mean substantially.
     * pulse_sum has 16 samples; require average pulse > dc_mean + 10 */
    if (pulse_sum < 16U * ((uint32_t)dc_mean + 10U))
        return 0;

    /* Pulse consistency: weakest pulse > strongest / 3 */
    uint32_t pmin = p0, pmax = p0;
    if (p1 < pmin) pmin = p1;
    if (p1 > pmax) pmax = p1;
    if (p2 < pmin) pmin = p2;
    if (p2 > pmax) pmax = p2;
    if (p3 < pmin) pmin = p3;
    if (p3 > pmax) pmax = p3;
    if (pmax > pmin * 3U)
        return 0;

    return 1;
}

/* ========================================================================== */
/*  PPM bit extraction                                                        */
/*                                                                            */
/*  Each bit occupies 1 us = 8 samples.  PPM encoding:                       */
/*    bit 1 → first half high, second half low                               */
/*    bit 0 → first half low,  second half high                              */
/*  Data begins immediately after the preamble (sample offset 64).            */
/* ========================================================================== */

static void extract_bits(const uint8_t *samples, int nbits, uint8_t *bytes)
{
    const uint8_t *data = samples + ADSB_PREAMBLE_SAMPLES;
    memset(bytes, 0, (nbits + 7) / 8);

    for (int i = 0; i < nbits; i++) {
        const uint8_t *bs = data + i * ADSB_SAMPLES_PER_BIT;
        uint32_t first  = (uint32_t)bs[0] + bs[1] + bs[2] + bs[3];
        uint32_t second = (uint32_t)bs[4] + bs[5] + bs[6] + bs[7];

        if (first > second)
            bytes[i >> 3] |= (uint8_t)(0x80U >> (i & 7));  /* MSB first */
    }
}

/* ========================================================================== */
/*  DF17 field parsers                                                        */
/* ========================================================================== */

/* ---- Callsign (TC 1-4) ---- */
static void parse_callsign(const uint8_t *me, adsb_msg_t *msg)
{
    /* Pack ME[1..6] into a 48-bit value, then extract 8 x 6-bit chars */
    uint64_t payload = 0;
    for (int i = 1; i <= 6; i++)
        payload = (payload << 8) | me[i];

    for (int i = 0; i < 8; i++) {
        uint8_t idx = (uint8_t)((payload >> (42 - i * 6)) & 0x3FU);
        msg->callsign[i] = (idx < 64) ? ais_charset[idx] : '?';
    }
    msg->callsign[8] = '\0';

    /* Trim trailing spaces / '#' */
    for (int i = 7; i >= 0; i--) {
        if (msg->callsign[i] == ' ' || msg->callsign[i] == '#')
            msg->callsign[i] = '\0';
        else
            break;
    }
    msg->fields_valid |= ADSB_VALID_CALLSIGN;
}

/* ---- Barometric altitude (TC 9-18, 20-22) ---- */
static void parse_altitude(const uint8_t *me, adsb_msg_t *msg)
{
    /* 12-bit altitude code at ME bits [8:19] */
    uint16_t ac12 = ((uint16_t)me[1] << 4) | ((uint16_t)me[2] >> 4);

    /* Q bit = bit 4 of the 12-bit field */
    if (ac12 & 0x0010U) {
        /* 25-ft resolution: remove M (bit 5) and Q (bit 4), read remaining 10 bits */
        uint16_t upper = (ac12 >> 6) & 0x3FU;   /* bits 11-6 */
        uint16_t lower = ac12 & 0x000FU;         /* bits 3-0  */
        uint16_t n     = (upper << 4) | lower;
        msg->altitude_ft = (int32_t)n * 25 - 1000;
        msg->fields_valid |= ADSB_VALID_ALTITUDE;
    }
    /* else: Gillham code (100-ft increments) — not decoded */
}

/* ---- CPR position (TC 9-18, 20-22) ---- */
static void parse_position(const uint8_t *me, adsb_msg_t *msg)
{
    /* F flag (odd/even) at ME bit 21 */
    msg->cpr_odd = (me[2] >> 2) & 1U;

    /* CPR latitude: ME bits [22:38] — 17 bits */
    msg->cpr_lat = ((uint32_t)(me[2] & 0x03U) << 15) |
                   ((uint32_t)me[3] << 7) |
                   ((uint32_t)me[4] >> 1);

    /* CPR longitude: ME bits [39:55] — 17 bits */
    msg->cpr_lon = ((uint32_t)(me[4] & 0x01U) << 16) |
                   ((uint32_t)me[5] << 8) |
                   (uint32_t)me[6];

    msg->fields_valid |= ADSB_VALID_POSITION;
}

/* ---- Airborne velocity (TC 19) ---- */
static void parse_velocity(const uint8_t *me, adsb_msg_t *msg)
{
    uint8_t subtype = me[0] & 0x07U;
    if (subtype != 1 && subtype != 2)
        return;  /* only ground-speed subtypes decoded */

    /* East-West velocity */
    uint8_t  s_ew  = (me[1] >> 2) & 1U;
    uint16_t v_ew  = ((uint16_t)(me[1] & 0x03U) << 8) | me[2];

    /* North-South velocity */
    uint8_t  s_ns  = (me[3] >> 7) & 1U;
    uint16_t v_ns  = ((uint16_t)(me[3] & 0x7FU) << 3) | (me[4] >> 5);

    if (v_ew == 0 || v_ns == 0)
        return;  /* velocity not available */

    int16_t vew = (int16_t)(v_ew - 1);
    if (s_ew) vew = -vew;
    int16_t vns = (int16_t)(v_ns - 1);
    if (s_ns) vns = -vns;

    /* Subtype 2: supersonic — values are ×4 */
    if (subtype == 2) { vew *= 4; vns *= 4; }

    /* Ground speed: integer sqrt(vew^2 + vns^2) */
    uint32_t sq = (uint32_t)((int32_t)vew * vew + (int32_t)vns * vns);
    uint16_t spd = 0;
    for (uint32_t bit = 1UL << 15; bit; bit >>= 1) {
        uint16_t t = spd | (uint16_t)bit;
        if ((uint32_t)t * t <= sq) spd = t;
    }
    msg->groundspeed_kt = (int16_t)spd;

    /* Track angle: atan2(vew, vns) in degrees [0..360) */
    {
        int16_t ax = vew < 0 ? -vew : vew;
        int16_t ay = vns < 0 ? -vns : vns;
        int16_t angle;

        if (ax == 0 && ay == 0) {
            angle = 0;
        } else if (ay >= ax) {
            angle = (int16_t)((int32_t)ax * 45 / ay);        /* 0..45 */
        } else {
            angle = 90 - (int16_t)((int32_t)ay * 45 / ax);   /* 45..90 */
        }

        /* Quadrant: heading measured clockwise from north
         *   vns>0 vew>=0 → NE →  angle
         *   vns<0 vew>=0 → SE →  180 - angle
         *   vns<0 vew<0  → SW →  180 + angle
         *   vns>0 vew<0  → NW →  360 - angle                                */
        if      (vns >= 0 && vew >= 0) { /* NE — keep */ }
        else if (vns <  0 && vew >= 0) { angle = 180 - angle; }
        else if (vns <  0 && vew <  0) { angle = 180 + angle; }
        else                           { angle = 360 - angle; }

        msg->heading_deg = angle % 360;
    }

    /* Vertical rate */
    uint8_t  s_vr = (me[4] >> 3) & 1U;
    uint16_t v_vr = ((uint16_t)(me[4] & 0x07U) << 6) | (me[5] >> 2);
    if (v_vr) {
        msg->vert_rate_fpm = (int16_t)((v_vr - 1U) * 64);
        if (s_vr) msg->vert_rate_fpm = -msg->vert_rate_fpm;
    }

    msg->fields_valid |= ADSB_VALID_VELOCITY;
}

/* ---- Top-level DF17 parser ---- */
static void parse_df17(adsb_msg_t *msg)
{
    const uint8_t *me = &msg->bytes[4];  /* ME field = bytes 4..10 */
    msg->typecode = (me[0] >> 3) & 0x1FU;

    if (msg->typecode >= 1 && msg->typecode <= 4) {
        parse_callsign(me, msg);
    } else if ((msg->typecode >= 9  && msg->typecode <= 18) ||
               (msg->typecode >= 20 && msg->typecode <= 22)) {
        parse_altitude(me, msg);
        parse_position(me, msg);
    } else if (msg->typecode == 19) {
        parse_velocity(me, msg);
    }
}

/* ========================================================================== */
/*  Attempt to decode a complete message starting at *samples                 */
/* ========================================================================== */

static void try_decode(const uint8_t *samples, uint32_t avail)
{
    uint8_t bytes[14];

    /* Always extract 112 bits — we trim later for short messages */
    if (avail < ADSB_LONG_MSG_SAMPLES)
        return;
    extract_bits(samples, ADSB_LONG_MSG_BITS, bytes);

    uint8_t df = (bytes[0] >> 3) & 0x1FU;

    /* Message length depends on DF */
    int msg_len = (df >= 16) ? 14 : 7;

    /* CRC-24 check */
    uint32_t computed = crc24(bytes, msg_len - 3);
    uint32_t received = ((uint32_t)bytes[msg_len - 3] << 16) |
                        ((uint32_t)bytes[msg_len - 2] << 8)  |
                        (uint32_t) bytes[msg_len - 1];
    uint32_t syndrome = computed ^ received;

    /* DF17/18: syndrome must be 0 for valid message */
    if (df == 17 || df == 18) {
        if (syndrome != 0)
            return;
    }
    /* DF11: syndrome = interrogator identity (accept if < 2^17 to filter noise) */
    else if (df == 11) {
        if (syndrome > 0x1FFFFU)
            return;
    }
    /* Other DF: ICAO is XORed into CRC — accept if preamble was strong */
    else if (df != 0 && df != 4 && df != 5 &&
             df != 16 && df != 20 && df != 21) {
        return;  /* unknown DF */
    }

    /* Build decoded message */
    adsb_msg_t m;
    memset(&m, 0, sizeof(m));
    memcpy(m.bytes, bytes, (uint32_t)msg_len);
    m.len = (uint8_t)msg_len;
    m.df  = df;

    /* Extract ICAO address */
    if (df == 17 || df == 18 || df == 11) {
        m.icao = ((uint32_t)bytes[1] << 16) |
                 ((uint32_t)bytes[2] << 8)  |
                 (uint32_t) bytes[3];
        m.fields_valid |= ADSB_VALID_ICAO;
    }

    /* Parse DF17 extended squitter */
    if (df == 17)
        parse_df17(&m);

    enqueue(&m);
}

/* ========================================================================== */
/*  Main processing entry point                                               */
/* ========================================================================== */

void adsb1090_process(const uint8_t *samples, uint32_t count)
{
    /*
     * Phase 0: estimate DC offset from this block (fast, every 64th sample).
     * The preamble fast-skip uses this to ignore constant-level samples.
     */
    {
        uint32_t sum = 0;
        uint32_t n   = 0;
        for (uint32_t k = 0; k < count; k += 64) {
            sum += samples[k];
            n++;
        }
        if (n > 0)
            dc_mean = (uint8_t)(sum / n);
    }

    /* Adaptive threshold: a sample is "interesting" only when it exceeds
     * the DC mean by SIGNAL_THRESHOLD.  This prevents scanning every
     * sample when the ADC sits at a constant DC offset. */
    uint8_t trigger_level = (dc_mean <= (255U - SIGNAL_THRESHOLD))
                            ? (dc_mean + SIGNAL_THRESHOLD)
                            : 255U;

    /* ---------- Phase 1: scan overlap + start of current block ---------- */
    if (overlap_len > 0) {
        uint32_t need = ADSB_LONG_MSG_SAMPLES;
        if (need > overlap_len + count)
            need = overlap_len + count;

        uint8_t combined[OVERLAP_SIZE + ADSB_LONG_MSG_SAMPLES];
        memcpy(combined, overlap_buf, overlap_len);
        uint32_t copy = need - overlap_len;
        if (copy > count) copy = count;
        memcpy(combined + overlap_len, samples, copy);
        uint32_t comb_len = overlap_len + copy;

        for (uint32_t i = 0; i + ADSB_LONG_MSG_SAMPLES <= comb_len; i++) {
            if (combined[i] < trigger_level) continue;
            if (detect_preamble(&combined[i], comb_len - i)) {
                try_decode(&combined[i], comb_len - i);
                i += ADSB_PREAMBLE_SAMPLES + ADSB_SHORT_MSG_BITS * ADSB_SAMPLES_PER_BIT - 1U;
            }
        }
    }

    /* ---------- Phase 2: scan current block ------------------------------ */
    for (uint32_t i = 0; i + ADSB_LONG_MSG_SAMPLES <= count; i++) {
        if (samples[i] < trigger_level) continue;
        if (detect_preamble(&samples[i], count - i)) {
            try_decode(&samples[i], count - i);
            i += ADSB_PREAMBLE_SAMPLES + ADSB_SHORT_MSG_BITS * ADSB_SAMPLES_PER_BIT - 1U;
        }
    }

    /* ---------- Phase 3: save tail as overlap for next call -------------- */
    if (count >= OVERLAP_SIZE) {
        memcpy(overlap_buf, &samples[count - OVERLAP_SIZE], OVERLAP_SIZE);
        overlap_len = OVERLAP_SIZE;
    } else {
        memcpy(overlap_buf, samples, count);
        overlap_len = count;
    }
}
