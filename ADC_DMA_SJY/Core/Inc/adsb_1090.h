/**
 * @file  adsb_1090.h
 * @brief 1090 MHz Mode-S / ADS-B (DF17) decoder
 *
 * Signal chain assumed:
 *   Antenna -> SAW (1090 MHz) -> LNA -> Mixer (LO=1090 MHz) -> ADC (8 MSPS)
 *
 * The decoder works on 8-bit unsigned magnitude samples at 8 MSPS.
 * It detects the Mode-S preamble, extracts PPM-encoded bits,
 * validates CRC-24, and parses DF17 extended squitter messages.
 */
#ifndef ADSB_1090_H
#define ADSB_1090_H

#include <stdint.h>

/* ---- Timing constants at 8 MSPS ---- */
#define ADSB_SAMPLES_PER_BIT    8U      /* 1 us per bit * 8 MSPS       */
#define ADSB_PREAMBLE_SAMPLES   64U     /* 8 us preamble               */
#define ADSB_LONG_MSG_BITS      112U
#define ADSB_SHORT_MSG_BITS     56U
#define ADSB_LONG_MSG_SAMPLES   (ADSB_PREAMBLE_SAMPLES + \
                                 ADSB_LONG_MSG_BITS * ADSB_SAMPLES_PER_BIT)

/* ---- Message queue depth ---- */
#define ADSB_MSG_QUEUE_SIZE     16U

/* ---- Validity bitmask ---- */
#define ADSB_VALID_ICAO         (1U << 0)
#define ADSB_VALID_CALLSIGN     (1U << 1)
#define ADSB_VALID_ALTITUDE     (1U << 2)
#define ADSB_VALID_POSITION     (1U << 3)
#define ADSB_VALID_VELOCITY     (1U << 4)

typedef struct {
    uint8_t  bytes[14];       /* raw message (up to 14 bytes / 112 bits)  */
    uint8_t  len;             /* 7 (short) or 14 (long)                   */
    uint8_t  df;              /* downlink format (0-24)                   */
    uint32_t icao;            /* ICAO 24-bit address                     */
    uint8_t  typecode;        /* type code (TC) for DF17                 */
    char     callsign[9];     /* decoded callsign, NUL-terminated        */
    int32_t  altitude_ft;     /* barometric altitude in feet             */
    uint32_t cpr_lat;         /* CPR encoded latitude  (17 bits)         */
    uint32_t cpr_lon;         /* CPR encoded longitude (17 bits)         */
    uint8_t  cpr_odd;         /* 0 = even frame, 1 = odd frame           */
    int16_t  groundspeed_kt;  /* ground speed in knots                   */
    int16_t  heading_deg;     /* track angle 0-359 degrees               */
    int16_t  vert_rate_fpm;   /* vertical rate in ft/min                 */
    uint8_t  fields_valid;    /* ADSB_VALID_* bitmask                    */
} adsb_msg_t;

/** Initialise / reset the decoder state. */
void adsb1090_init(void);

/**
 * Feed a block of 8-bit magnitude samples into the decoder.
 * Call this from the main loop (not ISR) with each DMA half-buffer.
 * Decoded messages are placed in an internal queue.
 *
 * @param samples  pointer to 8-bit unsigned magnitude samples
 * @param count    number of samples
 */
void adsb1090_process(const uint8_t *samples, uint32_t count);

/**
 * Dequeue the next decoded message.
 * @param msg  output message structure
 * @return 1 if a message was returned, 0 if queue empty.
 */
int adsb1090_get_msg(adsb_msg_t *msg);

#endif /* ADSB_1090_H */
