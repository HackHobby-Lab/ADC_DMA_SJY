/**
 * @file  uat_978.h
 * @brief 978 MHz UAT (Universal Access Transceiver) decoder
 *
 * Hardware note:
 *   This board has a single real-valued (non-I/Q) mixer per channel.
 *   For UAT's CPFSK modulation, the LO is set to 976 MHz to produce
 *   a 2 MHz IF.  A delay-multiply FM discriminator is used to extract
 *   the instantaneous frequency, which is then thresholded to recover
 *   bits.  Accuracy is limited compared to a true I/Q receiver.
 *
 * UAT message types:
 *   - Basic (short) ADS-B:  144 data bits + 96 FEC = 240 bits total
 *   - Long ADS-B:           272 data bits + 112 FEC = 384 bits total
 *   - Ground uplink:       ~18000 bits (not decoded here)
 *
 * At 8 MSPS with 1.041667 Mbps bit rate, each bit ≈ 7.68 samples.
 * Messages are short enough to fit within one DMA half-buffer for
 * Basic/Long ADS-B, but ground uplink messages span many buffers and
 * are not supported.
 */
#ifndef UAT_978_H
#define UAT_978_H

#include <stdint.h>

#define UAT_MSG_QUEUE_SIZE   8U

/* Validity flags */
#define UAT_VALID_ICAO       (1U << 0)
#define UAT_VALID_ALTITUDE   (1U << 1)
#define UAT_VALID_POSITION   (1U << 2)
#define UAT_VALID_VELOCITY   (1U << 3)
#define UAT_VALID_CALLSIGN   (1U << 4)

typedef struct {
    uint8_t  raw[48];          /* raw message bytes (max 384 bits = 48 bytes) */
    uint8_t  raw_len;          /* number of valid raw bytes                   */
    uint8_t  msg_type;         /* 0 = basic, 1 = long                        */
    uint32_t icao;             /* ICAO / UAT address                         */
    int32_t  altitude_ft;      /* altitude in feet                           */
    int32_t  lat_raw;          /* latitude  (raw 24-bit value)               */
    int32_t  lon_raw;          /* longitude (raw 24-bit value)               */
    uint16_t groundspeed_kt;   /* ground speed in knots                      */
    uint16_t heading_deg;      /* heading in degrees                         */
    int16_t  vert_rate_fpm;    /* vertical rate ft/min                       */
    char     callsign[9];      /* flight ID / callsign                       */
    uint8_t  fields_valid;     /* UAT_VALID_* bitmask                        */
} uat_msg_t;

/** Initialise / reset decoder state. */
void uat978_init(void);

/**
 * Feed a block of 8-bit unsigned ADC samples (978 MHz channel).
 * The decoder applies FM discrimination, finds sync words, and
 * extracts messages into the internal queue.
 *
 * @param samples  8-bit unsigned samples at 8 MSPS
 * @param count    number of samples
 */
void uat978_process(const uint8_t *samples, uint32_t count);

/**
 * Dequeue next decoded UAT message.
 * @return 1 if a message was returned, 0 if queue empty.
 */
int uat978_get_msg(uat_msg_t *msg);

#endif /* UAT_978_H */
