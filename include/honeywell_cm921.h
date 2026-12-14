/** Runtime state shared by native and soft Honeywell CM921 decoding. */
#ifndef INCLUDE_HONEYWELL_CM921_H_
#define INCLUDE_HONEYWELL_CM921_H_

#include "soft_fsk.h"

#define HONEYWELL_CM921_NAME "Honeywell CM921 Wireless Programmable Room Thermostat"
#define HONEYWELL_MAX_PACKET_BYTES 64
#define HONEYWELL_RECENT_PACKETS 64
#define HONEYWELL_SOFT_OUTPUT_BITS 3200
// The largest supported sample rate is 1.2 MHz, under 32 samples per bit.
#define HONEYWELL_SOFT_OVERLAP_SAMPLES (HONEYWELL_SOFT_OUTPUT_BITS * 32)

typedef struct honeywell_packet {
    uint64_t position;
    unsigned length;
    uint8_t bytes[HONEYWELL_MAX_PACKET_BYTES];
} honeywell_packet_t;

typedef struct honeywell_decode_state {
    unsigned duplicate_distance;
    unsigned duplicates;
    unsigned next;
    honeywell_packet_t recent[HONEYWELL_RECENT_PACKETS];
} honeywell_decode_state_t;

typedef struct honeywell_soft_stream {
    uint8_t overlap[HONEYWELL_SOFT_OVERLAP_SAMPLES * 2];
    size_t overlap_samples;
    soft_fsk_stats_t stats;
} honeywell_soft_stream_t;

#endif /* INCLUDE_HONEYWELL_CM921_H_ */
