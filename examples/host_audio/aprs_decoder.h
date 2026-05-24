#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define APRS_DECODER_MAX_FRAME_LEN 512

typedef void (*aprs_decoder_frame_cb_t)(void *user,
                                        const uint8_t *frame,
                                        int len);

typedef struct {
  int64_t sample_index;
  int64_t bit_count;
  int64_t flag_count;
  int64_t frame_candidate_count;
  int64_t valid_frame_count;
  int64_t duplicate_frame_count;
  int64_t bad_fcs_count;
  int64_t corrected_1bit_count;
  int64_t corrected_2bit_count;
  int64_t corrected_3bit_count;
  int64_t short_frame_count;
  int64_t abort_count;
} aprs_decoder_stats_t;

bool aprs_decoder_init(int sample_rate,
                       int fix_bits,
                       char profile,
                       aprs_decoder_frame_cb_t frame_cb,
                       void *user);
void aprs_decoder_process_pcm16le(const uint8_t *samples, uint16_t byte_len);
void aprs_decoder_process_samples(const int16_t *samples, uint16_t sample_count);
void aprs_decoder_get_stats(aprs_decoder_stats_t *stats);

#ifdef __cplusplus
}
#endif
