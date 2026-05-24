/*
 * Trimmed APRS++ native AFSK demodulator.
 *
 * This is a compact Android/JNI receive core derived from the Dire Wolf
 * demodulator design: profile A amplitude comparison, profile B phase
 * discriminator, root-raised-cosine low-pass filtering, DPLL symbol timing,
 * multi-slicer thresholds, and a minimal AX.25 HDLC/FCS decoder.
 *
 * Dire Wolf is GPL-2.0-or-later; APRS++ is GPL-2.0-or-later.
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "aprs_decoder.h"

#define LOGD(...) ((void)0)
#define LOGE(...) ((void)0)

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define MAX_FILTER_SIZE 513
#define MAX_SLICERS 9
#define MAX_DEMODS 1
#define MAX_FRAME_LEN APRS_DECODER_MAX_FRAME_LEN
#define MAX_RAW_BITS (MAX_FRAME_LEN * 8 + 16)
#define MAX_REPAIR_BITS 2048
#define MAX_SOFT_REPAIR_CANDIDATES 14
#define EMIT_CACHE_SIZE 16
#define EMIT_DUP_WINDOW_DIVISOR 4
#define MIN_FRAME_LEN 18
#define TICKS_PER_PLL_CYCLE 4294967296.0

typedef struct {
	int32_t pll;
	int32_t prev_pll;
	int prev_demod_data;
	int prev_raw;
	uint8_t pat_det;
	uint8_t oacc;
	int olen;
	uint8_t frame[MAX_FRAME_LEN];
	int frame_len;
	uint8_t raw_bits[MAX_RAW_BITS];
	uint16_t raw_conf[MAX_RAW_BITS];
	int raw_len;
} slicer_t;

typedef struct {
	char profile;
	int sample_rate;
	int num_slicers;
	int32_t pll_step_per_sample;
	float pll_locked_inertia;
	float pll_searching_inertia;
	float agc_fast_attack;
	float agc_slow_decay;
	int use_prefilter;
	int pre_filter_taps;
	float pre_filter[MAX_FILTER_SIZE];
	float raw_cb[MAX_FILTER_SIZE];
	int lp_filter_taps;
	float lp_filter[MAX_FILTER_SIZE];
	uint32_t m_osc_phase;
	uint32_t m_osc_delta;
	uint32_t s_osc_phase;
	uint32_t s_osc_delta;
	uint32_t c_osc_phase;
	uint32_t c_osc_delta;
	float normalize_rpsam;
	float prev_phase;
	float m_I_raw[MAX_FILTER_SIZE];
	float m_Q_raw[MAX_FILTER_SIZE];
	float s_I_raw[MAX_FILTER_SIZE];
	float s_Q_raw[MAX_FILTER_SIZE];
	float c_I_raw[MAX_FILTER_SIZE];
	float c_Q_raw[MAX_FILTER_SIZE];
	float m_peak;
	float m_valley;
	float s_peak;
	float s_valley;
	slicer_t slicer[MAX_SLICERS];
} demod_t;

typedef struct {
	uint8_t frame[MAX_FRAME_LEN];
	int len;
	int64_t sample;
} emitted_frame_t;

typedef struct {
	aprs_decoder_frame_cb_t frame_cb;
	void *frame_user;
	bool initialized;
	char profile_label;
	int sample_rate;
	int fix_bits;
	int64_t sample_index;
	int num_demods;
	demod_t demod[MAX_DEMODS];
	uint8_t last_frame[MAX_FRAME_LEN];
	int last_frame_len;
	int64_t last_frame_sample;
	emitted_frame_t emitted[EMIT_CACHE_SIZE];
	int emitted_next;
	int64_t last_diag_sample;
	int64_t bit_count;
	int64_t flag_count;
	int64_t frame_candidate_count;
	int64_t valid_frame_count;
	int64_t duplicate_frame_count;
	int64_t bad_fcs_count;
	int64_t corrected_1bit_count;
	int64_t corrected_2bit_count;
	int64_t corrected_3bit_count;
	int64_t soft_corrected_1bit_count;
	int64_t soft_corrected_2bit_count;
	int64_t soft_corrected_3bit_count;
	int64_t soft_repair_attempt_count;
	int64_t repair_skipped_count;
	int64_t short_frame_count;
	int64_t abort_count;
} dw_ctx_t;

static float cos256_table[256];
static float space_gain[MAX_SLICERS];
static int tables_ready = 0;

static inline float fcos256(uint32_t x) {
	return cos256_table[(x >> 24) & 0xff];
}

static inline float fsin256(uint32_t x) {
	return cos256_table[((x >> 24) - 64) & 0xff];
}

static void init_tables(void) {
	if (tables_ready)
		return;
	for (int i = 0; i < 256; i++) {
		cos256_table[i] = cosf((float)i * 2.0f * (float)M_PI / 256.0f);
	}
	space_gain[0] = 0.5f;
	float step = powf(10.0f, log10f(4.0f / 0.5f) / (float)(MAX_SLICERS - 1));
	for (int i = 1; i < MAX_SLICERS; i++) {
		space_gain[i] = space_gain[i - 1] * step;
	}
	tables_ready = 1;
}

static inline void push_sample(float val, float *buff, int size) {
	memmove(buff + 1, buff, (size_t)(size - 1) * sizeof(float));
	buff[0] = val;
}

static inline float convolve(const float *data, const float *filter, int taps) {
	float sum = 0.0f;
	for (int i = 0; i < taps; i++) {
		sum += filter[i] * data[i];
	}
	return sum;
}

static inline float sinc(float x) {
	if (fabsf(x) < 1.0e-6f)
		return 1.0f;
	return sinf((float)M_PI * x) / ((float)M_PI * x);
}

static void normalize_filter(float *filter, int taps) {
	float sum = 0.0f;
	for (int i = 0; i < taps; i++) {
		sum += filter[i];
	}
	if (fabsf(sum) < 1.0e-9f)
		return;
	for (int i = 0; i < taps; i++) {
		filter[i] /= sum;
	}
}

static void gen_bandpass(float f1, float f2, float *filter, int taps) {
	float center = 0.5f * (float)(taps - 1);
	for (int i = 0; i < taps; i++) {
		float x = (float)i - center;
		float h2 = 2.0f * f2 * sinc(2.0f * f2 * x);
		float h1 = 2.0f * f1 * sinc(2.0f * f1 * x);
		filter[i] = h2 - h1;
	}

	float w = 2.0f * (float)M_PI * (f1 + f2) * 0.5f;
	float gain = 0.0f;
	for (int i = 0; i < taps; i++) {
		gain += 2.0f * filter[i] * cosf(((float)i - center) * w);
	}
	if (fabsf(gain) < 1.0e-9f)
		return;
	for (int i = 0; i < taps; i++) {
		filter[i] /= gain;
	}
}

static float rrc(float t, float a) {
	float sinc_val;
	float window;
	if (t > -0.001f && t < 0.001f) {
		sinc_val = 1.0f;
	} else {
		sinc_val = sinf((float)M_PI * t) / ((float)M_PI * t);
	}
	if (fabsf(a * t) > 0.499f && fabsf(a * t) < 0.501f) {
		window = (float)M_PI / 4.0f;
	} else {
		window = cosf((float)M_PI * a * t) / (1.0f - powf(2.0f * a * t, 2.0f));
	}
	return sinc_val * window;
}

static void gen_rrc_lowpass(float *filter, int taps, float beta, float samples_per_symbol) {
	for (int i = 0; i < taps; i++) {
		float t = ((float)i - ((float)taps - 1.0f) * 0.5f) / samples_per_symbol;
		filter[i] = rrc(t, beta);
	}
	normalize_filter(filter, taps);
}

static inline float fast_hypot(float x, float y) {
	return hypotf(x, y);
}

static inline float agc(float in, float fast_attack, float slow_decay, float *peak, float *valley) {
	if (in >= *peak) {
		*peak = in * fast_attack + *peak * (1.0f - fast_attack);
	} else {
		*peak = in * slow_decay + *peak * (1.0f - slow_decay);
	}
	if (in <= *valley) {
		*valley = in * fast_attack + *valley * (1.0f - fast_attack);
	} else {
		*valley = in * slow_decay + *valley * (1.0f - slow_decay);
	}
	float x = in;
	if (x > *peak) x = *peak;
	if (x < *valley) x = *valley;
	if (*peak > *valley) {
		return (x - 0.5f * (*peak + *valley)) / (*peak - *valley);
	}
	return 0.0f;
}

static uint16_t bit_confidence(float demod_out, float amplitude) {
	if (amplitude < 0.0000001f)
		amplitude = 1.0f;
	float margin = fabsf(demod_out) / amplitude;
	if (margin < 0.0f)
		margin = 0.0f;
	if (margin > 4.0f)
		margin = 4.0f;
	return (uint16_t)lrintf(margin * 16383.0f);
}

static uint16_t ax25_fcs(const uint8_t *data, int len) {
	uint16_t crc = 0xffff;
	for (int i = 0; i < len; i++) {
		crc ^= data[i];
		for (int bit = 0; bit < 8; bit++) {
			if (crc & 1)
				crc = (uint16_t)((crc >> 1) ^ 0x8408);
			else
				crc = (uint16_t)(crc >> 1);
		}
	}
	return (uint16_t)(crc ^ 0xffff);
}

static int frame_fcs_ok(const uint8_t *frame, int len) {
	if (len < MIN_FRAME_LEN)
		return 0;
	uint16_t actual = (uint16_t)(frame[len - 2] | (frame[len - 1] << 8));
	uint16_t expected = ax25_fcs(frame, len - 2);
	return actual == expected;
}

static int ax25_addr_end(const uint8_t *frame, int len) {
	for (int i = 6; i < len; i += 7) {
		if ((frame[i] & 0x01) != 0) {
			return i + 1;
		}
	}
	return -1;
}

static int looks_like_aprs_text_payload(const uint8_t *frame, int len) {
	int addr_end = ax25_addr_end(frame, len);
	if (addr_end < 14 || addr_end + 2 > len)
		return 0;
	if (frame[addr_end] != 0x03 || frame[addr_end + 1] != 0xf0)
		return 0;
	for (int i = addr_end + 2; i < len; i++) {
		uint8_t ch = frame[i];
		if (ch < 0x20 || ch > 0x7e)
			return 0;
	}
	return 1;
}

static void log_frame_candidate(dw_ctx_t *ctx, const uint8_t *frame, int len,
                                uint16_t actual, uint16_t expected,
                                char profile, int slice) {
	(void)ctx;
	(void)frame;
	(void)len;
	(void)actual;
	(void)expected;
	(void)profile;
	(void)slice;
}

static void emit_frame(dw_ctx_t *ctx, const uint8_t *frame, int len) {
	if (len <= 0 || len > MAX_FRAME_LEN)
		return;

	for (int i = 0; i < EMIT_CACHE_SIZE; i++) {
		emitted_frame_t *e = &ctx->emitted[i];
		if (e->len == len &&
		    ctx->sample_index - e->sample < (int64_t)ctx->sample_rate / EMIT_DUP_WINDOW_DIVISOR &&
		    memcmp(e->frame, frame, (size_t)len) == 0) {
			ctx->duplicate_frame_count++;
			return;
		}
	}

	memcpy(ctx->last_frame, frame, (size_t)len);
	ctx->last_frame_len = len;
	ctx->last_frame_sample = ctx->sample_index;
	emitted_frame_t *slot = &ctx->emitted[ctx->emitted_next];
	memcpy(slot->frame, frame, (size_t)len);
	slot->len = len;
	slot->sample = ctx->sample_index;
	ctx->emitted_next = (ctx->emitted_next + 1) % EMIT_CACHE_SIZE;

	if (ctx->frame_cb != NULL) {
		ctx->frame_cb(ctx->frame_user, frame, len);
	}
}

static int flip_contains(const int *flips, int flip_count, int bit) {
	for (int i = 0; i < flip_count; i++) {
		if (flips[i] == bit)
			return 1;
	}
	return 0;
}

static int decode_raw_block_flips(const uint8_t *raw_bits, int raw_len,
                                  const int *flips, int flip_count,
                                  uint8_t *frame, int *frame_len) {
	if (raw_len < 2)
		return 0;

	uint8_t pat_det = 0;
	uint8_t oacc = 0;
	int olen = 0;
	int flen = 0;
	int prev_raw = raw_bits[0] != 0;
	if (flip_count > 0 && flip_contains(flips, flip_count, 0))
		prev_raw = !prev_raw;

	for (int i = 1; i < raw_len; i++) {
		int raw = raw_bits[i] != 0;
		if (flip_count > 0 && flip_contains(flips, flip_count, i))
			raw = !raw;

		int dbit = (raw == prev_raw);
		prev_raw = raw;
		pat_det >>= 1;
		if (dbit) {
			pat_det |= 0x80;
			if (pat_det == 0xfe)
				return 0;
			oacc >>= 1;
			oacc |= 0x80;
		} else {
			if (pat_det == 0x7e)
				return 0;
			if ((pat_det >> 2) == 0x1f)
				continue;
			oacc >>= 1;
		}

		olen++;
		if (olen == 8) {
			olen = 0;
			if (flen >= MAX_FRAME_LEN)
				return 0;
			frame[flen++] = oacc;
		}
	}

	*frame_len = flen;
	return olen == 0 && flen >= MIN_FRAME_LEN;
}

static int decode_raw_block(const uint8_t *raw_bits, int raw_len,
                            int flip_start, int flip_bits,
                            uint8_t *frame, int *frame_len) {
	int flips[3];
	if (flip_bits <= 0) {
		return decode_raw_block_flips(raw_bits, raw_len, NULL, 0,
		                              frame, frame_len);
	}
	if (flip_bits > 3)
		return 0;
	for (int i = 0; i < flip_bits; i++) {
		flips[i] = flip_start + i;
	}
	return decode_raw_block_flips(raw_bits, raw_len, flips, flip_bits,
	                              frame, frame_len);
}

static int emit_repaired_raw_frame(dw_ctx_t *ctx, const uint8_t *frame,
                                   int len, char profile, int slice,
                                   int nr_bits, const int *bits, int soft) {
	(void)profile;
	(void)slice;
	(void)bits;

	if (frame_fcs_ok(frame, len) && looks_like_aprs_text_payload(frame, len - 2)) {
		if (nr_bits == 1)
			ctx->corrected_1bit_count++;
		else if (nr_bits == 2)
			ctx->corrected_2bit_count++;
		else if (nr_bits == 3)
			ctx->corrected_3bit_count++;
		if (soft) {
			if (nr_bits == 1)
				ctx->soft_corrected_1bit_count++;
			else if (nr_bits == 2)
				ctx->soft_corrected_2bit_count++;
			else if (nr_bits == 3)
				ctx->soft_corrected_3bit_count++;
		}
		ctx->valid_frame_count++;
		if (soft) {
			LOGD("corrected soft raw %d bit frame profile=%c slice=%d len=%d bits=%d,%d,%d",
			     nr_bits, profile, slice, len,
			     bits != NULL && nr_bits > 0 ? bits[0] : -1,
			     bits != NULL && nr_bits > 1 ? bits[1] : -1,
			     bits != NULL && nr_bits > 2 ? bits[2] : -1);
		} else {
			LOGD("corrected raw %d contiguous bit frame profile=%c slice=%d len=%d bit=%d",
			     nr_bits, profile, slice, len,
			     bits != NULL && nr_bits > 0 ? bits[0] : -1);
		}
		emit_frame(ctx, frame, len - 2);
		return 1;
	}
	return 0;
}

static int select_low_confidence_bits(const uint16_t *raw_conf, int raw_len,
                                      int *candidate_bits, int max_candidates) {
	int count = 0;
	for (int bit = 1; bit < raw_len; bit++) {
		uint16_t conf = raw_conf[bit];
		if (count == max_candidates &&
		    conf >= raw_conf[candidate_bits[count - 1]]) {
			continue;
		}
		int pos = count < max_candidates ? count++ : max_candidates - 1;
		while (pos > 0 && conf < raw_conf[candidate_bits[pos - 1]]) {
			candidate_bits[pos] = candidate_bits[pos - 1];
			pos--;
		}
		candidate_bits[pos] = bit;
	}
	return count;
}

static int try_soft_combo(dw_ctx_t *ctx,
                          const uint8_t *raw_bits, int raw_len,
                          char profile, int slice,
                          const int *flips, int flip_count) {
	uint8_t fixed_frame[MAX_FRAME_LEN];
	int fixed_len = 0;
	ctx->soft_repair_attempt_count++;
	if (decode_raw_block_flips(raw_bits, raw_len, flips, flip_count,
	                           fixed_frame, &fixed_len) &&
	    emit_repaired_raw_frame(ctx, fixed_frame, fixed_len,
	                            profile, slice, flip_count, flips, 1)) {
		return 1;
	}
	return 0;
}

static int try_fix_raw_soft_bits(dw_ctx_t *ctx,
                                 const uint8_t *raw_bits,
                                 const uint16_t *raw_conf,
                                 int raw_len, char profile, int slice) {
	if (raw_len > MAX_REPAIR_BITS) {
		ctx->repair_skipped_count++;
		return 0;
	}

	int candidate_bits[MAX_SOFT_REPAIR_CANDIDATES];
	int candidate_count = select_low_confidence_bits(raw_conf, raw_len,
		candidate_bits, MAX_SOFT_REPAIR_CANDIDATES);
	if (candidate_count <= 0)
		return 0;

	int flips[3];
	if (ctx->fix_bits >= 1) {
		for (int a = 0; a < candidate_count; a++) {
			flips[0] = candidate_bits[a];
			if (try_soft_combo(ctx, raw_bits, raw_len,
			                   profile, slice, flips, 1))
				return 1;
		}
	}
	if (ctx->fix_bits >= 2) {
		for (int a = 0; a < candidate_count - 1; a++) {
			flips[0] = candidate_bits[a];
			for (int b = a + 1; b < candidate_count; b++) {
				flips[1] = candidate_bits[b];
				if (try_soft_combo(ctx, raw_bits, raw_len,
				                   profile, slice, flips, 2))
					return 1;
			}
		}
	}
	if (ctx->fix_bits >= 3) {
		for (int a = 0; a < candidate_count - 2; a++) {
			flips[0] = candidate_bits[a];
			for (int b = a + 1; b < candidate_count - 1; b++) {
				flips[1] = candidate_bits[b];
				for (int c = b + 1; c < candidate_count; c++) {
					flips[2] = candidate_bits[c];
					if (try_soft_combo(ctx, raw_bits, raw_len,
					                   profile, slice, flips, 3))
						return 1;
				}
			}
		}
	}
	return 0;
}

static int try_fix_raw_contiguous_bits(dw_ctx_t *ctx,
                                       const uint8_t *raw_bits, int raw_len,
                                       char profile, int slice, int nr_bits) {
	if (raw_len > MAX_REPAIR_BITS) {
		ctx->repair_skipped_count++;
		return 0;
	}

	uint8_t fixed_frame[MAX_FRAME_LEN];
	int fixed_len = 0;
	for (int bit = 0; bit <= raw_len - nr_bits; bit++) {
		int flips[3];
		for (int i = 0; i < nr_bits; i++)
			flips[i] = bit + i;
		if (decode_raw_block(raw_bits, raw_len, bit, nr_bits,
		                     fixed_frame, &fixed_len) &&
		    emit_repaired_raw_frame(ctx, fixed_frame, fixed_len,
		                            profile, slice, nr_bits, flips, 0)) {
			return 1;
		}
	}
	return 0;
}

static int try_fix_raw_frame(dw_ctx_t *ctx,
                             const uint8_t *raw_bits,
                             const uint16_t *raw_conf,
                             int raw_len,
                             char profile, int slice) {
	if (ctx->fix_bits >= 1 &&
	    try_fix_raw_soft_bits(ctx, raw_bits, raw_conf, raw_len,
	                          profile, slice))
		return 1;
	if (ctx->fix_bits >= 1 &&
	    try_fix_raw_contiguous_bits(ctx, raw_bits, raw_len,
	                                profile, slice, 1))
		return 1;
	if (ctx->fix_bits >= 2 &&
	    try_fix_raw_contiguous_bits(ctx, raw_bits, raw_len,
	                                profile, slice, 2))
		return 1;
	if (ctx->fix_bits >= 3 &&
	    try_fix_raw_contiguous_bits(ctx, raw_bits, raw_len,
	                                profile, slice, 3))
		return 1;
	return 0;
}

static void append_raw_bit(slicer_t *s, int raw, uint16_t confidence) {
	if (s->raw_len < MAX_RAW_BITS) {
		s->raw_bits[s->raw_len] = raw ? 1 : 0;
		s->raw_conf[s->raw_len] = confidence;
		s->raw_len++;
	} else {
		s->olen = -1;
		s->frame_len = 0;
		s->raw_len = 0;
	}
}

static void chop_raw_bits(slicer_t *s, int count) {
	if (s->raw_len > count)
		s->raw_len -= count;
	else
		s->raw_len = 0;
}

static void reset_slicer(slicer_t *s) {
	s->pll = 0;
	s->prev_pll = 0;
	s->prev_demod_data = 0;
	s->prev_raw = 0;
	s->pat_det = 0;
	s->oacc = 0;
	s->olen = -1;
	s->frame_len = 0;
	s->raw_len = 0;
}

static void hdlc_rec_bit(dw_ctx_t *ctx, slicer_t *h, int raw,
                         uint16_t confidence, char profile, int slice) {
	int dbit = (raw == h->prev_raw);
	h->prev_raw = raw;
	ctx->bit_count++;

	h->pat_det >>= 1;
	if (dbit) {
		h->pat_det |= 0x80;
	}
	append_raw_bit(h, raw, confidence);

	if (h->pat_det == 0x7e) {
		ctx->flag_count++;
		chop_raw_bits(h, 8);
		if (h->olen == 7 && h->frame_len >= MIN_FRAME_LEN) {
			ctx->frame_candidate_count++;
			uint16_t actual = (uint16_t)(h->frame[h->frame_len - 2] |
				(h->frame[h->frame_len - 1] << 8));
			uint16_t expected = ax25_fcs(h->frame, h->frame_len - 2);
			if (actual == expected) {
				ctx->valid_frame_count++;
				emit_frame(ctx, h->frame, h->frame_len - 2);
			} else {
				ctx->bad_fcs_count++;
				log_frame_candidate(ctx, h->frame, h->frame_len,
					actual, expected, profile, slice);
				try_fix_raw_frame(ctx, h->raw_bits, h->raw_conf,
					h->raw_len, profile, slice);
			}
		} else if (h->raw_len >= MIN_FRAME_LEN * 8) {
			uint8_t frame[MAX_FRAME_LEN];
			int frame_len = 0;
			ctx->frame_candidate_count++;
			if (decode_raw_block(h->raw_bits, h->raw_len, -1, 0,
			                     frame, &frame_len) && frame_fcs_ok(frame, frame_len)) {
				ctx->valid_frame_count++;
				emit_frame(ctx, frame, frame_len - 2);
			} else {
				if (frame_len >= MIN_FRAME_LEN) {
					uint16_t actual = (uint16_t)(frame[frame_len - 2] |
						(frame[frame_len - 1] << 8));
					uint16_t expected = ax25_fcs(frame, frame_len - 2);
					ctx->bad_fcs_count++;
					log_frame_candidate(ctx, frame, frame_len,
						actual, expected, profile, slice);
				}
				try_fix_raw_frame(ctx, h->raw_bits, h->raw_conf,
					h->raw_len, profile, slice);
			}
		} else if (h->olen == 7) {
			ctx->short_frame_count++;
		}
		h->olen = 0;
		h->frame_len = 0;
		h->oacc = 0;
		h->raw_len = 0;
		append_raw_bit(h, h->prev_raw, 65535);
	} else if (h->pat_det == 0xfe) {
		ctx->abort_count++;
		h->olen = -1;
		h->frame_len = 0;
		h->oacc = 0;
		h->raw_len = 0;
	} else if ((h->pat_det & 0xfc) == 0x7c) {
		return;
	} else if (h->olen >= 0) {
		h->oacc >>= 1;
		if (dbit) {
			h->oacc |= 0x80;
		}
		h->olen++;
		if (h->olen == 8) {
			h->olen = 0;
			if (h->frame_len < MAX_FRAME_LEN) {
				h->frame[h->frame_len++] = h->oacc;
			} else {
				h->olen = -1;
				h->frame_len = 0;
			}
		}
	}
}

static void nudge_pll(dw_ctx_t *ctx, demod_t *d, int slice,
                      float demod_out, float amplitude) {
	slicer_t *s = &d->slicer[slice];
	s->prev_pll = s->pll;
	s->pll = (int32_t)((uint32_t)s->pll + (uint32_t)d->pll_step_per_sample);

	if (s->pll < 0 && s->prev_pll > 0) {
		hdlc_rec_bit(ctx, s, demod_out > 0.0f,
		             bit_confidence(demod_out, amplitude),
		             d->profile, slice);
	}

	int demod_data = demod_out > 0.0f;
	if (demod_data != s->prev_demod_data) {
		float inertia = (s->olen >= 0) ? d->pll_locked_inertia : d->pll_searching_inertia;
		s->pll = (int32_t)((float)s->pll * inertia);
	}
	s->prev_demod_data = demod_data;
}

static void demod_init_one(demod_t *d, int sample_rate, char profile) {
	memset(d, 0, sizeof(*d));
	char requested_profile = profile;
	d->profile = profile;
	d->sample_rate = sample_rate;
	d->num_slicers = MAX_SLICERS;
	d->pll_step_per_sample = (int32_t)llround(TICKS_PER_PLL_CYCLE * 1200.0 / (double)sample_rate);
	d->agc_fast_attack = 0.70f;
	d->agc_slow_decay = 0.000090f;
	d->pll_locked_inertia = 0.74f;
	d->pll_searching_inertia = 0.50f;
	d->use_prefilter = 1;
	d->m_peak = d->s_peak = 0.0f;
	d->m_valley = d->s_valley = 0.0f;

	if (profile == 'B' || profile == 'D') {
		d->profile = 'B';
		float pre_sym = 8.163f;
		d->pre_filter_taps = ((int)(pre_sym * (float)sample_rate / 1200.0f)) | 1;
		if (d->pre_filter_taps > MAX_FILTER_SIZE)
			d->pre_filter_taps = MAX_FILTER_SIZE | 1;
		if (d->pre_filter_taps > MAX_FILTER_SIZE)
			d->pre_filter_taps = MAX_FILTER_SIZE;
		float width = requested_profile == 'D' ? 0.28f : 0.19f;
		float f1 = (1700.0f - width * 1200.0f) / (float)sample_rate;
		float f2 = (1700.0f + width * 1200.0f) / (float)sample_rate;
		gen_bandpass(f1, f2, d->pre_filter, d->pre_filter_taps);

		d->lp_filter_taps = ((int)(2.0f * (float)sample_rate / 1200.0f)) | 1;
		if (d->lp_filter_taps > MAX_FILTER_SIZE)
			d->lp_filter_taps = MAX_FILTER_SIZE;
		gen_rrc_lowpass(d->lp_filter, d->lp_filter_taps,
			requested_profile == 'D' ? 0.55f : 0.40f,
			(float)sample_rate / 1200.0f);
		d->c_osc_delta = (uint32_t)llround(4294967296.0 * 1700.0 / (double)sample_rate);
		d->normalize_rpsam = 1.0f / (0.5f * fabsf(1200.0f - 2200.0f) * 2.0f * (float)M_PI / (float)sample_rate);
	} else {
		d->profile = 'A';
		float pre_sym = (requested_profile == 'C' ? 300.0f : 383.0f) * 1200.0f / 44100.0f;
		d->pre_filter_taps = ((int)(pre_sym * (float)sample_rate / 1200.0f)) | 1;
		if (d->pre_filter_taps > MAX_FILTER_SIZE)
			d->pre_filter_taps = MAX_FILTER_SIZE;
		float width = requested_profile == 'C' ? 0.22f : 0.155f;
		float f1 = (1200.0f - width * 1200.0f) / (float)sample_rate;
		float f2 = (2200.0f + width * 1200.0f) / (float)sample_rate;
		gen_bandpass(f1, f2, d->pre_filter, d->pre_filter_taps);

		d->lp_filter_taps = ((int)((requested_profile == 'C' ? 2.40f : 2.80f) *
			(float)sample_rate / 1200.0f)) | 1;
		if (d->lp_filter_taps > MAX_FILTER_SIZE)
			d->lp_filter_taps = MAX_FILTER_SIZE;
		gen_rrc_lowpass(d->lp_filter, d->lp_filter_taps,
			requested_profile == 'C' ? 0.35f : 0.20f,
			(float)sample_rate / 1200.0f);
		d->m_osc_delta = (uint32_t)llround(4294967296.0 * 1200.0 / (double)sample_rate);
		d->s_osc_delta = (uint32_t)llround(4294967296.0 * 2200.0 / (double)sample_rate);
	}

	if ((d->pre_filter_taps & 1) == 0)
		d->pre_filter_taps--;
	if ((d->lp_filter_taps & 1) == 0)
		d->lp_filter_taps--;
	for (int i = 0; i < MAX_SLICERS; i++) {
		reset_slicer(&d->slicer[i]);
	}
}

static void demod_process_sample(dw_ctx_t *ctx, demod_t *d, int sample) {
	float fsam = (float)sample / 16384.0f;
	if (d->use_prefilter) {
		push_sample(fsam, d->raw_cb, d->pre_filter_taps);
		fsam = convolve(d->raw_cb, d->pre_filter, d->pre_filter_taps);
	}

	if (d->profile == 'B') {
		push_sample(fsam * fcos256(d->c_osc_phase), d->c_I_raw, d->lp_filter_taps);
		push_sample(fsam * fsin256(d->c_osc_phase), d->c_Q_raw, d->lp_filter_taps);
		d->c_osc_phase += d->c_osc_delta;
		float c_i = convolve(d->c_I_raw, d->lp_filter, d->lp_filter_taps);
		float c_q = convolve(d->c_Q_raw, d->lp_filter, d->lp_filter_taps);
		float phase = atan2f(c_q, c_i);
		float rate = phase - d->prev_phase;
		if (rate > (float)M_PI) rate -= 2.0f * (float)M_PI;
		else if (rate < -(float)M_PI) rate += 2.0f * (float)M_PI;
		d->prev_phase = phase;
		float norm_rate = rate * d->normalize_rpsam;
		for (int slice = 0; slice < d->num_slicers; slice++) {
			float offset = -0.5f + (float)slice * (1.0f / (float)(d->num_slicers - 1));
			nudge_pll(ctx, d, slice, norm_rate + offset, 1.0f);
		}
		return;
	}

	push_sample(fsam * fcos256(d->m_osc_phase), d->m_I_raw, d->lp_filter_taps);
	push_sample(fsam * fsin256(d->m_osc_phase), d->m_Q_raw, d->lp_filter_taps);
	d->m_osc_phase += d->m_osc_delta;
	push_sample(fsam * fcos256(d->s_osc_phase), d->s_I_raw, d->lp_filter_taps);
	push_sample(fsam * fsin256(d->s_osc_phase), d->s_Q_raw, d->lp_filter_taps);
	d->s_osc_phase += d->s_osc_delta;

	float m_i = convolve(d->m_I_raw, d->lp_filter, d->lp_filter_taps);
	float m_q = convolve(d->m_Q_raw, d->lp_filter, d->lp_filter_taps);
	float s_i = convolve(d->s_I_raw, d->lp_filter, d->lp_filter_taps);
	float s_q = convolve(d->s_Q_raw, d->lp_filter, d->lp_filter_taps);
	float m_amp = fast_hypot(m_i, m_q);
	float s_amp = fast_hypot(s_i, s_q);

	(void)agc(m_amp, d->agc_fast_attack, d->agc_slow_decay, &d->m_peak, &d->m_valley);
	(void)agc(s_amp, d->agc_fast_attack, d->agc_slow_decay, &d->s_peak, &d->s_valley);

	for (int slice = 0; slice < d->num_slicers; slice++) {
		float demod_out = m_amp - s_amp * space_gain[slice];
		float amp = 0.5f * (d->m_peak - d->m_valley +
			(d->s_peak - d->s_valley) * space_gain[slice]);
		if (amp < 0.0000001f)
			amp = 1.0f;
		nudge_pll(ctx, d, slice, demod_out, amp);
	}
}

static dw_ctx_t g_ctx;

bool aprs_decoder_init(int sample_rate,
                       int fix_bits,
                       char profile,
                       aprs_decoder_frame_cb_t frame_cb,
                       void *user) {
	if (sample_rate < 8000 || frame_cb == NULL)
		return false;
	init_tables();
	dw_ctx_t *ctx = &g_ctx;
	memset(ctx, 0, sizeof(*ctx));
	ctx->frame_cb = frame_cb;
	ctx->frame_user = user;
	ctx->initialized = true;
	ctx->sample_rate = sample_rate;
	if (fix_bits < 0)
		fix_bits = 0;
	if (fix_bits > 3)
		fix_bits = 3;
	ctx->fix_bits = fix_bits;
	ctx->last_frame_sample = -sample_rate;
	ctx->profile_label = profile;
	switch (profile) {
	case 'A':
	case 'a':
		ctx->num_demods = 1;
		demod_init_one(&ctx->demod[0], sample_rate, 'A');
		profile = 'A';
		break;
	case 'B':
	case 'b':
		ctx->num_demods = 1;
		demod_init_one(&ctx->demod[0], sample_rate, 'B');
		profile = 'B';
		break;
	case 'C':
	case 'c':
		ctx->num_demods = 1;
		demod_init_one(&ctx->demod[0], sample_rate, 'C');
		profile = 'C';
		break;
	case 'D':
	case 'd':
		ctx->num_demods = 1;
		demod_init_one(&ctx->demod[0], sample_rate, 'D');
		profile = 'D';
		break;
	default:
		ctx->num_demods = 1;
		demod_init_one(&ctx->demod[0], sample_rate, 'A');
		profile = 'A';
		break;
	}
	ctx->profile_label = profile;
	LOGD("native Dire Wolf core created sample_rate=%d fix_bits=%d profile=%c slicers=%d",
	     sample_rate, ctx->fix_bits, profile, MAX_SLICERS);
	return true;
}

static void aprs_decoder_process_one(dw_ctx_t *ctx, int sample) {
	for (int d = 0; d < ctx->num_demods; d++) {
		demod_process_sample(ctx, &ctx->demod[d], sample);
	}
	ctx->sample_index++;
}

void aprs_decoder_process_samples(const int16_t *samples, uint16_t sample_count) {
	dw_ctx_t *ctx = &g_ctx;
	if (!ctx->initialized || samples == NULL || sample_count == 0)
		return;
	for (uint16_t i = 0; i < sample_count; i++) {
		aprs_decoder_process_one(ctx, samples[i]);
	}
	if (ctx->sample_index - ctx->last_diag_sample >= (int64_t)ctx->sample_rate * 5) {
		LOGD("diag samples=%lld bits=%lld flags=%lld candidates=%lld ok=%lld dup=%lld corrected1=%lld corrected2=%lld corrected3=%lld soft1=%lld soft2=%lld soft3=%lld soft_attempts=%lld repair_skip=%lld bad_fcs=%lld short=%lld aborts=%lld",
		     (long long)ctx->sample_index,
		     (long long)ctx->bit_count,
		     (long long)ctx->flag_count,
		     (long long)ctx->frame_candidate_count,
		     (long long)ctx->valid_frame_count,
		     (long long)ctx->duplicate_frame_count,
		     (long long)ctx->corrected_1bit_count,
		     (long long)ctx->corrected_2bit_count,
		     (long long)ctx->corrected_3bit_count,
		     (long long)ctx->soft_corrected_1bit_count,
		     (long long)ctx->soft_corrected_2bit_count,
		     (long long)ctx->soft_corrected_3bit_count,
		     (long long)ctx->soft_repair_attempt_count,
		     (long long)ctx->repair_skipped_count,
		     (long long)ctx->bad_fcs_count,
		     (long long)ctx->short_frame_count,
		     (long long)ctx->abort_count);
		ctx->last_diag_sample = ctx->sample_index;
	}
}

void aprs_decoder_process_pcm16le(const uint8_t *samples, uint16_t byte_len) {
	dw_ctx_t *ctx = &g_ctx;
	if (!ctx->initialized || samples == NULL || byte_len < 2)
		return;
	int length = byte_len / 2;
	for (int i = 0; i < length; i++) {
		uint16_t raw = (uint16_t)samples[i * 2] | ((uint16_t)samples[i * 2 + 1] << 8);
		aprs_decoder_process_one(ctx, (int16_t)raw);
	}
	if (ctx->sample_index - ctx->last_diag_sample >= (int64_t)ctx->sample_rate * 5) {
		LOGD("diag samples=%lld bits=%lld flags=%lld candidates=%lld ok=%lld dup=%lld corrected1=%lld corrected2=%lld corrected3=%lld soft1=%lld soft2=%lld soft3=%lld soft_attempts=%lld repair_skip=%lld bad_fcs=%lld short=%lld aborts=%lld",
		     (long long)ctx->sample_index,
		     (long long)ctx->bit_count,
		     (long long)ctx->flag_count,
		     (long long)ctx->frame_candidate_count,
		     (long long)ctx->valid_frame_count,
		     (long long)ctx->duplicate_frame_count,
		     (long long)ctx->corrected_1bit_count,
		     (long long)ctx->corrected_2bit_count,
		     (long long)ctx->corrected_3bit_count,
		     (long long)ctx->soft_corrected_1bit_count,
		     (long long)ctx->soft_corrected_2bit_count,
		     (long long)ctx->soft_corrected_3bit_count,
		     (long long)ctx->soft_repair_attempt_count,
		     (long long)ctx->repair_skipped_count,
		     (long long)ctx->bad_fcs_count,
		     (long long)ctx->short_frame_count,
		     (long long)ctx->abort_count);
		ctx->last_diag_sample = ctx->sample_index;
	}
}

void aprs_decoder_get_stats(aprs_decoder_stats_t *stats) {
	if (stats == NULL)
		return;
	dw_ctx_t *ctx = &g_ctx;
	memset(stats, 0, sizeof(*stats));
	stats->sample_index = ctx->sample_index;
	stats->bit_count = ctx->bit_count;
	stats->flag_count = ctx->flag_count;
	stats->frame_candidate_count = ctx->frame_candidate_count;
	stats->valid_frame_count = ctx->valid_frame_count;
	stats->duplicate_frame_count = ctx->duplicate_frame_count;
	stats->bad_fcs_count = ctx->bad_fcs_count;
	stats->corrected_1bit_count = ctx->corrected_1bit_count;
	stats->corrected_2bit_count = ctx->corrected_2bit_count;
	stats->corrected_3bit_count = ctx->corrected_3bit_count;
	stats->short_frame_count = ctx->short_frame_count;
	stats->abort_count = ctx->abort_count;
}
