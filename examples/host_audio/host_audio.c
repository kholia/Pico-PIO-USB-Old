/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2021 sekigon-gonnoc
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "hardware/clocks.h"
#include "hardware/sync.h"
#include "hardware/vreg.h"
#include "pico/bootrom.h"
#include "pico/multicore.h"
#include "pico/mutex.h"
#include "pico/stdlib.h"

#include "pio_usb.h"
#include "pio_usb_ll.h"
#include "tusb.h"
#include "class/audio/audio.h"
#include "host/hcd.h"
#include "aprs_decoder.h"

//--------------------------------------------------------------------+
// Configuration
//--------------------------------------------------------------------+

#define PIO_USB_RHPORT 1
#define PIO_USB_ROOT   0
#define PIO_USB_DP_PIN 28
#define HOST_AUDIO_BUILD_TAG "host-audio-aprs-core1-240mhz-v10"

#define AUDIO_SAMPLE_RATE_HZ 48000u
#define SYS_CLOCK_KHZ        240000u
#define APRS_DECODER_SAMPLE_RATE_HZ 12000u
#define APRS_INPUT_DECIMATION       (AUDIO_SAMPLE_RATE_HZ / APRS_DECODER_SAMPLE_RATE_HZ)
#define APRS_QUEUE_SAMPLES          2048u
#define APRS_QUEUE_MASK             (APRS_QUEUE_SAMPLES - 1u)
#define APRS_DECODE_CHUNK_SAMPLES   4u

#define TUNE_UNIT_SAMPLES       (AUDIO_SAMPLE_RATE_HZ / 10u)
#define TUNE_RAMP_SAMPLES       (AUDIO_SAMPLE_RATE_HZ / 200u)
#define TUNE_AMPLITUDE          5600u
#define TUNE_REST               0u
#define TUNE_NOTE_C5            46819617u
#define TUNE_NOTE_D5            52553399u
#define TUNE_NOTE_E5            58988691u
#define TUNE_NOTE_G5            70150238u
#define TUNE_NOTE_A5            78741067u

#if (APRS_QUEUE_SAMPLES & (APRS_QUEUE_SAMPLES - 1u)) != 0
#error APRS_QUEUE_SAMPLES must be a power of two
#endif

typedef struct {
  uint8_t daddr;
  uint8_t itf_num;
  uint8_t alt;
  tusb_desc_endpoint_t ep_desc;
  uint16_t packet_size;
  volatile bool active;
  volatile uint32_t packet_count;
  volatile uint32_t total_bytes;
  volatile uint32_t error_count;
  volatile uint32_t sample_count;
  volatile uint64_t abs_sum;
  volatile uint16_t peak_abs;
  volatile uint32_t clip_count;
  uint8_t tune_step_index;
  uint32_t tune_step_pos;
  uint32_t tone_phase;
  CFG_TUSB_MEM_ALIGN uint8_t buffer[512];
} audio_stream_t;

typedef struct {
  uint32_t phase_step;
  uint8_t units;
} tune_step_t;

static tune_step_t const speaker_tune[] = {
  {TUNE_NOTE_A5, 1},
  {TUNE_NOTE_E5, 1},
  {TUNE_REST,    1},
  {TUNE_NOTE_A5, 1},
  {TUNE_NOTE_E5, 1},
  {TUNE_REST,    1},
  {TUNE_NOTE_D5, 2},
  {TUNE_REST,    1},
  {TUNE_NOTE_C5, 2},
  {TUNE_REST,   18},
};

static audio_stream_t stream_in;
static audio_stream_t stream_out;

static CFG_TUSB_MEM_ALIGN uint8_t desc_cfg_buf[CFG_TUH_CONFIG_BUFSIZE];
auto_init_mutex(log_mutex);

#define DEBUG_LOG_SIZE 8192
static char debug_log[DEBUG_LOG_SIZE];
static size_t debug_log_len;
static bool debug_log_truncated;
static volatile bool host_attach_seen;
static volatile bool host_remove_seen;
static volatile uint16_t aprs_queue_read;
static volatile uint16_t aprs_queue_write;
static volatile uint32_t aprs_queue_dropped;
static int16_t aprs_sample_queue[APRS_QUEUE_SAMPLES];
static uint8_t aprs_decimation_phase;
static bool aprs_decoder_ready;

//--------------------------------------------------------------------+
// Native USB CDC logging
//--------------------------------------------------------------------+

static int log_vprintf(const char *fmt, va_list ap) {
  char buf[256];
  int len = vsnprintf(buf, sizeof(buf), fmt, ap);

  if (len <= 0) {
    return len;
  }

  if (len >= (int) sizeof(buf)) {
    len = (int) sizeof(buf) - 1;
  }

  mutex_enter_blocking(&log_mutex);
  if (tud_cdc_connected()) {
    tud_cdc_write(buf, (uint32_t) len);
    tud_cdc_write_flush();
  }
  mutex_exit(&log_mutex);

  return len;
}

int host_audio_debug_printf(const char *fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  int len = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  if (len <= 0) {
    return len;
  }

  size_t copy_len = (size_t) len;
  if (copy_len >= sizeof(buf)) {
    copy_len = sizeof(buf) - 1;
  }

  mutex_enter_blocking(&log_mutex);
  size_t const available = DEBUG_LOG_SIZE - debug_log_len;
  if (copy_len <= available) {
    memcpy(debug_log + debug_log_len, buf, copy_len);
    debug_log_len += copy_len;
  } else {
    debug_log_truncated = true;
  }
  mutex_exit(&log_mutex);

  return len;
}

static void log_printf(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  (void) log_vprintf(fmt, ap);
  va_end(ap);
}

static void buffer_debug_printf(const char *fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  int len = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  if (len <= 0) {
    return;
  }

  size_t copy_len = (size_t) len;
  if (copy_len >= sizeof(buf)) {
    copy_len = sizeof(buf) - 1;
  }

  mutex_enter_blocking(&log_mutex);
  size_t const available = DEBUG_LOG_SIZE - debug_log_len;
  if (copy_len <= available) {
    memcpy(debug_log + debug_log_len, buf, copy_len);
    debug_log_len += copy_len;
  } else {
    debug_log_truncated = true;
  }
  mutex_exit(&log_mutex);
}

static void flush_debug_log(void) {
  if (!tud_cdc_connected()) {
    return;
  }

  mutex_enter_blocking(&log_mutex);

  if (debug_log_len > 0) {
    tud_cdc_write(debug_log, (uint32_t) debug_log_len);
    debug_log_len = 0;
  }

  if (debug_log_truncated) {
    static char const truncated_msg[] = "\r\n[TinyUSB debug log truncated]\r\n";
    tud_cdc_write(truncated_msg, sizeof(truncated_msg) - 1);
    debug_log_truncated = false;
  }

  tud_cdc_write_flush();
  mutex_exit(&log_mutex);
}

static void ax25_addr_to_text(uint8_t const *addr, char *out, size_t out_len) {
  size_t used = 0;

  if (out_len == 0) {
    return;
  }

  for (uint8_t i = 0; i < 6 && used + 1 < out_len; i++) {
    char c = (char) (addr[i] >> 1);
    if (c == ' ') {
      break;
    }
    out[used++] = c;
  }
  out[used] = '\0';

  uint8_t const ssid = (addr[6] >> 1) & 0x0f;
  if (ssid != 0 && used + 1 < out_len) {
    (void) snprintf(out + used, out_len - used, "-%u", ssid);
  }
}

static void aprs_frame_received(void *user, uint8_t const *frame, int len) {
  (void) user;

  if (len < 16) {
    buffer_debug_printf("APRS frame: %d bytes\r\n", len);
    return;
  }

  uint8_t addr_count = 0;
  for (uint16_t offset = 0; offset + 7 <= (uint16_t) len && addr_count < 10; offset += 7) {
    addr_count++;
    if (frame[offset + 6] & 0x01) {
      break;
    }
  }

  uint16_t const control_offset = (uint16_t) addr_count * 7u;
  if (addr_count < 2 || control_offset + 2u > (uint16_t) len) {
    buffer_debug_printf("APRS frame: %d bytes, invalid AX.25 address field\r\n", len);
    return;
  }

  char dst[16];
  char src[16];
  char path[96] = "";
  ax25_addr_to_text(frame, dst, sizeof(dst));
  ax25_addr_to_text(frame + 7, src, sizeof(src));

  size_t path_used = 0;
  for (uint8_t addr = 2; addr < addr_count; addr++) {
    char digi[16];
    ax25_addr_to_text(frame + (uint16_t) addr * 7u, digi, sizeof(digi));
    int written = snprintf(path + path_used, sizeof(path) - path_used,
                           ",%s", digi);
    if (written <= 0) {
      break;
    }
    path_used += (size_t) written;
    if (path_used >= sizeof(path)) {
      path[sizeof(path) - 1] = '\0';
      break;
    }
  }

  char payload[160];
  uint16_t const payload_offset = control_offset + 2u;
  size_t payload_len = 0;
  if (frame[control_offset] == 0x03 && frame[control_offset + 1] == 0xf0 &&
      payload_offset < (uint16_t) len) {
    uint16_t const available = (uint16_t) len - payload_offset;
    payload_len = tu_min16(available, (uint16_t) sizeof(payload) - 1u);
    for (size_t i = 0; i < payload_len; i++) {
      uint8_t const ch = frame[payload_offset + i];
      payload[i] = (ch >= 0x20 && ch <= 0x7e) ? (char) ch : '.';
    }
  }
  payload[payload_len] = '\0';

  buffer_debug_printf("APRS: %s>%s%s:%s\r\n", src, dst, path, payload);
}

void tuh_event_hook_cb(uint8_t rhport, uint32_t eventid, bool in_isr) {
  if (rhport == PIO_USB_RHPORT && eventid == HCD_EVENT_DEVICE_ATTACH) {
    host_attach_seen = true;
  } else if (rhport == PIO_USB_RHPORT && eventid == HCD_EVENT_DEVICE_REMOVE) {
    host_remove_seen = true;
  }

  if (eventid == HCD_EVENT_DEVICE_ATTACH || eventid == HCD_EVENT_DEVICE_REMOVE) {
    buffer_debug_printf("USBH event: rhport=%u event=%lu in_isr=%u\r\n",
                        rhport, (unsigned long) eventid, in_isr ? 1u : 0u);
  }
}

static void poll_cdc_commands(void) {
  if (!tud_cdc_connected() || !tud_cdc_available()) {
    return;
  }

  while (tud_cdc_available()) {
    uint8_t c;
    if (tud_cdc_read(&c, 1) != 1) {
      break;
    }

    if (c == 'r' || c == 'R') {
      log_printf("Resetting to bootloader...\r\n");
      sleep_ms(100);
      reset_usb_boot(0, 0);
    }
  }
}

static const char *line_state_name(port_pin_status_t line_state) {
  switch (line_state) {
    case PORT_PIN_SE0:
      return "SE0";
    case PORT_PIN_FS_IDLE:
      return "FS_IDLE";
    case PORT_PIN_LS_IDLE:
      return "LS_IDLE";
    case PORT_PIN_SE1:
      return "SE1";
    default:
      return "?";
  }
}

static void log_pio_host_state(void) {
  root_port_t *root = PIO_USB_ROOT_PORT(0);

  if (!root->initialized) {
    log_printf("PIO-USB host not initialized yet on GP%u/GP%u\r\n",
               PIO_USB_DP_PIN, PIO_USB_DP_PIN + 1);
    return;
  }

  port_pin_status_t line_state = pio_usb_bus_get_line_state(root);
  log_printf("PIO-USB GP%u/GP%u line=%s connected=%u suspended=%u speed=%s\r\n",
             root->pin_dp, root->pin_dm, line_state_name(line_state),
             root->connected ? 1u : 0u, root->suspended ? 1u : 0u,
             root->is_fullspeed ? "FS" : "LS");
}

static void recover_lost_attach_event(void) {
  static bool attach_recovery_queued;
  root_port_t *root = PIO_USB_ROOT_PORT(0);

  if (attach_recovery_queued || !root->initialized || !root->connected ||
      stream_in.active || stream_out.active) {
    return;
  }

  attach_recovery_queued = true;
  log_printf("Forcing TinyUSB attach event on rhport %u (host_attach_seen=%u)\r\n",
             PIO_USB_RHPORT, host_attach_seen ? 1u : 0u);
  hcd_event_device_attach(PIO_USB_RHPORT, false);
}

//--------------------------------------------------------------------+
// Audio streaming
//--------------------------------------------------------------------+

static uint16_t ep_packet_size(tusb_desc_endpoint_t const *ep) {
  uint16_t const descriptor_size = (uint16_t) (tu_le16toh(ep->wMaxPacketSize) & 0x07ff);
  uint16_t max_size = (uint16_t) sizeof(stream_in.buffer);

  if (ep->bEndpointAddress & TUSB_DIR_IN_MASK) {
    uint16_t const rx_payload_size =
        (uint16_t) (sizeof(PIO_USB_PIO_PORT(PIO_USB_ROOT)->usb_rx_buffer) - 4u);
    max_size = tu_min16(max_size, rx_payload_size);
  } else {
    max_size = tu_min16(max_size, (uint16_t) PIO_USB_EP_SIZE);
  }

  return tu_min16(descriptor_size, max_size);
}

static void reset_stream(audio_stream_t *stream) {
  memset(stream, 0, sizeof(*stream));
}

static bool stream_is_configured(audio_stream_t const *stream) {
  return stream->daddr != 0 &&
         stream->ep_desc.bEndpointAddress != 0 &&
         stream->packet_size != 0;
}

static void reset_stream_stats(audio_stream_t *stream) {
  stream->packet_count = 0;
  stream->total_bytes = 0;
  stream->error_count = 0;
  stream->sample_count = 0;
  stream->abs_sum = 0;
  stream->peak_abs = 0;
  stream->clip_count = 0;
}

static uint32_t pcm_level_percent(uint32_t abs_value) {
  if (abs_value > 32768u) {
    abs_value = 32768u;
  }

  return (abs_value * 100u + 16384u) / 32768u;
}

static void analyze_pcm16le(audio_stream_t *stream, uint8_t const *buffer, uint16_t len) {
  for (uint16_t offset = 0; offset + 1 < len; offset += 2) {
    int16_t const sample = (int16_t) ((uint16_t) buffer[offset] |
                                     ((uint16_t) buffer[offset + 1] << 8));
    uint32_t const abs_sample = sample == INT16_MIN ?
                                32768u :
                                (uint32_t) (sample < 0 ? -sample : sample);

    stream->sample_count++;
    stream->abs_sum += abs_sample;

    if (abs_sample > stream->peak_abs) {
      stream->peak_abs = (uint16_t) abs_sample;
    }

    if (abs_sample >= 32760u) {
      stream->clip_count++;
    }
  }
}

static uint16_t aprs_queue_count(void) {
  return (uint16_t) ((aprs_queue_write - aprs_queue_read) & APRS_QUEUE_MASK);
}

static bool aprs_queue_pop(int16_t *sample) {
  uint16_t const read = aprs_queue_read;
  if (read == aprs_queue_write) {
    return false;
  }

  __mem_fence_acquire();
  *sample = aprs_sample_queue[read];
  aprs_queue_read = (uint16_t) ((read + 1u) & APRS_QUEUE_MASK);
  return true;
}

static void aprs_queue_push(int16_t sample) {
  uint16_t const write = aprs_queue_write;
  uint16_t const next = (uint16_t) ((write + 1u) & APRS_QUEUE_MASK);

  if (next == aprs_queue_read) {
    aprs_queue_dropped++;
    return;
  }

  aprs_sample_queue[write] = sample;
  __mem_fence_release();
  aprs_queue_write = next;
}

static void enqueue_aprs_samples_pcm16le(uint8_t const *buffer, uint16_t len) {
  if (!aprs_decoder_ready) {
    return;
  }

  for (uint16_t offset = 0; offset + 1 < len; offset += 2) {
    int16_t const sample = (int16_t) ((uint16_t) buffer[offset] |
                                     ((uint16_t) buffer[offset + 1] << 8));

    if (aprs_decimation_phase == 0) {
      aprs_queue_push(sample);
    }

    aprs_decimation_phase++;
    if (aprs_decimation_phase >= APRS_INPUT_DECIMATION) {
      aprs_decimation_phase = 0;
    }
  }
}

static void service_aprs_decoder(void) {
  if (!aprs_decoder_ready) {
    return;
  }

  int16_t samples[APRS_DECODE_CHUNK_SAMPLES];
  uint16_t count = 0;
  while (count < APRS_DECODE_CHUNK_SAMPLES && aprs_queue_pop(&samples[count])) {
    count++;
  }

  if (count > 0) {
    aprs_decoder_process_samples(samples, count);
  }
}

static uint32_t tune_step_samples(tune_step_t const *step) {
  return (uint32_t) step->units * TUNE_UNIT_SAMPLES;
}

static uint32_t tune_envelope(uint32_t tone_pos, uint32_t tone_len) {
  uint32_t amplitude = TUNE_AMPLITUDE;
  uint32_t ramp_samples = TUNE_RAMP_SAMPLES;
  uint32_t const remaining = tone_len - tone_pos;

  if (ramp_samples > tone_len / 2u) {
    ramp_samples = tone_len / 2u;
  }

  if (ramp_samples == 0) {
    return amplitude;
  }

  if (tone_pos < ramp_samples) {
    amplitude = (amplitude * tone_pos) / ramp_samples;
  }

  if (remaining < ramp_samples) {
    amplitude = (amplitude * remaining) / ramp_samples;
  }

  return amplitude;
}

static tune_step_t const *current_tune_step(audio_stream_t *stream) {
  size_t const step_count = sizeof(speaker_tune) / sizeof(speaker_tune[0]);

  while (stream->tune_step_pos >= tune_step_samples(&speaker_tune[stream->tune_step_index])) {
    stream->tune_step_index++;
    if (stream->tune_step_index >= step_count) {
      stream->tune_step_index = 0;
    }

    stream->tune_step_pos = 0;
  }

  return &speaker_tune[stream->tune_step_index];
}

static int16_t next_tune_sample(audio_stream_t *stream) {
  tune_step_t const *step = current_tune_step(stream);
  uint32_t const tone_pos = stream->tune_step_pos++;

  if (step->phase_step == TUNE_REST) {
    return 0;
  }

  uint32_t const amplitude = tune_envelope(tone_pos, tune_step_samples(step));
  if (amplitude == 0) {
    return 0;
  }

  stream->tone_phase += step->phase_step;
  return (stream->tone_phase & 0x80000000u) ?
         (int16_t) amplitude : (int16_t) -(int32_t) amplitude;
}

static void put_s16le(uint8_t *buffer, uint16_t offset, int16_t sample) {
  uint16_t const raw = (uint16_t) sample;
  buffer[offset] = (uint8_t) raw;
  buffer[offset + 1] = (uint8_t) (raw >> 8);
}

static void fill_speaker_packet(audio_stream_t *stream) {
  memset(stream->buffer, 0, stream->packet_size);

  bool const stereo16 = stream->packet_size >= 4 && (stream->packet_size % 4) == 0;
  for (uint16_t offset = 0; offset + 1 < stream->packet_size;) {
    int16_t const sample = next_tune_sample(stream);
    put_s16le(stream->buffer, offset, sample);
    offset += 2;

    if (stereo16 && offset + 1 < stream->packet_size) {
      put_s16le(stream->buffer, offset, sample);
      offset += 2;
    }
  }
}

static void consume_in_packet(audio_stream_t *stream, endpoint_t *ep) {
  uint16_t len = ep->actual_len;
  if (len > sizeof(stream->buffer)) {
    len = (uint16_t) sizeof(stream->buffer);
    stream->error_count++;
  }

  stream->packet_count++;
  stream->total_bytes += len;
  analyze_pcm16le(stream, stream->buffer, len);
  enqueue_aprs_samples_pcm16le(stream->buffer, len);
  ep->new_data_flag = false;
}

static bool set_stream_interface(audio_stream_t *stream);
static void activate_remaining_stream(audio_stream_t *stream);

static void set_interface_complete(tuh_xfer_t *xfer) {
  audio_stream_t *stream = (audio_stream_t *) xfer->user_data;

  if (xfer->result != XFER_RESULT_SUCCESS) {
    log_printf("SET_INTERFACE failed: dev %u itf %u alt %u\r\n",
               stream->daddr, stream->itf_num, stream->alt);
    stream->active = false;
    activate_remaining_stream(stream);
    return;
  }

  log_printf("Activated audio stream: dev %u itf %u alt %u ep 0x%02x %u bytes\r\n",
             stream->daddr, stream->itf_num, stream->alt,
             stream->ep_desc.bEndpointAddress, stream->packet_size);

  stream->active = true;
  activate_remaining_stream(stream);
}

static bool set_stream_interface(audio_stream_t *stream) {
  if (!stream_is_configured(stream)) {
    return false;
  }

  return tuh_interface_set(stream->daddr, stream->itf_num, stream->alt,
                           set_interface_complete, (uintptr_t) stream);
}

static void activate_remaining_stream(audio_stream_t *stream) {
  audio_stream_t *other = (stream == &stream_in) ? &stream_out : &stream_in;

  if (!stream_is_configured(other) || other->active || other->daddr != stream->daddr) {
    return;
  }

  if (other->itf_num == stream->itf_num && other->alt == stream->alt) {
    other->active = true;
  } else if (!set_stream_interface(other)) {
    log_printf("Failed to queue SET_INTERFACE: dev %u itf %u alt %u\r\n",
               other->daddr, other->itf_num, other->alt);
  }
}

static void open_stream_endpoint(audio_stream_t *stream,
                                 uint8_t daddr,
                                 tusb_desc_interface_t const *itf,
                                 tusb_desc_endpoint_t const *ep) {
  if (stream_is_configured(stream)) {
    return;
  }

  stream->daddr = daddr;
  stream->itf_num = itf->bInterfaceNumber;
  stream->alt = itf->bAlternateSetting;
  stream->ep_desc = *ep;
  stream->packet_size = ep_packet_size(ep);
  stream->ep_desc.wMaxPacketSize = tu_htole16(stream->packet_size);

  if (stream->packet_size == 0 ||
      !pio_usb_host_endpoint_open(PIO_USB_ROOT, daddr, (uint8_t const *) &stream->ep_desc, false)) {
    log_printf("Failed to open ISO endpoint 0x%02x\r\n", ep->bEndpointAddress);
    reset_stream(stream);
  } else if (stream->packet_size != (tu_le16toh(ep->wMaxPacketSize) & 0x07ff)) {
    log_printf("    limiting ep 0x%02x packet from %u to %u bytes for PIO_USB_EP_SIZE\r\n",
               ep->bEndpointAddress,
               (unsigned) (tu_le16toh(ep->wMaxPacketSize) & 0x07ff),
               stream->packet_size);
  } else {
    log_printf("    opened ep 0x%02x packet %u bytes\r\n",
               ep->bEndpointAddress, stream->packet_size);
  }
}

static endpoint_t *find_stream_endpoint(audio_stream_t const *stream) {
  for (uint8_t ep_idx = 0; ep_idx < PIO_USB_EP_POOL_CNT; ep_idx++) {
    endpoint_t *ep = PIO_USB_ENDPOINT(ep_idx);
    if (ep->root_idx == PIO_USB_ROOT &&
        ep->dev_addr == stream->daddr &&
        ep->size != 0 &&
        ep->ep_num == stream->ep_desc.bEndpointAddress) {
      return ep;
    }
  }

  return NULL;
}

static void service_audio_stream(audio_stream_t *stream) {
  if (!stream->active || !stream_is_configured(stream)) {
    return;
  }

  endpoint_t *ep = find_stream_endpoint(stream);
  if (!ep) {
    return;
  }

  if (stream->ep_desc.bEndpointAddress & TUSB_DIR_IN_MASK) {
    if (ep->new_data_flag) {
      consume_in_packet(stream, ep);
    }

    if (!ep->has_transfer) {
      if (!pio_usb_host_endpoint_transfer(PIO_USB_ROOT, stream->daddr, stream->ep_desc.bEndpointAddress,
                                          stream->buffer, stream->packet_size)) {
        stream->error_count++;
        return;
      }
    }
  } else {
    if (!ep->has_transfer) {
      fill_speaker_packet(stream);
      if (pio_usb_set_out_data(ep, stream->buffer, (uint8_t) stream->packet_size) == 0) {
        stream->packet_count++;
        stream->total_bytes += stream->packet_size;
      } else {
        stream->error_count++;
      }
    }
  }
}

static void service_audio_streams(void) {
  service_audio_stream(&stream_out);
  service_audio_stream(&stream_in);
}

static void parse_config_descriptor(uint8_t daddr,
                                    uint8_t const *desc_cfg_buf,
                                    uint16_t desc_len) {
  tusb_desc_interface_t const *current_itf = NULL;
  uint8_t const *p_desc = tu_desc_next(desc_cfg_buf);
  uint8_t const *desc_end = desc_cfg_buf + desc_len;

  while (p_desc + 2 <= desc_end && p_desc + tu_desc_len(p_desc) <= desc_end) {
    if (tu_desc_len(p_desc) == 0) {
      break;
    }

    if (tu_desc_type(p_desc) == TUSB_DESC_INTERFACE) {
      current_itf = (tusb_desc_interface_t const *) p_desc;
      log_printf("  Itf %u alt %u class %u subclass %u eps %u\r\n",
                 current_itf->bInterfaceNumber, current_itf->bAlternateSetting,
                 current_itf->bInterfaceClass, current_itf->bInterfaceSubClass,
                 current_itf->bNumEndpoints);
    } else if (tu_desc_type(p_desc) == TUSB_DESC_ENDPOINT && current_itf) {
      tusb_desc_endpoint_t const *ep = (tusb_desc_endpoint_t const *) p_desc;
      bool const is_audio_streaming =
          current_itf->bInterfaceClass == TUSB_CLASS_AUDIO &&
          current_itf->bInterfaceSubClass == AUDIO_SUBCLASS_STREAMING &&
          current_itf->bAlternateSetting != 0;
      bool const is_iso_data =
          ep->bmAttributes.xfer == TUSB_XFER_ISOCHRONOUS &&
          ep->bmAttributes.usage != 1;

      if (is_audio_streaming && is_iso_data) {
        log_printf("    ISO data ep 0x%02x max %u sync %u usage %u\r\n",
                   ep->bEndpointAddress,
                   (unsigned) (tu_le16toh(ep->wMaxPacketSize) & 0x07ff),
                   ep->bmAttributes.sync, ep->bmAttributes.usage);

        if (ep->bEndpointAddress & TUSB_DIR_IN_MASK) {
          open_stream_endpoint(&stream_in, daddr, current_itf, ep);
        } else {
          open_stream_endpoint(&stream_out, daddr, current_itf, ep);
        }
      }
    }

    p_desc = tu_desc_next(p_desc);
  }
}

static void config_desc_cb(tuh_xfer_t *xfer) {
  if (xfer->result != XFER_RESULT_SUCCESS) {
    log_printf("Failed to get configuration descriptor\r\n");
    return;
  }

  tusb_desc_configuration_t const *desc_cfg =
      (tusb_desc_configuration_t const *) xfer->buffer;
  uint16_t const total_len = tu_le16toh(desc_cfg->wTotalLength);

  reset_stream(&stream_in);
  reset_stream(&stream_out);

  log_printf("Parsing config descriptor (%u bytes)\r\n", total_len);
  parse_config_descriptor(xfer->daddr, xfer->buffer, total_len);

  if (!stream_is_configured(&stream_in) && !stream_is_configured(&stream_out)) {
    log_printf("No USB audio streaming ISO endpoints found\r\n");
    return;
  }

  audio_stream_t *first_stream =
      stream_is_configured(&stream_in) ? &stream_in : &stream_out;
  if (!set_stream_interface(first_stream)) {
    log_printf("Failed to queue SET_INTERFACE: dev %u itf %u alt %u\r\n",
               first_stream->daddr, first_stream->itf_num, first_stream->alt);
  }
}

//--------------------------------------------------------------------+
// Core setup
//--------------------------------------------------------------------+

void core1_main(void) {
  sleep_ms(10);

  pio_usb_configuration_t pio_cfg = PIO_USB_DEFAULT_CONFIG;
  pio_cfg.pin_dp = PIO_USB_DP_PIN;
  tuh_configure(PIO_USB_RHPORT, TUH_CFGID_RPI_PIO_USB_CONFIGURATION, &pio_cfg);
  tuh_init(PIO_USB_RHPORT);

  while (true) {
    tuh_task();
    service_aprs_decoder();
  }
}

int main(void) {
  vreg_set_voltage(VREG_VOLTAGE_1_20);
  sleep_ms(10);
  bool const clock_ok = set_sys_clock_khz(SYS_CLOCK_KHZ, true);

  tud_init(0);

  aprs_decoder_ready =
      aprs_decoder_init(APRS_DECODER_SAMPLE_RATE_HZ, 0, 'A', aprs_frame_received, NULL);

  multicore_reset_core1();
  multicore_launch_core1(core1_main);

  uint32_t last_stats_ms = 0;
  uint32_t last_wait_ms = 0;
  uint32_t last_banner_ms = 0;
  uint32_t last_aprs_dropped = 0;
  bool banner_printed = false;
  aprs_decoder_stats_t last_aprs_stats = {0};

  while (true) {
    tud_task();
    flush_debug_log();
    tud_cdc_write_flush();
    poll_cdc_commands();

    uint32_t now = to_ms_since_boot(get_absolute_time());

    service_audio_streams();

    if ((!banner_printed && tud_cdc_connected()) ||
        (now - last_banner_ms >= 5000 && !stream_in.active && !stream_out.active)) {
      banner_printed = true;
      last_banner_ms = now;
      log_printf("\r\n\r\n--- Pico-PIO-USB Host Audio Example (RP2350) ---\r\n");
      log_printf("Build: %s\r\n", HOST_AUDIO_BUILD_TAG);
      log_printf("System clock: %lu kHz (%s)\r\n",
                 (unsigned long) (clock_get_hz(clk_sys) / 1000u),
                 clock_ok ? "requested 240 MHz" : "240 MHz request failed");
      log_printf("PIO-USB host D+ GP%u, D- GP%u. Native USB CDC is used for logs.\r\n",
                 PIO_USB_DP_PIN, PIO_USB_DP_PIN + 1);
      log_printf("APRS decoder: Dire Wolf profile A, %u Hz on core1, FCS repair off, %s.\r\n",
                 APRS_DECODER_SAMPLE_RATE_HZ, aprs_decoder_ready ? "ready" : "not initialized");
      log_printf("Send 'r' over CDC to reset to the bootloader.\r\n");
    }

    if (now - last_stats_ms >= 1000) {
      last_stats_ms = now;

      if (stream_in.active) {
        uint32_t const mic_samples = stream_in.sample_count;
        uint32_t const mic_peak_percent = pcm_level_percent(stream_in.peak_abs);
        uint32_t const mic_avg_abs =
            mic_samples ? (uint32_t) (stream_in.abs_sum / mic_samples) : 0;
        uint32_t const mic_avg_percent = pcm_level_percent(mic_avg_abs);

        log_printf("Mic: %lu pkts, %lu bytes, peak %lu%%, avg %lu%%, %lu samples, %lu clips, %lu errs\r\n",
                   (unsigned long) stream_in.packet_count,
                   (unsigned long) stream_in.total_bytes,
                   (unsigned long) mic_peak_percent,
                   (unsigned long) mic_avg_percent,
                   (unsigned long) mic_samples,
                   (unsigned long) stream_in.clip_count,
                   (unsigned long) stream_in.error_count);
        reset_stream_stats(&stream_in);
      }

      if (stream_out.active) {
        log_printf("Spk: %lu pkts, %lu bytes dudee tune, %lu errs\r\n",
                   (unsigned long) stream_out.packet_count,
                   (unsigned long) stream_out.total_bytes,
                   (unsigned long) stream_out.error_count);
        reset_stream_stats(&stream_out);
      }

      if (stream_in.active && aprs_decoder_ready) {
        aprs_decoder_stats_t aprs_stats;
        aprs_decoder_get_stats(&aprs_stats);
        uint32_t const dropped = aprs_queue_dropped;
        log_printf("APRS: %lu samples, %lu bits, %lu flags, %lu candidates, %lu ok, %lu bad_fcs, %lu dup, q %u, drop %lu\r\n",
                   (unsigned long) (aprs_stats.sample_index - last_aprs_stats.sample_index),
                   (unsigned long) (aprs_stats.bit_count - last_aprs_stats.bit_count),
                   (unsigned long) (aprs_stats.flag_count - last_aprs_stats.flag_count),
                   (unsigned long) (aprs_stats.frame_candidate_count - last_aprs_stats.frame_candidate_count),
                   (unsigned long) (aprs_stats.valid_frame_count - last_aprs_stats.valid_frame_count),
                   (unsigned long) (aprs_stats.bad_fcs_count - last_aprs_stats.bad_fcs_count),
                   (unsigned long) (aprs_stats.duplicate_frame_count - last_aprs_stats.duplicate_frame_count),
                   aprs_queue_count(),
                   (unsigned long) (dropped - last_aprs_dropped));
        last_aprs_stats = aprs_stats;
        last_aprs_dropped = dropped;
      }
    }

    if (!stream_in.active && !stream_out.active && now - last_wait_ms >= 3000) {
      last_wait_ms = now;
      log_printf("Waiting for USB audio device on PIO-USB...\r\n");
      log_pio_host_state();
      recover_lost_attach_event();
    }
  }
}

//--------------------------------------------------------------------+
// TinyUSB Host callbacks
//--------------------------------------------------------------------+

void tuh_mount_cb(uint8_t daddr) {
  log_printf("Device mounted, address %u\r\n", daddr);

  if (!tuh_descriptor_get_configuration(daddr, 0, desc_cfg_buf,
                                        sizeof(desc_cfg_buf), config_desc_cb, 0)) {
    log_printf("Failed to request configuration descriptor\r\n");
  }
}

void tuh_umount_cb(uint8_t daddr) {
  log_printf("Device removed, address %u\r\n", daddr);

  if (stream_in.daddr == daddr) {
    reset_stream(&stream_in);
  }

  if (stream_out.daddr == daddr) {
    reset_stream(&stream_out);
  }
}
