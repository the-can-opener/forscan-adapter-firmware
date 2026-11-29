#include "stn_commands.h"

#include "sdkconfig.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "can_driver.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "isotp_engine.h"
#include "status_led.h"
#include "stn_filter.h"
#include "stn_state.h"
#include "transport.h"

#define CMD_MAX (2 * STN_MAX_PAYLOAD + 128)
#define STN_LINE_MAX (3 * STN_MAX_PAYLOAD + 10)
static const char *ELM_ID = "ELM327 v1.4b";
static const char *STN_FW = "STN2232 v5.10.3";
static const char *STN_FW_DATE = "STN2232 v5.10.3 [2024.02.01]";
static const char *STN_HW = "OBDLink EX r2.7.1";
static const char *STN_MFR = "OBD Solutions LLC";

static const uint8_t SEARCH_ORDER[] = {33, 34, 35, 36, 53};

static isotp_result_t s_result;
static char s_last[CMD_MAX];
static char s_line[STN_LINE_MAX];
static bool s_data_mode;
static bool s_swallow_cr;
static uint16_t s_data_need;
static uint16_t s_data_got;
static int s_data_nibble = -1;
static uint8_t s_data[STN_MAX_PAYLOAD];
static isotp_opts_t s_data_opts;

static void cr(void) {
  transport_write_str(stn_state()->linefeed ? "\r\n" : "\r");
}

static void prompt(void) { transport_write_str(">"); }

static void finish(const char *text) {
  if (text != NULL && text[0] != '\0') {
    transport_write_str(text);
    cr();
  }
  prompt();
}

static void finish_ok(void) { finish("OK"); }

static void finish_q(void) { finish("?"); }

static int append_text(int pos, const char *text) {
  int wrote;
  if (text == NULL || pos < 0 || pos >= STN_LINE_MAX) {
    return pos;
  }
  wrote = snprintf(s_line + pos, (size_t)(STN_LINE_MAX - pos), "%s", text);
  if (wrote < 0) {
    return pos;
  }
  return pos + wrote;
}

static int append_byte(int pos, uint8_t value, bool *spaced) {
  if (*spaced && stn_state()->spaces) {
    pos = append_text(pos, " ");
  }
  *spaced = true;
  if (pos < 0 || pos >= STN_LINE_MAX - 2) {
    return pos;
  }
  snprintf(s_line + pos, (size_t)(STN_LINE_MAX - pos), "%02X", value);
  return pos + 2;
}

static int append_id(int pos, uint32_t id, bool extended, bool *spaced) {
  char tmp[12];
  if (!stn_state()->headers) {
    return pos;
  }
  snprintf(tmp, sizeof(tmp), extended ? "%08lX" : "%03lX", (unsigned long)id);
  if (*spaced && stn_state()->spaces) {
    pos = append_text(pos, " ");
  }
  *spaced = true;
  return append_text(pos, tmp);
}

// ATH1 keeps the PCI byte (and CAN padding) that CAF1 otherwise removes.
static bool header_shows_wire(const can_rx_frame_t *frame) {
  const stn_state_t *state = stn_state();
  int pci_at = 0;
  uint8_t pci;
  uint8_t type;
  if (frame->rtr || frame->len == 0) {
    return false;
  }
  if (state->has_ext_addr) {
    if (frame->len < 2 || frame->data[0] != state->ext_addr) {
      return false;
    }
    pci_at = 1;
  }
  if (frame->len <= pci_at) {
    return false;
  }
  pci = frame->data[pci_at];
  type = pci >> 4;
  if (type > 2) {
    return false;
  }
  if (type == 0) {
    uint8_t slen = pci & 0x0F;
    if (slen >= 3 && frame->len > pci_at + 3 &&
        frame->data[pci_at + 1] == 0x7F && frame->data[pci_at + 3] == 0x78) {
      return false;
    }
  }
  return true;
}

static void emit_frame_line(uint32_t id, bool extended, const uint8_t *data,
                            uint8_t len) {
  const stn_state_t *state = stn_state();
  bool spaced = false;
  int pos = append_id(0, id, extended, &spaced);
  if (state->headers && state->can_display_dlc) {
    char dlc[2] = {(char)('0' + (len <= 8 ? len : 8)), '\0'};
    if (spaced && state->spaces) {
      pos = append_text(pos, " ");
    }
    spaced = true;
    pos = append_text(pos, dlc);
  }
  for (uint8_t b = 0; b < len; b++) {
    pos = append_byte(pos, data[b], &spaced);
  }
  s_line[pos < STN_LINE_MAX ? pos : STN_LINE_MAX - 1] = '\0';
  transport_write_str(s_line);
  cr();
}

static bool host_interrupted(void) { return transport_rx_pending(); }

static can_channel_t active_channel(void) {
  return stn_state()->bus == STN_BUS_MS ? CAN_CH_MS : CAN_CH_HS;
}

static void note_link(void) {
  stn_state_t *state = stn_state();
  if (state->bus == STN_BUS_MS) {
    status_led_set_link(LED_LINK_MS);
  } else if (state->kind != STN_KIND_LEGACY) {
    status_led_set_link(LED_LINK_HS);
  }
}

static bool parse_header(const char *text, uint32_t *id, bool *extended) {
  const stn_state_t *state = stn_state();
  int digits = 0;
  uint32_t value = 0;
  while (stn_hex_nibble(text[digits]) >= 0) {
    digits++;
  }
  if (text[digits] != '\0' || (digits != 3 && digits != 6 && digits != 8)) {
    return false;
  }
  if (!stn_parse_hex_u32(text, digits, &value)) {
    return false;
  }
  if (digits == 8) {
    *extended = true;
    *id = value & 0x1FFFFFFFUL;
  } else if (digits == 6 && (state->extended_id || value > 0x7FF)) {
    *extended = true;
    *id = (((uint32_t)(state->can_priority & 0x1F)) << 24) | value;
  } else {
    *extended = false;
    *id = value & 0x7FFUL;
  }
  return true;
}

static bool parse_addr_token(const char *text, size_t len, uint32_t *id,
                             bool *extended) {
  char buf[16];
  if (len == 0 || len >= sizeof(buf)) {
    return false;
  }
  memcpy(buf, text, len);
  buf[len] = '\0';
  if (len == 5 || len == 10) {
    buf[len == 5 ? 3 : 8] = '\0';
  }
  return parse_header(buf, id, extended);
}

static bool add_pair_arg(const char *arg) {
  const char *comma = arg == NULL ? NULL : strchr(arg, ',');
  uint32_t tx = 0;
  uint32_t rx = 0;
  bool tx_ext = false;
  bool rx_ext = false;
  if (comma == NULL) {
    return false;
  }
  if (!parse_addr_token(arg, (size_t)(comma - arg), &tx, &tx_ext) ||
      !parse_addr_token(comma + 1, strlen(comma + 1), &rx, &rx_ext)) {
    return false;
  }
  return stn_state_add_fc_pair(tx, tx_ext, rx, rx_ext);
}

static void emit_result(void) {
  stn_state_t *state = stn_state();
  bool assembled = state->can_auto_format || state->seg_rx;
  int lines = 0;
  if (s_result.status == ISOTP_STOPPED) {
    finish("STOPPED");
    return;
  }
  if (s_result.status == ISOTP_BUS_ERROR) {
    status_led_set_link(LED_LINK_ERROR);
    finish("CAN ERROR");
    return;
  }
  if (s_result.status == ISOTP_BUS_BUSY) {
    finish("BUS BUSY");
    return;
  }
  if (s_result.status == ISOTP_DATA_ERROR) {
    finish("DATA ERROR");
    return;
  }
  if (s_result.status == ISOTP_UNABLE) {
    finish("UNABLE TO CONNECT");
    return;
  }
  if (state->headers && state->kind == STN_KIND_ISOTP &&
      state->can_auto_format && !state->seg_rx && s_result.raw_count > 0) {
    for (int i = 0; i < s_result.raw_count; i++) {
      const can_rx_frame_t *frame = &s_result.raws[i];
      if (!header_shows_wire(frame)) {
        continue;
      }
      emit_frame_line(frame->id, frame->ide != 0, frame->data, frame->len);
      lines++;
    }
  }
  if (lines == 0 && assembled && s_result.msg_count > 0) {
    for (int i = 0; i < s_result.msg_count; i++) {
      bool spaced = false;
      int pos = append_id(0, s_result.msgs[i].id, s_result.msgs[i].extended,
                          &spaced);
      for (uint16_t b = 0; b < s_result.msgs[i].len; b++) {
        pos = append_byte(pos, s_result.msgs[i].data[b], &spaced);
      }
      s_line[pos < STN_LINE_MAX ? pos : STN_LINE_MAX - 1] = '\0';
      transport_write_str(s_line);
      cr();
      lines++;
    }
  } else if (s_result.raw_count > 0 && !assembled) {
    for (int i = 0; i < s_result.raw_count; i++) {
      emit_frame_line(s_result.raws[i].id, s_result.raws[i].ide != 0,
                      s_result.raws[i].data, s_result.raws[i].len);
      lines++;
    }
  }
  if (lines == 0) {
    finish("NO DATA");
    return;
  }
  status_led_activity();
  note_link();
  prompt();
}

static void fill_opts(isotp_opts_t *opts, uint32_t timeout_ms, int responses) {
  stn_state_t *state = stn_state();
  memset(opts, 0, sizeof(*opts));
  opts->can_id = state->header_id;
  opts->extended = state->extended_id;
  opts->timeout_ms = timeout_ms == 0 ? state->timeout_ms : timeout_ms;
  if (opts->timeout_ms == 0) {
    opts->timeout_ms = 200;
  }
  if (responses == 0) {
    opts->no_wait = true;
    opts->max_responses = 0;
  } else if (responses > 0) {
    opts->no_wait = false;
    opts->max_responses = responses;
  } else {
    opts->no_wait = !state->responses_on;
    opts->max_responses = (int)state->expected_responses;
  }
  if (state->caf_format != 0 || state->has_ext_addr) {
    opts->has_ext_addr = true;
    opts->ext_addr = state->ext_addr;
  }
}

static void exchange(const uint8_t *payload, uint16_t len, isotp_opts_t opts) {
  isotp_exchange(payload, len, &opts, &s_result, host_interrupted);
  if (s_result.status != ISOTP_BUS_ERROR) {
    note_link();
  }
  if (opts.no_wait && s_result.status == ISOTP_OK) {
    status_led_activity();
    finish_ok();
    return;
  }
  emit_result();
}

static void search_exchange(const uint8_t *payload, uint16_t len,
                            int responses) {
  stn_state_t *state = stn_state();
  bool header_user = state->header_user;
  bool keep_auto = state->elm_auto;
  uint32_t saved_header = state->header_id;
  bool saved_ext = state->extended_id;
  transport_write_str("SEARCHING...");
  cr();
  for (size_t i = 0; i < sizeof(SEARCH_ORDER); i++) {
    isotp_opts_t opts;
    state->header_user = header_user;
    if (header_user) {
      state->header_id = saved_header;
      state->extended_id = saved_ext;
    }
    if (!stn_state_apply_st_protocol(SEARCH_ORDER[i])) {
      state->elm_auto = keep_auto;
      continue;
    }
    state->elm_auto = keep_auto;
    if (header_user) {
      state->header_user = true;
      state->header_id = saved_header;
      state->extended_id = saved_ext;
    }
    fill_opts(&opts, 0, responses);
    if (transport_session_changed()) return;
    isotp_exchange(payload, len, &opts, &s_result, host_interrupted);
    if (transport_session_changed()) return;
    if (s_result.status == ISOTP_STOPPED) {
      emit_result();
      return;
    }
    if (s_result.msg_count > 0 ||
        (s_result.raw_count > 0 && s_result.status == ISOTP_OK)) {
      note_link();
      emit_result();
      return;
    }
  }
  state->auto_protocol = true;
  state->elm_auto = keep_auto;
  state->st_protocol = 0;
  state->elm_protocol = 0;
  state->header_user = header_user;
  finish("UNABLE TO CONNECT");
}

static void handle_payload_resp(const uint8_t *payload, uint16_t len,
                                const isotp_opts_t *override_opts,
                                int responses) {
  stn_state_t *state = stn_state();
  isotp_opts_t opts;
  if (len > STN_MAX_PAYLOAD) {
    finish("OUT OF MEMORY");
    return;
  }
  if (override_opts != NULL) {
    opts = *override_opts;
  } else {
    fill_opts(&opts, 0, responses);
  }
  if (state->auto_protocol && override_opts == NULL) {
    search_exchange(payload, len, responses);
    return;
  }
  if (state->auto_fallback && override_opts == NULL) {
    if (state->kind != STN_KIND_LEGACY && state->bus != STN_BUS_NONE) {
      if (transport_session_changed()) return;
      isotp_exchange(payload, len, &opts, &s_result, host_interrupted);
      if (transport_session_changed()) return;
      if (s_result.status == ISOTP_STOPPED) {
        emit_result();
        return;
      }
      if (opts.no_wait && s_result.status == ISOTP_OK) {
        state->auto_fallback = false;
        note_link();
        status_led_activity();
        finish_ok();
        return;
      }
      if (s_result.msg_count > 0 ||
          (s_result.raw_count > 0 && s_result.status == ISOTP_OK)) {
        state->auto_fallback = false;
        note_link();
        emit_result();
        return;
      }
    }
    state->auto_fallback = false;
    search_exchange(payload, len, responses);
    return;
  }
  if (state->kind == STN_KIND_LEGACY || state->bus == STN_BUS_NONE) {
    finish("UNABLE TO CONNECT");
    return;
  }
  exchange(payload, len, opts);
}

static void handle_payload(const uint8_t *payload, uint16_t len,
                           const isotp_opts_t *override_opts) {
  handle_payload_resp(payload, len, override_opts, -1);
}

static int parse_decimal(const char *text, int *out) {
  char *end = NULL;
  long value;
  if (text == NULL || text[0] == '\0') {
    return 0;
  }
  value = strtol(text, &end, 10);
  if (end == text) {
    return 0;
  }
  *out = (int)value;
  return (int)(end - text);
}

static void start_data_mode(uint16_t need, isotp_opts_t opts) {
  if (need > STN_MAX_PAYLOAD) {
    finish("OUT OF MEMORY");
    return;
  }
  s_data_mode = true;
  s_data_need = need;
  s_data_got = 0;
  s_data_nibble = -1;
  s_data_opts = opts;
  transport_write_str("DATA>");
}

static void complete_data_mode(void) {
  s_data_mode = false;
  s_swallow_cr = true;
  handle_payload(s_data, s_data_got, &s_data_opts);
}

static void feed_data(uint8_t ch) {
  int nibble = stn_hex_nibble((char)ch);
  if (nibble >= 0) {
    if (s_data_nibble < 0) {
      s_data_nibble = nibble;
    } else {
      if (s_data_got < STN_MAX_PAYLOAD) {
        s_data[s_data_got++] =
            (uint8_t)((s_data_nibble << 4) | nibble);
      }
      s_data_nibble = -1;
    }
  } else if (ch != ' ' && ch != '\r' && ch != '\n' && ch != '\t') {
    s_data_mode = false;
    finish_q();
    return;
  }
  if (s_data_got >= s_data_need && s_data_nibble < 0) {
    complete_data_mode();
  }
}

static bool handle_stpx(const char *arg) {
  isotp_opts_t opts;
  bool saw_d = false;
  bool saw_l = false;
  int length = 0;
  static uint8_t payload[STN_MAX_PAYLOAD];
  uint16_t payload_len = 0;
  const char *cursor = arg;
  fill_opts(&opts, 0, -1);
  if (arg == NULL || arg[0] == '\0') {
    return false;
  }
  while (*cursor != '\0') {
    char key = *cursor++;
    const char *start;
    char token[64];
    size_t token_len;
    if (*cursor != ':') {
      return false;
    }
    cursor++;
    start = cursor;
    while (*cursor != '\0' && *cursor != ',') {
      cursor++;
    }
    token_len = (size_t)(cursor - start);
    if (*cursor == ',') {
      cursor++;
    }
    if (!token_len) return false;
    if (key == 'D') {
      if (saw_d || token_len % 2 || token_len / 2 > sizeof(payload)) return false;
      payload_len = (uint16_t)(token_len / 2);
      for (size_t i = 0; i < payload_len; ++i) {
        int hi = stn_hex_nibble(start[2 * i]);
        int lo = stn_hex_nibble(start[2 * i + 1]);
        if (hi < 0 || lo < 0) return false;
        payload[i] = (uint8_t)((hi << 4) | lo);
      }
      saw_d = true;
    } else if (key == 'L') {
      if (saw_l || parse_decimal(start, &length) != (int)token_len ||
          length <= 0 || length > STN_MAX_PAYLOAD) {
        return false;
      }
      saw_l = true;
    } else if (key == 'H') {
      uint32_t id = 0;
      bool extended = false;
      if (token_len >= sizeof(token)) {
        return false;
      }
      memcpy(token, start, token_len);
      token[token_len] = '\0';
      if (!parse_header(token, &id, &extended)) {
        return false;
      }
      opts.can_id = id;
      opts.extended = extended;
    } else if (key == 'T' || key == 'R') {
      int value = 0;
      if (parse_decimal(start, &value) != (int)token_len || value < 0) {
        return false;
      }
      if (key == 'T') {
        opts.timeout_ms = (uint32_t)value;
      } else {
        opts.max_responses = value;
      }
    } else if (key == 'X') {
      int value = 0;
      uint32_t hex = 0;
      if (parse_decimal(start, &value) == (int)token_len) {
        if (value < 0 || value > 255) {
          return false;
        }
      } else if (token_len > 2 ||
                 !stn_parse_hex_u32(start, (int)token_len, &hex)) {
        return false;
      } else {
        value = (int)hex;
      }
      opts.has_ext_addr = true;
      opts.ext_addr = (uint8_t)value;
    } else if (key == 'F') {
      continue;
    } else {
      return false;
    }
  }
  if (saw_d == saw_l) {
    return false;
  }
  if (saw_l) {
    start_data_mode((uint16_t)length, opts);
    return true;
  }
  handle_payload(payload, payload_len, &opts);
  return true;
}

static void print_pps(void) {
  stn_state_t *state = stn_state();
  for (int i = 0; i < STN_PP_COUNT; i++) {
    char piece[12];
    snprintf(piece, sizeof(piece), "%02X:%02X %c", i, state->pp[i],
             state->pp_on[i] ? 'N' : 'F');
    transport_write_str(piece);
    if ((i % 4) == 3 || i == STN_PP_COUNT - 1) {
      cr();
    } else {
      transport_write_str(" ");
    }
  }
  prompt();
}

// SAE J1979 mode 01 PID 42. Millivolts are the raw 16-bit value.
#define OBD_CM_VOLTAGE_PID 0x42

static bool obd_response_id(const can_rx_frame_t *frame, bool extended) {
  if (frame->rtr || (frame->ide != 0) != extended) {
    return false;
  }
  if (extended) {
    return (frame->id & 0x1FFFFF00UL) == 0x18DAF100UL;
  }
  return frame->id >= 0x7E8 && frame->id <= 0x7EF;
}

static bool cm_voltage_frame(const can_rx_frame_t *frame, bool extended,
                             int *mv) {
  uint8_t pci;
  uint8_t length;
  if (frame->len < 5 || !obd_response_id(frame, extended)) {
    return false;
  }
  pci = frame->data[0];
  if ((pci >> 4) != 0) {
    return false;
  }
  length = pci & 0x0F;
  if (length < 4 || frame->data[1] != 0x41 ||
      frame->data[2] != OBD_CM_VOLTAGE_PID) {
    return false;
  }
  *mv = ((int)frame->data[3] << 8) | frame->data[4];
  return true;
}

// 1: reading stored in *mv. 0: request was acknowledged, no PID 42 reply.
// -1: the host started another command. -2: the frame was not sent.
static int request_cm_voltage(bool extended, int *mv) {
  stn_state_t *state = stn_state();
  uint8_t req[8] = {0x02, 0x01, OBD_CM_VOLTAGE_PID, 0, 0, 0, 0, 0};
  uint32_t tx_id = extended ? 0x18DB33F1UL : 0x7DFUL;
  uint32_t tx_ms = state->tx_timeout_ms == 0 ? 100 : state->tx_timeout_ms;
  uint32_t wait_ms = state->timeout_ms == 0 ? 200 : state->timeout_ms;
  int64_t deadline;
  bool held = false;
  if (wait_ms > 400) {
    wait_ms = 400;
  }
  if (transport_rx_pending()) {
    return -1;
  }
  can_driver_flush(CAN_CH_HS);
  if (!can_driver_transmit(CAN_CH_HS, tx_id, extended, req, 8, tx_ms)) {
    return -2;
  }
  deadline = esp_timer_get_time() + (int64_t)wait_ms * 1000;
  while (esp_timer_get_time() < deadline) {
    can_rx_frame_t frame;
    int64_t left;
    uint32_t slice;
    if (transport_rx_pending()) {
      return -1;
    }
    left = deadline - esp_timer_get_time();
    if (left <= 0) {
      break;
    }
    slice = left >= 20000 ? 20 : (uint32_t)((left + 999) / 1000);
    if (slice == 0 || !can_driver_receive(CAN_CH_HS, &frame, slice)) {
      continue;
    }
    if (cm_voltage_frame(&frame, extended, mv)) {
      return 1;
    }
    if (!held && obd_response_id(&frame, extended) && frame.len >= 4 &&
        (frame.data[0] >> 4) == 0 && frame.data[1] == 0x7F &&
        frame.data[2] == 0x01 && frame.data[3] == 0x78) {
      held = true;
      deadline = esp_timer_get_time() + (int64_t)wait_ms * 1000;
    }
  }
  return 0;
}

#define OBD_VOLTAGE_TRIES 3

static bool s_voltage_from_bus;

// 1: a PID 42 reply updated the stored voltage. 0: all tries missed, stored
// as 0V. -1: the host sent another command, so the stored voltage is kept.
static int refresh_voltage(void) {
  stn_state_t *state = stn_state();
  uint32_t bitrate = BOARD_CAN0_BITRATE;
  bool extended = false;
  int mv = 0;
  if (state->bus == STN_BUS_HS && state->kind != STN_KIND_LEGACY &&
      state->bitrate >= 10000) {
    bitrate = state->bitrate;
    extended = state->extended_id;
  }
  // Pins 6 and 14 stay up beside MS-CAN. Do not reconfigure the other bus.
  if (!can_driver_open(CAN_CH_HS, bitrate)) {
    state->voltage_mv = 0;
    s_voltage_from_bus = false;
    return 0;
  }
  for (int attempt = 0; attempt < OBD_VOLTAGE_TRIES; attempt++) {
    int status;
    if (state->min_request_gap_ms > 0) {
      vTaskDelay(pdMS_TO_TICKS(state->min_request_gap_ms));
    }
    status = request_cm_voltage(extended, &mv);
    if (status == -1) {
      return -1;
    }
    if (status == 1 && mv >= 0 && mv <= 65535) {
      state->voltage_mv = (uint16_t)mv;
      s_voltage_from_bus = true;
      return 1;
    }
    // An acknowledged frame that is not PID 42 may be the other CAN ID format.
    if (status == 0) {
      extended = !extended;
    }
  }
  state->voltage_mv = 0;
  s_voltage_from_bus = false;
  return 0;
}

static void print_voltage(int decimals) {
  stn_state_t *state = stn_state();
  int mv = 0;
  int result;
  char text[16];
  result = refresh_voltage();
  if (result > 0 || (result < 0 && s_voltage_from_bus)) {
    mv = (int)state->voltage_mv + state->voltage_offset_mv;
    if (mv < 0) {
      mv = 0;
    }
  }
  if (decimals >= 2) {
    snprintf(text, sizeof(text), "%d.%02dV", mv / 1000, (mv % 1000) / 10);
  } else {
    snprintf(text, sizeof(text), "%d.%dV", mv / 1000, (mv % 1000) / 100);
  }
  finish(text);
}

static bool parse_volts(const char *text, int *mv) {
  int whole = 0;
  int frac = 0;
  int digits = 0;
  if (text == NULL || !isdigit((unsigned char)text[0])) {
    return false;
  }
  while (isdigit((unsigned char)*text)) {
    whole = whole * 10 + (*text - '0');
    text++;
  }
  if (*text == '.') {
    text++;
    while (isdigit((unsigned char)*text) && digits < 3) {
      frac = frac * 10 + (*text - '0');
      digits++;
      text++;
    }
  }
  while (digits < 3) {
    frac *= 10;
    digits++;
  }
  *mv = whole * 1000 + frac;
  return true;
}

static void print_dix(void) {
  stn_state_t *state = stn_state();
  int64_t seconds = (esp_timer_get_time() - state->boot_us) / 1000000;
  int hours = (int)((seconds / 3600) % 24);
  int mins = (int)((seconds / 60) % 60);
  char text[96];
  snprintf(text, sizeof(text), "Device: %s", STN_HW);
  transport_write_str(text);
  cr();
  snprintf(text, sizeof(text), "Firmware: %s", STN_FW_DATE);
  transport_write_str(text);
  cr();
  snprintf(text, sizeof(text), "Mfr: %s", STN_MFR);
  transport_write_str(text);
  cr();
  snprintf(text, sizeof(text), "Serial #: %s", state->serial);
  transport_write_str(text);
  cr();
  transport_write_str("BL Ver: 4.0");
  cr();
  transport_write_str("IC ID/Rev: 0x0210, 0x1BC8, 0x4003");
  cr();
  transport_write_str("Init Date: 2022.10.27");
  cr();
  snprintf(text, sizeof(text), "POR Count: %lu", (unsigned long)state->por_count);
  transport_write_str(text);
  cr();
  snprintf(text, sizeof(text), "POR Time: 0 days %02d:%02d:00", hours, mins);
  transport_write_str(text);
  cr();
  transport_write_str("Tot Run Time: 0 days 00:00");
  cr();
  transport_write_str("Eng Cranks: 0");
  cr();
  transport_write_str("Eng Starts: 0");
  cr();
  prompt();
}

static void baud_switch(bool st_style, bool prompt_only) {
  stn_state_t *state = stn_state();
  int64_t deadline;
  transport_write_str("OK");
  cr();
  deadline = esp_timer_get_time() + (int64_t)state->baud_timeout_ms * 1000;
  while (esp_timer_get_time() < deadline) {
    if (transport_session_changed()) return;
    vTaskDelay(1);
  }
  if (!prompt_only) {
    transport_write_str(st_style ? STN_FW : ELM_ID);
    cr();
  } else {
    prompt();
  }
  deadline = esp_timer_get_time() + (int64_t)state->baud_timeout_ms * 1000;
  while (esp_timer_get_time() < deadline && !transport_session_changed()) {
    uint8_t ch = 0;
    if (transport_read(&ch, 1, 10) == 1 && (ch == '\r' || ch == '\n')) {
      finish_ok();
      return;
    }
  }
  if (!transport_session_changed()) {
    finish_q();
  }
}

static int monitor_limit(const char *arg) {
  int limit = 0;
  if (arg != NULL && arg[0] != '\0') {
    if (parse_decimal(arg, &limit) <= 0 || limit < 0) {
      return -1;
    }
  }
  return limit;
}

static void run_monitor(bool use_filters, int limit, bool has_mr, uint8_t mr,
                        bool has_mt, uint32_t mt) {
  stn_state_t *state = stn_state();
  can_channel_t channel;
  int seen = 0;
  if (state->auto_protocol || state->st_protocol == 0) {
    if (state->kind == STN_KIND_LEGACY) {
      finish("UNABLE TO CONNECT");
      return;
    }
    if (!stn_state_apply_st_protocol(state->bus == STN_BUS_MS ? 53 : 33)) {
      finish_q();
      return;
    }
  }
  channel = active_channel();
  if (!can_driver_configure(channel, state->bitrate, state->monitor_mode == 0)) {
    finish("CAN ERROR");
    return;
  }
  state->protocol_open = true;
  state->monitoring = true;
  note_link();
  while (limit == 0 || seen < limit) {
    can_rx_frame_t frame;
    bool spaced = false;
    int pos = 0;
    if (host_interrupted()) {
      break;
    }
    if (!can_driver_receive(channel, &frame, 40)) {
      continue;
    }
    if (use_filters &&
        !stn_filter_allows(frame.id, frame.ide != 0, frame.data, frame.len)) {
      continue;
    }
    if (has_mr && (frame.len == 0 || frame.data[0] != mr)) {
      continue;
    }
    if (has_mt && frame.id != mt) {
      continue;
    }
    pos = append_id(0, frame.id, frame.ide != 0, &spaced);
    if (!state->headers) {
      spaced = false;
      pos = append_byte(pos, frame.len, &spaced);
    }
    for (uint8_t i = 0; i < frame.len; i++) {
      pos = append_byte(pos, frame.data[i], &spaced);
    }
    s_line[pos < STN_LINE_MAX ? pos : STN_LINE_MAX - 1] = '\0';
    transport_write_str(s_line);
    cr();
    seen++;
    status_led_activity();
  }
  if (host_interrupted()) {
    uint8_t discard = 0;
    transport_read(&discard, 1, 0);
  }
  state->monitoring = false;
  state->protocol_open = false;
  finish("STOPPED");
}

static bool handle_pp(const char *arg) {
  uint32_t index = 0;
  stn_state_t *state = stn_state();
  if (!stn_parse_hex_u32(arg, 2, &index) || index >= STN_PP_COUNT) {
    return false;
  }
  if (strncmp(arg + 2, "ON", 2) == 0 && arg[4] == '\0') {
    state->pp_on[index] = true;
    return true;
  }
  if (strncmp(arg + 2, "OFF", 3) == 0 && arg[5] == '\0') {
    state->pp_on[index] = false;
    return true;
  }
  if (strncmp(arg + 2, "SV", 2) == 0) {
    uint32_t value = 0;
    if (!stn_parse_hex_u32(arg + 4, 2, &value) || arg[6] != '\0') {
      return false;
    }
    state->pp[index] = (uint8_t)value;
    return true;
  }
  return false;
}

static bool all_hex(const char *text) {
  int digits = 0;
  if (text[0] == '\0') {
    return false;
  }
  for (const char *cursor = text; *cursor != '\0'; cursor++) {
    if (stn_hex_nibble(*cursor) < 0) {
      return false;
    }
    digits++;
  }
  return digits > 0;
}

static bool elm_protocol_char(char ch, uint8_t *protocol) {
  int nibble = stn_hex_nibble(ch);
  if (nibble < 0 || nibble > 12) {
    return false;
  }
  *protocol = (uint8_t)nibble;
  return true;
}

static void reset_session_state(void) {
  can_driver_stop();
  stn_filter_reset();
  stn_state_reset_runtime();
  status_led_set_link(LED_LINK_IDLE);
  s_last[0] = '\0';
  s_data_mode = false;
  s_swallow_cr = false;
  s_data_got = s_data_need = 0;
  s_data_nibble = -1;
}

static void reset_adapter(void) {
  reset_session_state();
  transport_write_str(ELM_ID);
  cr();
  prompt();
}

static void dispatch(const char *raw) {
  stn_state_t *state = stn_state();
  static char cmd[CMD_MAX];
  stn_compact(raw, cmd, sizeof(cmd));
  if (cmd[0] == '\0') {
    prompt();
    return;
  }
  if (strcmp(cmd, "ATZ") == 0 || strcmp(cmd, "ATWS") == 0) {
    reset_adapter();
    return;
  }
  if (strcmp(cmd, "ATD") == 0) {
    stn_state_reset_runtime();
    finish_ok();
    return;
  }
  if (strcmp(cmd, "ATI") == 0 || strcmp(cmd, "AT@1") == 0) {
    finish(strcmp(cmd, "ATI") == 0 ? ELM_ID : STN_HW);
    return;
  }
  if (strcmp(cmd, "AT@2") == 0) {
    finish(state->serial);
    return;
  }
  if (strcmp(cmd, "ATRV") == 0) {
    print_voltage(1);
    return;
  }
  if (strcmp(cmd, "ATDP") == 0) {
    const char *name = stn_state_protocol_name();
    char text[80];
    if (state->elm_auto && state->st_protocol != 0) {
      snprintf(text, sizeof(text), "AUTO, %s", name);
      finish(text);
    } else {
      finish(name);
    }
    return;
  }
  if (strcmp(cmd, "ATDPN") == 0) {
    char digit = state->elm_protocol < 10
                     ? (char)('0' + state->elm_protocol)
                     : (char)('A' + state->elm_protocol - 10);
    char text[3] = {digit, '\0', '\0'};
    if (state->elm_auto && state->elm_protocol != 0) {
      text[0] = 'A';
      text[1] = digit;
    }
    finish(text);
    return;
  }
  if (strcmp(cmd, "ATBD") == 0) {
    finish("00 00 00 00 00 00 00 00 00 00 00 00");
    return;
  }
  if (strcmp(cmd, "ATCS") == 0) {
    finish(can_driver_bus_off(active_channel()) ? "80" : "00");
    return;
  }
  if (strcmp(cmd, "ATPPS") == 0) {
    print_pps();
    return;
  }
  if ((strcmp(cmd, "ATE0") == 0 || strcmp(cmd, "ATE1") == 0) ||
      (strcmp(cmd, "ATL0") == 0 || strcmp(cmd, "ATL1") == 0) ||
      (strcmp(cmd, "ATS0") == 0 || strcmp(cmd, "ATS1") == 0) ||
      (strcmp(cmd, "ATH0") == 0 || strcmp(cmd, "ATH1") == 0) ||
      (strcmp(cmd, "ATD0") == 0 || strcmp(cmd, "ATD1") == 0) ||
      (strcmp(cmd, "ATCAF0") == 0 || strcmp(cmd, "ATCAF1") == 0) ||
      (strcmp(cmd, "ATCFC0") == 0 || strcmp(cmd, "ATCFC1") == 0) ||
      (strcmp(cmd, "ATV0") == 0 || strcmp(cmd, "ATV1") == 0)) {
    bool on = cmd[strlen(cmd) - 1] == '1';
    if (strncmp(cmd, "ATE", 3) == 0) {
      state->echo = on;
    } else if (strncmp(cmd, "ATL", 3) == 0) {
      state->linefeed = on;
    } else if (strncmp(cmd, "ATS", 3) == 0) {
      state->spaces = on;
    } else if (strncmp(cmd, "ATH", 3) == 0) {
      state->headers = on;
    } else if (strncmp(cmd, "ATD", 3) == 0) {
      state->can_display_dlc = on;
    } else if (strncmp(cmd, "ATCAF", 5) == 0) {
      state->can_auto_format = on;
    } else if (strncmp(cmd, "ATCFC", 5) == 0) {
      state->can_flow_control = on;
    } else {
      state->can_variable_dlc = on;
    }
    finish_ok();
    return;
  }
  if (strncmp(cmd, "ATAT", 4) == 0 && cmd[4] >= '0' && cmd[4] <= '2' &&
      cmd[5] == '\0') {
    state->adaptive_mode = (uint8_t)(cmd[4] - '0');
    finish_ok();
    return;
  }
  if (strcmp(cmd, "ATM0") == 0 || strcmp(cmd, "ATM1") == 0) {
    finish_ok();
    return;
  }
  if (strcmp(cmd, "ATR0") == 0 || strcmp(cmd, "ATR1") == 0) {
    state->responses_on = cmd[3] == '1';
    finish_ok();
    return;
  }
  if (strcmp(cmd, "ATR") == 0) {
    state->responses_on = true;
    state->expected_responses = 0;
    finish_ok();
    return;
  }
  if (strncmp(cmd, "ATST", 4) == 0) {
    uint32_t ticks = 0;
    if (!stn_parse_hex_u32(cmd + 4, (int)strlen(cmd + 4), &ticks) ||
        strlen(cmd + 4) == 0 || strlen(cmd + 4) > 2) {
      finish_q();
      return;
    }
    state->timeout_ms = ticks == 0 ? 200U : ticks * 4U;
    finish_ok();
    return;
  }
  if (strncmp(cmd, "ATSH", 4) == 0) {
    uint32_t id = 0;
    bool extended = false;
    if (!parse_header(cmd + 4, &id, &extended)) {
      finish_q();
      return;
    }
    state->header_id = id;
    state->extended_id = extended;
    state->header_user = true;
    finish_ok();
    return;
  }
  if (strncmp(cmd, "ATSP", 4) == 0 || strncmp(cmd, "ATTP", 4) == 0) {
    const char *arg = cmd + 4;
    bool with_auto = false;
    uint8_t protocol = 0;
    if (strcmp(arg, "00") == 0) {
      arg = "0";
    } else if (arg[0] == 'A' && arg[1] != '\0' && arg[2] == '\0') {
      with_auto = true;
      arg++;
    }
    if (strlen(arg) != 1 || !elm_protocol_char(arg[0], &protocol) ||
        !stn_state_apply_elm_protocol(protocol)) {
      finish_q();
      return;
    }
    if (with_auto && protocol != 0) {
      state->elm_auto = true;
      state->auto_fallback = true;
    }
    finish_ok();
    return;
  }
  if (strncmp(cmd, "ATBRD", 5) == 0) {
    uint32_t divisor = 0;
    if (strlen(cmd) != 7 || !stn_parse_hex_u32(cmd + 5, 2, &divisor)) {
      finish_q();
      return;
    }
    baud_switch(false, false);
    return;
  }
  if (strncmp(cmd, "ATBRT", 5) == 0) {
    int ms = 0;
    if (parse_decimal(cmd + 5, &ms) <= 0 || ms < 0 || ms > 65535) {
      finish_q();
      return;
    }
    state->baud_timeout_ms = (uint32_t)ms;
    finish_ok();
    return;
  }
  if (strncmp(cmd, "ATTA", 4) == 0) {
    uint32_t addr = 0;
    if (!stn_parse_hex_u32(cmd + 4, (int)strlen(cmd + 4), &addr) ||
        strlen(cmd + 4) == 0 || strlen(cmd + 4) > 2) {
      finish_q();
      return;
    }
    state->tester_address = (uint8_t)addr;
    finish_ok();
    return;
  }
  if (strcmp(cmd, "ATAL") == 0) {
    state->long_messages = true;
    finish_ok();
    return;
  }
  if (strcmp(cmd, "ATPC") == 0) {
    state->protocol_open = false;
    can_driver_stop();
    finish_ok();
    return;
  }
  if (strncmp(cmd, "ATCP", 4) == 0) {
    uint32_t value = 0;
    size_t n = strlen(cmd + 4);
    if (n == 0 || n > 2 || !stn_parse_hex_u32(cmd + 4, (int)n, &value)) {
      finish_q();
      return;
    }
    state->can_priority = (uint8_t)(value & 0x1F);
    finish_ok();
    return;
  }
  if (strncmp(cmd, "ATFCSH", 6) == 0) {
    uint32_t id = 0;
    bool extended = false;
    if (!parse_header(cmd + 6, &id, &extended)) {
      finish_q();
      return;
    }
    state->fc_header_id = id;
    state->fc_header_ext = extended;
    state->fc_header_set = true;
    finish_ok();
    return;
  }
  if (strncmp(cmd, "ATFCSD", 6) == 0) {
    size_t n = strlen(cmd + 6);
    if (n < 2 || n > 10 || (n % 2) != 0 || !all_hex(cmd + 6)) {
      finish_q();
      return;
    }
    int parsed = stn_parse_hex_payload(cmd + 6, state->fc_data,
                                       (int)sizeof(state->fc_data));
    if (parsed <= 0) {
      finish_q();
      return;
    }
    state->fc_data_len = (uint8_t)parsed;
    finish_ok();
    return;
  }
  if (strncmp(cmd, "ATFCSM", 6) == 0 && cmd[6] >= '0' && cmd[6] <= '2' &&
      cmd[7] == '\0') {
    uint8_t mode = (uint8_t)(cmd[6] - '0');
    if ((mode == 1 && (!state->fc_header_set || state->fc_data_len == 0)) ||
        (mode == 2 && state->fc_data_len == 0)) {
      finish_q();
      return;
    }
    state->fc_mode = mode;
    finish_ok();
    return;
  }
  if (strcmp(cmd, "ATAR") == 0) {
    state->auto_filter = true;
    finish_ok();
    return;
  }
  if (strcmp(cmd, "ATCRA") == 0) {
    state->cra_set = false;
    finish_ok();
    return;
  }
  if (strncmp(cmd, "ATCRA", 5) == 0) {
    uint32_t id = 0;
    bool extended = false;
    if (!parse_header(cmd + 5, &id, &extended)) {
      finish_q();
      return;
    }
    state->cra_set = true;
    state->cra_id = id;
    finish_ok();
    return;
  }
  if (strncmp(cmd, "ATCF", 4) == 0 && strncmp(cmd, "ATCFC", 5) != 0) {
    uint32_t id = 0;
    bool extended = false;
    if (!parse_header(cmd + 4, &id, &extended)) {
      finish_q();
      return;
    }
    state->cf_set = true;
    state->cf_id = id;
    finish_ok();
    return;
  }
  if (strncmp(cmd, "ATCM", 4) == 0) {
    uint32_t mask = 0;
    bool extended = false;
    if (!parse_header(cmd + 4, &mask, &extended)) {
      finish_q();
      return;
    }
    state->cm_set = true;
    state->cm_mask = mask;
    finish_ok();
    return;
  }
  if (strncmp(cmd, "ATPP", 4) == 0) {
    if (!handle_pp(cmd + 4)) {
      finish_q();
      return;
    }
    finish_ok();
    return;
  }
  if (strcmp(cmd, "ATMA") == 0) {
    run_monitor(false, 0, false, 0, false, 0);
    return;
  }
  if (strncmp(cmd, "ATMR", 4) == 0) {
    uint32_t value = 0;
    if (!stn_parse_hex_u32(cmd + 4, 2, &value)) {
      finish_q();
      return;
    }
    run_monitor(false, 0, true, (uint8_t)value, false, 0);
    return;
  }
  if (strncmp(cmd, "ATMT", 4) == 0) {
    uint32_t id = 0;
    bool extended = false;
    if (!parse_header(cmd + 4, &id, &extended)) {
      finish_q();
      return;
    }
    run_monitor(false, 0, false, 0, true, id);
    return;
  }
  if (strncmp(cmd, "ATCEA", 5) == 0) {
    if (cmd[5] == '\0') {
      state->caf_format = 0;
      state->has_ext_addr = false;
    } else {
      uint32_t value = 0;
      if (!stn_parse_hex_u32(cmd + 5, 2, &value)) {
        finish_q();
        return;
      }
      state->caf_format = 1;
      state->has_ext_addr = true;
      state->ext_addr = (uint8_t)value;
    }
    finish_ok();
    return;
  }
  if (strcmp(cmd, "ATBI") == 0 || strcmp(cmd, "ATFE") == 0 ||
      strcmp(cmd, "ATFI") == 0 || strcmp(cmd, "ATSI") == 0 ||
      strcmp(cmd, "ATIGN") == 0 || strncmp(cmd, "ATIB", 4) == 0 ||
      strncmp(cmd, "ATIIA", 5) == 0 || strncmp(cmd, "ATKW", 4) == 0 ||
      strncmp(cmd, "ATSW", 4) == 0 || strncmp(cmd, "ATWM", 4) == 0 ||
      strncmp(cmd, "ATJE", 4) == 0 || strncmp(cmd, "ATJS", 4) == 0 ||
      strncmp(cmd, "ATJTM", 5) == 0 || strcmp(cmd, "ATNL") == 0 ||
      strcmp(cmd, "ATSS") == 0 || strcmp(cmd, "ATLP") == 0) {
    finish_ok();
    return;
  }

  if (strcmp(cmd, "STI") == 0) {
    finish(STN_FW);
    return;
  }
  if (strcmp(cmd, "STIX") == 0) {
    finish(STN_FW_DATE);
    return;
  }
  if (strcmp(cmd, "STDI") == 0) {
    finish(STN_HW);
    return;
  }
  if (strcmp(cmd, "STDIX") == 0) {
    print_dix();
    return;
  }
  if (strcmp(cmd, "STMFR") == 0) {
    finish(STN_MFR);
    return;
  }
  if (strcmp(cmd, "STSN") == 0) {
    finish(state->serial);
    return;
  }
  if (strcmp(cmd, "STDICES") == 0 || strcmp(cmd, "STDICPO") == 0) {
    char text[16];
    snprintf(text, sizeof(text), "%lu",
             (unsigned long)(strcmp(cmd, "STDICES") == 0 ? 0 : state->por_count));
    finish(text);
    return;
  }
  if (strcmp(cmd, "STDITPO") == 0) {
    char text[16];
    snprintf(text, sizeof(text), "%lld",
             (long long)((esp_timer_get_time() - state->boot_us) / 1000000));
    finish(text);
    return;
  }
  if (strcmp(cmd, "VTI") == 0) {
    finish_q();
    return;
  }
  if (strncmp(cmd, "STPBRR", 6) == 0 || strcmp(cmd, "STPRBR") == 0) {
    char text[16];
    if (state->auto_protocol) {
      finish_q();
      return;
    }
    snprintf(text, sizeof(text), "%lu", (unsigned long)state->bitrate);
    finish(text);
    return;
  }
  if (strncmp(cmd, "STPBR", 5) == 0) {
    int baud = 0;
    if (parse_decimal(cmd + 5, &baud) <= 0 || baud <= 0 ||
        !stn_state_set_bitrate((uint32_t)baud)) {
      finish_q();
      return;
    }
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STPTOT", 6) == 0 || strncmp(cmd, "STPTO", 5) == 0 ||
      strncmp(cmd, "STPTRQ", 6) == 0) {
    int ms = 0;
    const char *num = strncmp(cmd, "STPTOT", 6) == 0
                          ? cmd + 6
                          : (strncmp(cmd, "STPTRQ", 6) == 0 ? cmd + 6 : cmd + 5);
    if (parse_decimal(num, &ms) <= 0 || ms < 0 || ms > 65535) {
      finish_q();
      return;
    }
    if (strncmp(cmd, "STPTOT", 6) == 0) {
      state->tx_timeout_ms = (uint32_t)ms;
    } else if (strncmp(cmd, "STPTRQ", 6) == 0) {
      state->min_request_gap_ms = (uint32_t)ms;
    } else {
      state->timeout_ms = (uint32_t)(ms == 0 ? 60000 : ms);
    }
    finish_ok();
    return;
  }
  if (strcmp(cmd, "STPRS") == 0) {
    finish(stn_state_protocol_name());
    return;
  }
  if (strcmp(cmd, "STPR") == 0) {
    char text[16];
    snprintf(text, sizeof(text), "%u", stn_state_protocol_number());
    finish(text);
    return;
  }
  if (strcmp(cmd, "STPO") == 0) {
    if (state->kind == STN_KIND_LEGACY ||
        !can_driver_configure(active_channel(), state->bitrate, false)) {
      finish("UNABLE TO CONNECT");
      return;
    }
    state->protocol_open = true;
    note_link();
    finish_ok();
    return;
  }
  if (strcmp(cmd, "STPC") == 0) {
    state->protocol_open = false;
    can_driver_stop();
    status_led_set_link(LED_LINK_IDLE);
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STPCB", 5) == 0 && (cmd[5] == '0' || cmd[5] == '1') &&
      cmd[6] == '\0') {
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STP", 3) == 0 && isdigit((unsigned char)cmd[3])) {
    int protocol = 0;
    if (parse_decimal(cmd + 3, &protocol) <= 0 ||
        !stn_state_apply_st_protocol((uint8_t)protocol)) {
      finish_q();
      return;
    }
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STPX", 4) == 0) {
    if (!handle_stpx(cmd + 4)) {
      finish_q();
    }
    return;
  }
  if (strncmp(cmd, "STCAFCP", 7) == 0 || strncmp(cmd, "STCFCPA", 7) == 0) {
    if (!add_pair_arg(cmd + 7)) {
      finish_q();
      return;
    }
    finish_ok();
    return;
  }
  if (strcmp(cmd, "STCCFCP") == 0 || strcmp(cmd, "STCFCPC") == 0) {
    stn_state_clear_fc_pairs();
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STCSEGR", 7) == 0 && (cmd[7] == '0' || cmd[7] == '1') &&
      cmd[8] == '\0') {
    state->seg_rx = cmd[7] == '1';
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STCSEGT", 7) == 0 && (cmd[7] == '0' || cmd[7] == '1') &&
      cmd[8] == '\0') {
    state->seg_tx = cmd[7] == '1';
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STCMM", 5) == 0) {
    int mode = 0;
    if (parse_decimal(cmd + 5, &mode) <= 0 || mode < 0 || mode > 7) {
      finish_q();
      return;
    }
    state->monitor_mode = (uint8_t)mode;
    state->protocol_open = false;
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STCSTM", 6) == 0) {
    double ms = strtod(cmd + 6, NULL);
    if (ms < 0 || ms > 127) {
      finish_q();
      return;
    }
    state->stmin_adjust_us = (uint32_t)(ms * 1000.0);
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STCTOR", 6) == 0) {
    int fc = 0;
    int cf = 0;
    const char *comma = strchr(cmd + 6, ',');
    if (comma == NULL || parse_decimal(cmd + 6, &fc) <= 0 ||
        parse_decimal(comma + 1, &cf) <= 0) {
      finish_q();
      return;
    }
    state->fc_timeout_ms = (uint32_t)fc;
    state->cf_timeout_ms = (uint32_t)cf;
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STCAF", 5) == 0) {
    int format = 0;
    const char *comma = strchr(cmd + 5, ',');
    if (cmd[5] < '0' || cmd[5] > '2') {
      finish_q();
      return;
    }
    format = cmd[5] - '0';
    state->caf_format = (uint8_t)format;
    state->has_ext_addr = false;
    if (comma != NULL) {
      uint32_t value = 0;
      if (!stn_parse_hex_u32(comma + 1, 2, &value)) {
        finish_q();
        return;
      }
      state->has_ext_addr = format != 0;
      state->ext_addr = (uint8_t)value;
    }
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STMA", 4) == 0) {
    int limit = monitor_limit(cmd + 4);
    if (limit < 0) {
      finish_q();
      return;
    }
    run_monitor(false, limit, false, 0, false, 0);
    return;
  }
  if (strncmp(cmd, "STM", 3) == 0 && strncmp(cmd, "STMFR", 5) != 0) {
    int limit = monitor_limit(cmd + 3);
    if (limit < 0) {
      finish_q();
      return;
    }
    run_monitor(true, limit, false, 0, false, 0);
    return;
  }
  if (strcmp(cmd, "STFA") == 0) {
    state->auto_filter = true;
    finish_ok();
    return;
  }
  if (strcmp(cmd, "STFAC") == 0) {
    stn_filter_clear_all();
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STFPA", 5) == 0 || strncmp(cmd, "STFAP", 5) == 0) {
    if (!stn_filter_parse_add(STN_FILTER_PASS, cmd + 5)) {
      finish(strchr(cmd + 5, ',') == NULL ? "?" : "OUT OF MEMORY");
      return;
    }
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STFBA", 5) == 0) {
    if (!stn_filter_parse_add(STN_FILTER_BLOCK, cmd + 5)) {
      finish_q();
      return;
    }
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STFFCA", 6) == 0) {
    if (!stn_filter_parse_add(STN_FILTER_FC, cmd + 6)) {
      finish_q();
      return;
    }
    finish_ok();
    return;
  }
  if (strcmp(cmd, "STFPC") == 0 || strcmp(cmd, "STFCP") == 0) {
    stn_filter_clear(STN_FILTER_PASS);
    finish_ok();
    return;
  }
  if (strcmp(cmd, "STFBC") == 0) {
    stn_filter_clear(STN_FILTER_BLOCK);
    finish_ok();
    return;
  }
  if (strcmp(cmd, "STFFCC") == 0) {
    stn_filter_clear(STN_FILTER_FC);
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STSBR", 5) == 0) {
    int baud = 0;
    if (parse_decimal(cmd + 5, &baud) <= 0 || baud < 38) {
      finish_q();
      return;
    }
    baud_switch(true, true);
    return;
  }
  if (strncmp(cmd, "STBRT", 5) == 0) {
    int ms = 0;
    if (parse_decimal(cmd + 5, &ms) <= 0 || ms < 0 || ms > 65535) {
      finish_q();
      return;
    }
    state->baud_timeout_ms = (uint32_t)ms;
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STBR", 4) == 0) {
    int baud = 0;
    if (parse_decimal(cmd + 4, &baud) <= 0 || baud < 38) {
      finish_q();
      return;
    }
    baud_switch(true, false);
    return;
  }
  if (strcmp(cmd, "STWBR") == 0 || strcmp(cmd, "STRSTNVM") == 0 ||
      strncmp(cmd, "STUIL", 5) == 0 || strncmp(cmd, "STUFC", 5) == 0) {
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STVR", 4) == 0 && strncmp(cmd, "STVRX", 5) != 0) {
    int decimals = 1;
    if (cmd[4] != '\0' &&
        (parse_decimal(cmd + 4, &decimals) <= 0 || decimals < 0 ||
         decimals > 3)) {
      finish_q();
      return;
    }
    print_voltage(decimals);
    return;
  }
  if (strcmp(cmd, "STVRX") == 0) {
    print_voltage(2);
    return;
  }
  if (strncmp(cmd, "STVCAL", 6) == 0) {
    int mv = 0;
    int offset = 0;
    const char *comma;
    if (cmd[6] == '\0') {
      state->voltage_mv = CONFIG_FORSCAN_VOLTAGE_MV;
      state->voltage_offset_mv = 0;
      finish_ok();
      return;
    }
    comma = strchr(cmd + 6, ',');
    if (!parse_volts(cmd + 6, &mv)) {
      finish_q();
      return;
    }
    if (comma != NULL && !parse_volts(comma + 1, &offset)) {
      finish_q();
      return;
    }
    state->voltage_mv = (uint16_t)mv;
    state->voltage_offset_mv = (int16_t)offset;
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STCTR", 5) == 0 || strcmp(cmd, "STCTRR") == 0 ||
      strncmp(cmd, "STCSWM", 6) == 0 || strcmp(cmd, "STCALSTAT") == 0) {
    if (strcmp(cmd, "STCTRR") == 0) {
      finish("000000");
      return;
    }
    if (strcmp(cmd, "STCALSTAT") == 0) {
      finish("1");
      return;
    }
    finish_ok();
    return;
  }
  if (strncmp(cmd, "STSL", 4) == 0) {
    finish_ok();
    return;
  }

  if (all_hex(cmd)) {
    uint8_t payload[STN_MAX_PAYLOAD];
    size_t hex_len = strlen(cmd);
    int responses = -1;
    if (hex_len >= 3 && (hex_len % 2) == 1) {
      responses = stn_hex_nibble(cmd[hex_len - 1]);
      cmd[hex_len - 1] = '\0';
    }
    int n = stn_parse_hex_payload(cmd, payload, STN_MAX_PAYLOAD);
    if (n < 0) {
      finish("OUT OF MEMORY");
      return;
    }
    handle_payload_resp(payload, (uint16_t)n, NULL, responses);
    return;
  }
  finish_q();
}

static void engine_task(void *arg) {
  static char cmd[CMD_MAX];
  int len = 0;
  bool overflow = false;
  (void)arg;
  vTaskDelay(pdMS_TO_TICKS(200));
  while (1) {
    bool lost_input = false;
    if (transport_bind_session(&lost_input)) {
      len = 0;
      overflow = false;
      if (lost_input) {
        reset_session_state();
        finish_q();
      } else {
        reset_adapter();
      }
    }
    uint8_t ch = 0;
    if (transport_read(&ch, 1, 200) != 1 || transport_session_changed()) {
      continue;
    }
    if (s_data_mode) {
      feed_data(ch);
      continue;
    }
    if (s_swallow_cr && (ch == '\r' || ch == '\n')) {
      s_swallow_cr = false;
      continue;
    }
    s_swallow_cr = false;
    if (ch == 0x08 || ch == 0x7F) {
      if (len > 0) {
        len--;
      }
      continue;
    }
    if (stn_state()->echo && ch != '\n') {
      if (ch == '\r') {
        cr();
      } else {
        transport_write(&ch, 1);
      }
    }
    if (ch == '\n') {
      continue;
    }
    if (ch == '\r') {
      cmd[len] = '\0';
      if (overflow) {
        s_last[0] = '\0';
        finish_q();
      } else if (len == 0) {
        if (s_last[0] != '\0') {
          dispatch(s_last);
        } else {
          prompt();
        }
      } else {
        memcpy(s_last, cmd, (size_t)len + 1);
        dispatch(cmd);
      }
      len = 0;
      overflow = false;
      continue;
    }
    if (ch == '\0' || len + 1 >= (int)sizeof(cmd)) overflow = true;
    if (!overflow) cmd[len++] = (char)ch;
  }
}

void stn_engine_start(void) {
  if (xTaskCreate(engine_task, "stn_elm", 12288, NULL, 5, NULL) != pdPASS) {
    return;
  }
}
