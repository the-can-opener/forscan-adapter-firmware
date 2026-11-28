#include "isotp_engine.h"

#include <string.h>

#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "stn_filter.h"

static uint8_t s_asm[STN_MAX_PAYLOAD];

static can_channel_t current_channel(void) {
  return stn_state()->bus == STN_BUS_MS ? CAN_CH_MS : CAN_CH_HS;
}

static bool send_frame(can_channel_t channel, uint32_t id, bool extended,
                       const uint8_t *data, uint8_t len) {
  stn_state_t *state = stn_state();
  uint8_t frame[8] = {0};
  uint8_t dlc = len;
  if (len > 8) {
    return false;
  }
  if (len > 0 && data != NULL) {
    memcpy(frame, data, len);
  }
  if (!state->can_variable_dlc && state->kind == STN_KIND_ISOTP) {
    dlc = 8;
  }
  return can_driver_transmit(channel, id, extended, frame, dlc,
                             state->tx_timeout_ms);
}

static void wait_us(uint32_t us) {
  int64_t deadline = esp_timer_get_time() + us;
  TickType_t ticks = pdMS_TO_TICKS(us / 1000);
  if (ticks > 0) {
    vTaskDelay(ticks);
  }
  // A tick delay may wake early relative to the start of this frame gap.
  int64_t remaining = deadline - esp_timer_get_time();
  if (remaining > 0) {
    esp_rom_delay_us((uint32_t)remaining);
  }
}

static void wait_stmin(uint8_t stmin) {
  uint32_t us = stn_state()->stmin_adjust_us;
  if (stmin <= 127) {
    us += (uint32_t)stmin * 1000U;
  } else if (stmin >= 0xF1 && stmin <= 0xF9) {
    us += (uint32_t)(stmin - 0xF0) * 100U;
  } else {
    us += 127000U;  // Reserved encodings use the longest defined STmin.
  }
  wait_us(us);
}

static bool is_pending(const uint8_t *data, uint16_t len) {
  return len >= 3 && data[0] == 0x7F && data[2] == 0x78;
}

static bool response_id_ok(uint32_t req_id, bool req_ext, uint32_t id,
                           bool ext) {
  const stn_state_t *state = stn_state();
  bool pair_for_tx = false;
  if (ext != req_ext) {
    return false;
  }
  for (int i = 0; i < STN_FC_PAIR_MAX; i++) {
    const stn_fc_pair_t *pair = &state->fc_pairs[i];
    if (!pair->used || pair->extended != req_ext || pair->tx_id != req_id) {
      continue;
    }
    pair_for_tx = true;
    if (pair->rx_id == id) {
      return true;
    }
  }
  if (pair_for_tx) {
    return false;
  }
  if (state->cra_set) {
    return id == state->cra_id;
  }
  if (req_id == (ext ? 0x18DB33F1U : 0x7DFU)) {
    for (int i = 0; i < STN_FC_PAIR_MAX; i++) {
      const stn_fc_pair_t *pair = &state->fc_pairs[i];
      if (pair->used && pair->extended == ext && pair->rx_id == id) {
        return true;
      }
    }
  }
  if (!ext) {
    if (req_id == 0x7DF) {
      return id >= 0x7E8 && id <= 0x7EF;
    }
    if (req_id <= 0x7F7) {
      return id == (req_id + 8);
    }
    return id == req_id;
  }
  if (req_id == 0x18DB33F1) {
    return (id & 0x1FFFFF00U) == 0x18DAF100U;
  }
  if ((req_id & 0xFFFF0000U) == 0x18DA0000U) {
    uint32_t dest = (req_id >> 8) & 0xFF;
    uint32_t src = req_id & 0xFF;
    return id == (0x18DA0000U | (src << 8) | dest);
  }
  return true;
}

static bool hardware_id_ok(uint32_t id) {
  const stn_state_t *state = stn_state();
  if (!state->cf_set || !state->cm_set) {
    return true;
  }
  return (id & state->cm_mask) == (state->cf_id & state->cm_mask);
}

static bool functional_id(uint32_t id, bool extended) {
  return extended ? id == 0x18DB33F1 : id == 0x7DF;
}

static bool fc_destination(uint32_t req_id, uint32_t rx_id, bool extended,
                           uint32_t *id) {
  const stn_state_t *state = stn_state();
  const stn_fc_pair_t *configured = NULL;
  for (int i = 0; i < STN_FC_PAIR_MAX; i++) {
    const stn_fc_pair_t *pair = &state->fc_pairs[i];
    if (pair->used && pair->extended == extended && pair->rx_id == rx_id &&
        !functional_id(pair->tx_id, extended)) {
      if (pair->tx_id == req_id || !configured) {
        configured = pair;
      }
    }
  }
  if (configured) {
    *id = configured->tx_id;
    return true;
  }
  // Functional requests have no single FC destination. Reply physically.
  if (!extended && req_id == 0x7DF && rx_id >= 0x7E8 && rx_id <= 0x7EF) {
    *id = rx_id - 8;
  } else if (extended && req_id == 0x18DB33F1 &&
             (rx_id & 0x1FFFFF00U) == 0x18DAF100U) {
    *id = 0x18DA00F1U | ((rx_id & 0xFFU) << 8);
  } else {
    *id = req_id;
  }
  return !functional_id(*id, extended);
}

static bool recv_frame(can_channel_t channel, can_rx_frame_t *frame,
                       int64_t deadline_us, bool (*interrupted)(void),
                       bool *stopped) {
  while (esp_timer_get_time() < deadline_us) {
    if (interrupted != NULL && interrupted()) {
      *stopped = true;
      return false;
    }
    int64_t left = deadline_us - esp_timer_get_time();
    if (left <= 0) {
      break;
    }
    uint32_t ms = left >= 10000 ? 10 : (uint32_t)((left + 999) / 1000);
    if (can_driver_receive(channel, frame, ms)) {
      return esp_timer_get_time() <= deadline_us;
    }
  }
  return false;
}

static void remember_raw(isotp_result_t *result, const can_rx_frame_t *frame) {
  if (result->raw_count >= ISOTP_MAX_RAWS) {
    return;
  }
  result->raws[result->raw_count++] = *frame;
}

static bool push_msg(isotp_result_t *result, uint32_t id, bool extended,
                     const uint8_t *data, uint16_t len) {
  isotp_msg_t *msg;
  if (result->msg_count >= ISOTP_MAX_MSGS || len > STN_MAX_PAYLOAD) {
    return false;
  }
  msg = &result->msgs[result->msg_count++];
  msg->id = id;
  msg->extended = extended;
  msg->len = len;
  if (len > 0 && data != NULL) {
    memcpy(msg->data, data, len);
  }
  return true;
}

static bool send_fc(can_channel_t channel, uint32_t tx_id, bool extended,
                    bool has_ext, uint8_t ext_addr) {
  const stn_state_t *state = stn_state();
  uint8_t frame[8] = {0};
  uint8_t len = 0;
  if (has_ext) {
    frame[len++] = ext_addr;
  }
  if ((state->fc_mode == 1 || state->fc_mode == 2) && state->fc_data_len > 0) {
    uint8_t copy = state->fc_data_len;
    if (copy > (uint8_t)(8 - len)) {
      copy = (uint8_t)(8 - len);
    }
    memcpy(frame + len, state->fc_data, copy);
    len = (uint8_t)(len + copy);
  } else {
    frame[len++] = 0x30;
    frame[len++] = 0x00;
    frame[len++] = 0x00;
  }
  return send_frame(channel, tx_id, extended, frame, len);
}

static bool await_cts(can_channel_t channel, const isotp_opts_t *opts,
                      isotp_result_t *result, bool (*interrupted)(void),
                      uint8_t *block_size, uint8_t *stmin) {
  int pci_at = opts->has_ext_addr ? 1 : 0;
  int64_t timeout = (int64_t)stn_state()->fc_timeout_ms * 1000;
  int64_t deadline = esp_timer_get_time() + timeout;
  bool stopped = false;
  can_rx_frame_t rx;
  unsigned waits = 0;
  while (recv_frame(channel, &rx, deadline, interrupted, &stopped)) {
    if (rx.rtr || rx.len > 8 || rx.len < pci_at + 1 ||
        (pci_at && rx.data[0] != opts->ext_addr) ||
        !response_id_ok(opts->can_id, opts->extended, rx.id, rx.ide != 0) ||
        (rx.data[pci_at] >> 4) != 3) {
      continue;
    }
    if (rx.len < pci_at + 3) {
      break;
    }
    switch (rx.data[pci_at] & 0x0F) {
      case 0:  // Continue to send
        *block_size = rx.data[pci_at + 1];
        *stmin = rx.data[pci_at + 2];
        return true;
      case 1:  // Wait; do not allow a peer to stall the adapter indefinitely.
        if (++waits <= 8) {
          deadline = esp_timer_get_time() + timeout;
          continue;
        }
        break;
      default:  // Overflow or invalid flow status
        break;
    }
    break;
  }
  result->status = stopped ? ISOTP_STOPPED : ISOTP_DATA_ERROR;
  return false;
}

static bool send_isotp(can_channel_t channel, const uint8_t *payload,
                       uint16_t payload_len, const isotp_opts_t *opts,
                       isotp_result_t *result, bool (*interrupted)(void)) {
  stn_state_t *state = stn_state();
  int ext = opts->has_ext_addr ? 1 : 0;
  int sf_max = 7 - ext;
  uint8_t frame[8];
  if (payload_len <= sf_max) {
    uint8_t len = 0;
    if (ext) {
      frame[len++] = opts->ext_addr;
    }
    frame[len++] = (uint8_t)payload_len;
    if (payload_len > 0) {
      memcpy(frame + len, payload, payload_len);
      len = (uint8_t)(len + payload_len);
    }
    return send_frame(channel, opts->can_id, opts->extended, frame, len);
  }

  if (functional_id(opts->can_id, opts->extended) ||
      (!state->can_auto_format && !state->seg_tx)) {
    result->status = ISOTP_DATA_ERROR;
    return false;
  }

  uint16_t offset = 0;
  uint8_t len = 0;
  if (ext) {
    frame[len++] = opts->ext_addr;
  }
  if (payload_len <= 0xFFF) {
    frame[len++] = (uint8_t)(0x10 | (payload_len >> 8));
    frame[len++] = (uint8_t)payload_len;
  } else {
    // ISO 15765-2 extended FF_DL: escape followed by a big-endian uint32.
    frame[len++] = 0x10;
    frame[len++] = 0;
    frame[len++] = 0;
    frame[len++] = 0;
    frame[len++] = (uint8_t)(payload_len >> 8);
    frame[len++] = (uint8_t)payload_len;
  }
  uint8_t first = (uint8_t)(8 - len);
  memcpy(frame + len, payload, first);
  len = (uint8_t)(len + first);
  offset = first;
  if (!send_frame(channel, opts->can_id, opts->extended, frame, len)) {
    return false;
  }

  uint8_t block_size = 0, stmin = 0, in_block = 0;
  if (!await_cts(channel, opts, result, interrupted, &block_size, &stmin)) {
    return false;
  }
  uint8_t seq = 1;
  while (offset < payload_len) {
    uint8_t chunk = (uint8_t)(7 - ext);
    uint8_t pos = 0;
    if (payload_len - offset < chunk) {
      chunk = (uint8_t)(payload_len - offset);
    }
    if (ext) {
      frame[pos++] = opts->ext_addr;
    }
    frame[pos++] = (uint8_t)(0x20 | (seq & 0x0F));
    memcpy(frame + pos, payload + offset, chunk);
    pos = (uint8_t)(pos + chunk);
    if (offset != first) {
      wait_stmin(stmin);
    }
    if (interrupted != NULL && interrupted()) {
      result->status = ISOTP_STOPPED;
      return false;
    }
    if (!send_frame(channel, opts->can_id, opts->extended, frame, pos)) {
      return false;
    }
    offset = (uint16_t)(offset + chunk);
    seq = (uint8_t)((seq + 1) & 0x0F);
    if (offset < payload_len && block_size && ++in_block == block_size) {
      in_block = 0;
      if (!await_cts(channel, opts, result, interrupted, &block_size, &stmin)) {
        return false;
      }
    }
  }
  return true;
}

static bool send_raw(can_channel_t channel, const uint8_t *payload,
                     uint16_t payload_len, const isotp_opts_t *opts,
                     isotp_result_t *result) {
  stn_state_t *state = stn_state();
  if (payload_len > 8 && !state->seg_tx && !state->long_messages) {
    result->status = ISOTP_DATA_ERROR;
    return false;
  }
  uint16_t offset = 0;
  while (offset < payload_len) {
    uint8_t chunk = (uint8_t)((payload_len - offset) > 8 ? 8 : payload_len - offset);
    if (!send_frame(channel, opts->can_id, opts->extended, payload + offset,
                    chunk)) {
      return false;
    }
    offset = (uint16_t)(offset + chunk);
    if (offset < payload_len) {
      wait_us(1000 + state->stmin_adjust_us);
    }
  }
  return true;
}

static void collect(can_channel_t channel, const isotp_opts_t *opts,
                    isotp_result_t *result, bool (*interrupted)(void),
                    bool isotp) {
  stn_state_t *state = stn_state();
  int64_t deadline =
      esp_timer_get_time() + (int64_t)opts->timeout_ms * 1000;
  bool assembling = false;
  uint32_t asm_id = 0;
  bool asm_ext = false;
  uint16_t asm_total = 0;
  uint16_t asm_got = 0;
  uint8_t asm_next = 1;
  int accepted = 0;

  while (esp_timer_get_time() < deadline &&
         result->msg_count < ISOTP_MAX_MSGS) {
    can_rx_frame_t frame;
    bool stopped = false;
    if (!recv_frame(channel, &frame, deadline, interrupted, &stopped)) {
      if (stopped) {
        result->status = ISOTP_STOPPED;
      }
      break;
    }
    bool ext = frame.ide != 0;
    if (frame.len > 8 || (isotp && frame.rtr) ||
        !response_id_ok(opts->can_id, opts->extended, frame.id, ext) ||
        !hardware_id_ok(frame.id) ||
        !stn_filter_allows(frame.id, ext, frame.data, frame.len)) {
      continue;
    }
    remember_raw(result, &frame);

    if (!isotp) {
      if (!push_msg(result, frame.id, ext, frame.data, frame.len)) {
        break;
      }
      accepted++;
    } else {
      int pci_at = 0;
      if (opts->has_ext_addr) {
        if (frame.len < 2 || frame.data[0] != opts->ext_addr) {
          continue;
        }
        pci_at = 1;
      }
      if (frame.len <= pci_at) {
        continue;
      }
      uint8_t pci = frame.data[pci_at];
      uint8_t type = (pci >> 4) & 0x0F;
      if (type == 0x0) {
        uint8_t slen = pci & 0x0F;
        if (!slen || slen > frame.len - pci_at - 1 ||
            (assembling && frame.id == asm_id)) {
          result->status = ISOTP_DATA_ERROR;
          return;
        }
        if (!push_msg(result, frame.id, ext, frame.data + pci_at + 1, slen)) {
          break;
        }
        if (is_pending(result->msgs[result->msg_count - 1].data, slen)) {
          result->msg_count--;
          deadline = esp_timer_get_time() + (int64_t)opts->timeout_ms * 1000;
          continue;
        }
        accepted++;
      } else if (type == 0x1) {
        if (frame.len != 8 || assembling) {
          result->status = ISOTP_DATA_ERROR;
          return;
        }
        unsigned pos = pci_at + 2;
        uint32_t total = ((pci & 0x0FU) << 8) | frame.data[pci_at + 1];
        if (total == 0) {
          for (unsigned i = 0; i < 4; i++) {
            total = (total << 8) | frame.data[pos++];
          }
          if (total <= 0xFFF) {
            result->status = ISOTP_DATA_ERROR;
            return;
          }
        }
        if (total <= (uint32_t)(7 - pci_at) || total > STN_MAX_PAYLOAD) {
          result->status = ISOTP_DATA_ERROR;
          return;
        }
        asm_total = (uint16_t)total;
        uint8_t first = (uint8_t)(frame.len - pos);
        memcpy(s_asm, frame.data + pos, first);
        asm_got = first;
        asm_id = frame.id;
        asm_ext = ext;
        asm_next = 1;
        assembling = true;
        if (stn_filter_wants_fc(frame.id, ext, frame.data, frame.len)) {
          uint32_t tx_id;
          bool fc_ext = ext;
          if (state->fc_mode == 1 && state->fc_header_set) {
            tx_id = state->fc_header_id;
            fc_ext = state->fc_header_ext;
          } else if (!fc_destination(opts->can_id, frame.id, ext, &tx_id)) {
            result->status = ISOTP_DATA_ERROR;
            return;
          }
          if (!send_fc(channel, tx_id, fc_ext, opts->has_ext_addr,
                       opts->ext_addr)) {
            result->status = can_driver_bus_off(channel) ? ISOTP_BUS_ERROR : ISOTP_BUS_BUSY;
            return;
          }
        }
        deadline = esp_timer_get_time() + (int64_t)state->cf_timeout_ms * 1000;
        continue;
      } else if (type == 0x2 && assembling && frame.id == asm_id) {
        uint8_t seq = pci & 0x0F;
        uint8_t chunk = (uint8_t)(frame.len - pci_at - 1);
        if (seq != asm_next || (frame.len != 8 && asm_got + chunk < asm_total)) {
          result->status = ISOTP_DATA_ERROR;
          return;
        }
        if (asm_got + chunk > asm_total) {
          chunk = (uint8_t)(asm_total - asm_got);
        }
        memcpy(s_asm + asm_got, frame.data + pci_at + 1, chunk);
        asm_got = (uint16_t)(asm_got + chunk);
        asm_next = (uint8_t)((asm_next + 1) & 0x0F);
        deadline = esp_timer_get_time() + (int64_t)state->cf_timeout_ms * 1000;
        if (asm_got >= asm_total) {
          assembling = false;
          if (is_pending(s_asm, asm_total)) {
            deadline =
                esp_timer_get_time() + (int64_t)opts->timeout_ms * 1000;
          } else if (push_msg(result, asm_id, asm_ext, s_asm, asm_total)) {
            accepted++;
          }
        } else {
          continue;
        }
      } else {
        continue;
      }
    }

    if (opts->max_responses > 0 && accepted >= opts->max_responses) {
      break;
    }
    if (state->adaptive_mode > 0 && opts->max_responses == 0 && accepted > 0) {
      int64_t adapt = esp_timer_get_time() + (state->adaptive_mode >= 2 ? 20000 : 40000);
      if (adapt < deadline) {
        deadline = adapt;
      }
    }
  }

  if (result->status == ISOTP_OK && assembling) {
    result->status = ISOTP_DATA_ERROR;
  } else if (result->status == ISOTP_OK && !accepted) {
    result->status = ISOTP_NO_DATA;
  }
}

void isotp_exchange(const uint8_t *payload, uint16_t payload_len,
                    const isotp_opts_t *opts, isotp_result_t *result,
                    bool (*interrupted)(void)) {
  stn_state_t *state = stn_state();
  can_channel_t channel;
  bool sent;
  if (result == NULL || opts == NULL) {
    return;
  }
  memset(result, 0, sizeof(*result));
  result->status = ISOTP_OK;
  if (state->kind == STN_KIND_LEGACY || state->bus == STN_BUS_NONE) {
    result->status = ISOTP_UNABLE;
    return;
  }
  if (!payload || !payload_len || payload_len > STN_MAX_PAYLOAD) {
    result->status = ISOTP_DATA_ERROR;
    return;
  }
  channel = current_channel();
  if (!can_driver_configure(channel, state->bitrate, false)) {
    result->status = ISOTP_BUS_ERROR;
    return;
  }
  state->protocol_open = true;
  can_driver_flush(channel);

  if (state->kind == STN_KIND_ISOTP &&
      (state->can_auto_format ||
       (state->seg_tx && payload_len > (opts->has_ext_addr ? 6 : 7)))) {
    sent = send_isotp(channel, payload, payload_len, opts, result, interrupted);
  } else {
    sent = send_raw(channel, payload, payload_len, opts, result);
  }
  if (!sent) {
    if (result->status == ISOTP_OK) {
      result->status =
          can_driver_bus_off(channel) ? ISOTP_BUS_ERROR : ISOTP_BUS_BUSY;
    }
    return;
  }
  if (state->min_request_gap_ms > 0) {
    vTaskDelay(pdMS_TO_TICKS(state->min_request_gap_ms));
  }
  if (opts->no_wait) {
    return;
  }
  collect(channel, opts, result, interrupted,
          state->kind == STN_KIND_ISOTP &&
              (state->can_auto_format || state->seg_rx));
}
