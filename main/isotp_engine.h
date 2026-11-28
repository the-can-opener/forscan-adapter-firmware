#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "can_driver.h"
#include "stn_state.h"

typedef enum {
  ISOTP_OK = 0,
  ISOTP_NO_DATA,
  ISOTP_BUS_ERROR,
  ISOTP_BUS_BUSY,
  ISOTP_DATA_ERROR,
  ISOTP_STOPPED,
  ISOTP_UNABLE,
} isotp_status_t;

#define ISOTP_MAX_MSGS 8
#define ISOTP_MAX_RAWS 48

typedef struct {
  uint32_t id;
  bool extended;
  uint16_t len;
  uint8_t data[STN_MAX_PAYLOAD];
} isotp_msg_t;

typedef struct {
  isotp_status_t status;
  int msg_count;
  isotp_msg_t msgs[ISOTP_MAX_MSGS];
  int raw_count;
  can_rx_frame_t raws[ISOTP_MAX_RAWS];
} isotp_result_t;

typedef struct {
  uint32_t can_id;
  bool extended;
  bool has_ext_addr;
  uint8_t ext_addr;
  uint32_t timeout_ms;
  int max_responses;
  bool no_wait;
} isotp_opts_t;

// Serialized exchanges only: the engine has one multi-frame RX assembly buffer.
// In assembled mode, ISOTP_OK requires a complete response, not just raw frames.
void isotp_exchange(const uint8_t *payload, uint16_t payload_len,
                    const isotp_opts_t *opts, isotp_result_t *result,
                    bool (*interrupted)(void));
