#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define STN_MAX_PAYLOAD 4096
#define STN_PP_COUNT 48
#define STN_FC_PAIR_MAX 8

typedef enum {
  STN_BUS_HS = 0,
  STN_BUS_MS = 1,
  STN_BUS_NONE = 2,
} stn_bus_t;

typedef enum {
  STN_KIND_ISOTP = 0,
  STN_KIND_RAW = 1,
  STN_KIND_J1939 = 2,
  STN_KIND_LEGACY = 3,
} stn_kind_t;

typedef struct {
  bool used;
  bool extended;
  uint32_t tx_id;
  uint32_t rx_id;
  bool has_ext;
  uint8_t tx_ext;
  uint8_t rx_ext;
} stn_fc_pair_t;

typedef struct {
  bool echo;
  bool linefeed;
  bool spaces;
  bool headers;
  bool can_display_dlc;
  bool responses_on;
  uint8_t adaptive_mode;
  uint8_t expected_responses;
  bool long_messages;
  bool can_auto_format;
  bool can_flow_control;
  bool can_variable_dlc;
  bool seg_rx;
  bool seg_tx;
  bool auto_filter;
  bool protocol_open;
  bool monitoring;
  bool auto_protocol;
  bool auto_fallback;
  bool elm_auto;
  uint8_t elm_protocol;
  uint8_t st_protocol;
  stn_bus_t bus;
  stn_kind_t kind;
  uint32_t bitrate;
  bool extended_id;
  uint32_t header_id;
  bool header_user;
  uint8_t can_priority;
  uint8_t fc_mode;
  bool fc_header_set;
  bool fc_header_ext;
  uint32_t fc_header_id;
  uint8_t fc_data[5];
  uint8_t fc_data_len;
  uint32_t timeout_ms;
  uint32_t tx_timeout_ms;
  uint32_t fc_timeout_ms;
  uint32_t cf_timeout_ms;
  uint32_t stmin_adjust_us;
  uint32_t min_request_gap_ms;
  uint8_t tester_address;
  uint8_t monitor_mode;
  uint16_t voltage_mv;
  int16_t voltage_offset_mv;
  uint32_t baud_timeout_ms;
  bool cra_set;
  uint32_t cra_id;
  bool cf_set;
  uint32_t cf_id;
  bool cm_set;
  uint32_t cm_mask;
  uint8_t caf_format;
  bool has_ext_addr;
  uint8_t ext_addr;
  uint8_t pp[STN_PP_COUNT];
  bool pp_on[STN_PP_COUNT];
  stn_fc_pair_t fc_pairs[STN_FC_PAIR_MAX];
  char serial[16];
  uint32_t por_count;
  int64_t boot_us;
} stn_state_t;

void stn_state_init(void);
stn_state_t *stn_state(void);
void stn_state_reset_runtime(void);
bool stn_state_apply_st_protocol(uint8_t protocol);
bool stn_state_apply_elm_protocol(uint8_t protocol);
bool stn_state_set_bitrate(uint32_t bitrate);
const char *stn_state_protocol_name(void);
uint8_t stn_state_protocol_number(void);
void stn_state_clear_fc_pairs(void);
bool stn_state_add_fc_pair(uint32_t tx_id, bool tx_ext, uint32_t rx_id,
                           bool rx_ext);

int stn_hex_nibble(char c);
bool stn_parse_hex_u32(const char *text, int digits, uint32_t *out);
int stn_parse_hex_payload(const char *text, uint8_t *out, int cap);
void stn_compact(const char *in, char *out, size_t cap);
