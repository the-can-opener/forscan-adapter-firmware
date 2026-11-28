#include "stn_state.h"

#include "sdkconfig.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"

#define STATE_TAG "STN"

typedef struct {
  uint8_t number;
  stn_bus_t bus;
  uint32_t bitrate;
  bool extended;
  stn_kind_t kind;
  bool variable_dlc;
  uint32_t header;
  uint8_t elm;
  const char *name;
} proto_def_t;

static const proto_def_t PROTOCOLS[] = {
    {31, STN_BUS_HS, 500000, false, STN_KIND_RAW, true, 0x7DF, 6,
     "ISO 11898 (CAN 11/500)"},
    {32, STN_BUS_HS, 500000, true, STN_KIND_RAW, true, 0x18DB33F1, 7,
     "ISO 11898 (CAN 29/500)"},
    {33, STN_BUS_HS, 500000, false, STN_KIND_ISOTP, false, 0x7DF, 6,
     "ISO 15765-4 (CAN 11/500)"},
    {34, STN_BUS_HS, 500000, true, STN_KIND_ISOTP, false, 0x18DB33F1, 7,
     "ISO 15765-4 (CAN 29/500)"},
    {35, STN_BUS_HS, 250000, false, STN_KIND_ISOTP, false, 0x7DF, 8,
     "ISO 15765-4 (CAN 11/250)"},
    {36, STN_BUS_HS, 250000, true, STN_KIND_ISOTP, false, 0x18DB33F1, 9,
     "ISO 15765-4 (CAN 29/250)"},
    {41, STN_BUS_HS, 250000, false, STN_KIND_J1939, false, 0x7DF, 0x0B,
     "SAE J1939 (CAN 11/250)"},
    {42, STN_BUS_HS, 250000, true, STN_KIND_J1939, false, 0x18EAFFF9, 0x0A,
     "SAE J1939 (CAN 29/250)"},
    {51, STN_BUS_MS, 125000, false, STN_KIND_RAW, true, 0x7DF, 0x0B,
     "ISO 11898 (CAN 11/125)"},
    {52, STN_BUS_MS, 125000, true, STN_KIND_RAW, true, 0x18DB33F1, 0x0B,
     "ISO 11898 (CAN 29/125)"},
    {53, STN_BUS_MS, 125000, false, STN_KIND_ISOTP, false, 0x7DF, 0x0B,
     "ISO 15765-4 (CAN 11/125)"},
    {54, STN_BUS_MS, 125000, true, STN_KIND_ISOTP, false, 0x18DB33F1, 0x0B,
     "ISO 15765-4 (CAN 29/125)"},
};

static const uint8_t PP_DEFAULTS[STN_PP_COUNT] = {
    0xFF, 0xFF, 0xFF, 0x19, 0x01, 0xFF, 0xF1, 0x09, 0xFF, 0x00, 0x0A, 0xFF,
    0x23, 0x0D, 0x5A, 0xFF, 0x0D, 0x00, 0x00, 0xF4, 0x50, 0x0A, 0xFF, 0x92,
    0x00, 0x28, 0x0A, 0x0A, 0x03, 0x0F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0x04, 0x02, 0xE0, 0x04, 0x80, 0x0A,
};

static stn_state_t s_state;

static const proto_def_t *find_protocol(uint8_t number) {
  for (size_t i = 0; i < sizeof(PROTOCOLS) / sizeof(PROTOCOLS[0]); i++) {
    if (PROTOCOLS[i].number == number) {
      return &PROTOCOLS[i];
    }
  }
  return NULL;
}

static void apply_def(const proto_def_t *def) {
  s_state.st_protocol = def->number;
  s_state.elm_protocol = def->elm;
  s_state.auto_protocol = false;
  s_state.auto_fallback = false;
  s_state.bus = def->bus;
  s_state.kind = def->kind;
  s_state.bitrate = def->bitrate;
  s_state.extended_id = def->extended;
  s_state.can_variable_dlc = def->variable_dlc;
  s_state.protocol_open = false;
  if (!s_state.header_user) {
    s_state.header_id = def->header;
  }
}

static void load_identity(void) {
  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_BASE);
  uint32_t mix = ((uint32_t)mac[2] << 24) | ((uint32_t)mac[3] << 16) |
                 ((uint32_t)mac[4] << 8) | mac[5];
  snprintf(s_state.serial, sizeof(s_state.serial), "2232%08lu",
           (unsigned long)(mix % 100000000UL));

  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
      err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  if (err != ESP_OK) {
    ESP_LOGW(STATE_TAG, "NVS init failed: %s", esp_err_to_name(err));
    return;
  }

  nvs_handle_t handle;
  if (nvs_open("stn", NVS_READWRITE, &handle) != ESP_OK) {
    return;
  }
  uint32_t por = 0;
  uint16_t mv = 0;
  nvs_get_u32(handle, "por", &por);
  por++;
  nvs_set_u32(handle, "por", por);
  if (nvs_get_u16(handle, "vmv", &mv) == ESP_OK && mv > 0) {
    s_state.voltage_mv = mv;
  }
  nvs_commit(handle);
  nvs_close(handle);
  s_state.por_count = por;
}

void stn_state_reset_runtime(void) {
  char serial[16];
  uint32_t por = s_state.por_count;
  int64_t boot = s_state.boot_us;
  uint16_t mv = s_state.voltage_mv;
  memcpy(serial, s_state.serial, sizeof(serial));
  memset(&s_state, 0, sizeof(s_state));
  memcpy(s_state.serial, serial, sizeof(s_state.serial));
  s_state.por_count = por;
  s_state.boot_us = boot;
  s_state.voltage_mv = mv == 0 ? CONFIG_FORSCAN_VOLTAGE_MV : mv;

  s_state.echo = true;
  s_state.spaces = true;
  s_state.responses_on = true;
  s_state.can_auto_format = true;
  s_state.can_flow_control = true;
  s_state.adaptive_mode = 1;
  s_state.auto_protocol = true;
  s_state.elm_auto = true;
  s_state.elm_protocol = 0;
  s_state.bus = STN_BUS_HS;
  s_state.kind = STN_KIND_ISOTP;
  s_state.bitrate = 500000;
  s_state.header_id = 0x7DF;
  s_state.can_priority = 0x18;
  s_state.timeout_ms = 200;
  s_state.tx_timeout_ms = 100;
  s_state.fc_timeout_ms = 75;
  s_state.cf_timeout_ms = 150;
  s_state.baud_timeout_ms = 75;
  s_state.monitor_mode = 1;
  memcpy(s_state.pp, PP_DEFAULTS, sizeof(PP_DEFAULTS));
}

void stn_state_init(void) {
  s_state.boot_us = esp_timer_get_time();
  s_state.voltage_mv = CONFIG_FORSCAN_VOLTAGE_MV;
  load_identity();
  stn_state_reset_runtime();
  ESP_LOGI(STATE_TAG, "OBDLink EX serial %s", s_state.serial);
}

stn_state_t *stn_state(void) { return &s_state; }

bool stn_state_apply_st_protocol(uint8_t protocol) {
  const proto_def_t *def = find_protocol(protocol);
  if (def == NULL) {
    return false;
  }
  apply_def(def);
  s_state.elm_auto = false;
  return true;
}

bool stn_state_apply_elm_protocol(uint8_t protocol) {
  uint8_t mapped = 0;
  switch (protocol) {
  case 0:
    s_state.auto_protocol = true;
    s_state.auto_fallback = false;
    s_state.elm_auto = true;
    s_state.elm_protocol = 0;
    s_state.st_protocol = 0;
    s_state.protocol_open = false;
    s_state.bus = STN_BUS_HS;
    s_state.kind = STN_KIND_ISOTP;
    s_state.bitrate = 500000;
    s_state.extended_id = false;
    if (!s_state.header_user) {
      s_state.header_id = 0x7DF;
    }
    return true;
  case 6:
    mapped = 33;
    break;
  case 7:
    mapped = 34;
    break;
  case 8:
    mapped = 35;
    break;
  case 9:
    mapped = 36;
    break;
  case 0x0A:
    mapped = 42;
    break;
  case 0x0B:
    mapped = 53;
    break;
  case 0x0C:
    s_state.st_protocol = 0;
    s_state.elm_protocol = 0x0C;
    s_state.elm_auto = false;
    s_state.auto_protocol = false;
    s_state.auto_fallback = false;
    s_state.bus = STN_BUS_HS;
    s_state.kind = STN_KIND_ISOTP;
    s_state.bitrate = 50000;
    s_state.extended_id = false;
    s_state.can_variable_dlc = false;
    s_state.protocol_open = false;
    if (!s_state.header_user) {
      s_state.header_id = 0x7DF;
    }
    return true;
  case 1:
  case 2:
  case 3:
  case 4:
  case 5:
    s_state.elm_protocol = protocol;
    s_state.st_protocol = 0;
    s_state.elm_auto = false;
    s_state.auto_protocol = false;
    s_state.auto_fallback = false;
    s_state.kind = STN_KIND_LEGACY;
    s_state.bus = STN_BUS_NONE;
    s_state.protocol_open = false;
    return true;
  default:
    return false;
  }
  return stn_state_apply_st_protocol(mapped);
}

bool stn_state_set_bitrate(uint32_t bitrate) {
  if (bitrate < 10000) {
    bitrate = 10000;
  }
  if (bitrate > 5000000) {
    bitrate = 5000000;
  }
  s_state.bitrate = bitrate;
  s_state.protocol_open = false;
  return true;
}

const char *stn_state_protocol_name(void) {
  if (s_state.auto_protocol || s_state.st_protocol == 0) {
    switch (s_state.elm_protocol) {
    case 0:
      return "AUTO";
    case 1:
      return "SAE J1850 PWM";
    case 2:
      return "SAE J1850 VPW";
    case 3:
      return "ISO 9141-2";
    case 4:
      return "ISO 14230-4 (KWP 5BAUD)";
    case 5:
      return "ISO 14230-4 (KWP FAST)";
    case 0x0C:
      return "USER1 CAN (11/50)";
    default:
      break;
    }
  }
  const proto_def_t *def = find_protocol(s_state.st_protocol);
  if (def != NULL) {
    return def->name;
  }
  return "AUTO";
}

uint8_t stn_state_protocol_number(void) {
  if (s_state.st_protocol != 0) {
    return s_state.st_protocol;
  }
  return s_state.elm_protocol;
}

void stn_state_clear_fc_pairs(void) {
  memset(s_state.fc_pairs, 0, sizeof(s_state.fc_pairs));
}

bool stn_state_add_fc_pair(uint32_t tx_id, bool tx_ext, uint32_t rx_id,
                           bool rx_ext) {
  if (tx_ext != rx_ext) {
    return false;
  }
  for (int i = 0; i < STN_FC_PAIR_MAX; i++) {
    if (!s_state.fc_pairs[i].used ||
        (s_state.fc_pairs[i].tx_id == tx_id &&
         s_state.fc_pairs[i].rx_id == rx_id)) {
      s_state.fc_pairs[i].used = true;
      s_state.fc_pairs[i].extended = tx_ext;
      s_state.fc_pairs[i].tx_id = tx_id;
      s_state.fc_pairs[i].rx_id = rx_id;
      return true;
    }
  }
  return false;
}

int stn_hex_nibble(char c) {
  if (c >= '0' && c <= '9') {
    return c - '0';
  }
  if (c >= 'A' && c <= 'F') {
    return c - 'A' + 10;
  }
  if (c >= 'a' && c <= 'f') {
    return c - 'a' + 10;
  }
  return -1;
}

bool stn_parse_hex_u32(const char *text, int digits, uint32_t *out) {
  uint32_t value = 0;
  if (text == NULL || out == NULL || digits <= 0 || digits > 8) {
    return false;
  }
  for (int i = 0; i < digits; i++) {
    int nibble = stn_hex_nibble(text[i]);
    if (nibble < 0) {
      return false;
    }
    value = (value << 4) | (uint32_t)nibble;
  }
  *out = value;
  return true;
}

int stn_parse_hex_payload(const char *text, uint8_t *out, int cap) {
  int digits = 0;
  if (text == NULL || out == NULL || cap <= 0) {
    return -1;
  }
  for (const char *cursor = text; *cursor != '\0'; cursor++) {
    if (stn_hex_nibble(*cursor) >= 0) {
      digits++;
    }
  }
  if (digits == 0) {
    return 0;
  }
  if ((digits + 1) / 2 > cap) {
    return -1;
  }
  int count = 0;
  int high = -1;
  if (digits % 2) {
    high = 0;
  }
  for (const char *cursor = text; *cursor != '\0'; cursor++) {
    int nibble = stn_hex_nibble(*cursor);
    if (nibble < 0) {
      continue;
    }
    if (high < 0) {
      high = nibble;
    } else {
      out[count++] = (uint8_t)((high << 4) | nibble);
      high = -1;
    }
  }
  return count;
}

void stn_compact(const char *in, char *out, size_t cap) {
  size_t used = 0;
  if (out == NULL || cap == 0) {
    return;
  }
  if (in == NULL) {
    out[0] = '\0';
    return;
  }
  for (size_t i = 0; in[i] != '\0' && used + 1 < cap; i++) {
    unsigned char ch = (unsigned char)in[i];
    if (ch == ' ' || ch == '\t') {
      continue;
    }
    out[used++] = (char)toupper(ch);
  }
  out[used] = '\0';
}
