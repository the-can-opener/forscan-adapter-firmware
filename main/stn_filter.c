#include "stn_filter.h"

#include <string.h>

#include "stn_state.h"

#define STN_FILTER_MAX 16
#define STN_FILTER_BYTES 5

typedef struct {
  bool used;
  uint8_t len;
  uint8_t pattern[STN_FILTER_BYTES];
  uint8_t mask[STN_FILTER_BYTES];
} stn_filter_t;

static stn_filter_t s_filters[3][STN_FILTER_MAX];

void stn_filter_reset(void) { memset(s_filters, 0, sizeof(s_filters)); }

void stn_filter_clear_all(void) { stn_filter_reset(); }

void stn_filter_clear(int kind) {
  if (kind >= 0 && kind < 3) {
    memset(s_filters[kind], 0, sizeof(s_filters[kind]));
  }
}

bool stn_filter_add(int kind, const uint8_t *pattern, const uint8_t *mask,
                    uint8_t len) {
  if (kind < 0 || kind > 2 || pattern == NULL || mask == NULL || len == 0 ||
      len > STN_FILTER_BYTES) {
    return false;
  }
  for (int i = 0; i < STN_FILTER_MAX; i++) {
    if (!s_filters[kind][i].used) {
      s_filters[kind][i].used = true;
      s_filters[kind][i].len = len;
      memcpy(s_filters[kind][i].pattern, pattern, len);
      memcpy(s_filters[kind][i].mask, mask, len);
      return true;
    }
  }
  return false;
}

bool stn_filter_parse_add(int kind, const char *arg) {
  uint8_t pattern[STN_FILTER_BYTES];
  uint8_t mask[STN_FILTER_BYTES];
  char pat_text[24];
  char mask_text[24];
  const char *comma;
  size_t pat_len;
  int pat_n;
  int mask_n;
  if (arg == NULL) {
    return false;
  }
  comma = strchr(arg, ',');
  if (comma == NULL || comma == arg) {
    return false;
  }
  pat_len = (size_t)(comma - arg);
  if (pat_len >= sizeof(pat_text)) {
    return false;
  }
  memcpy(pat_text, arg, pat_len);
  pat_text[pat_len] = '\0';
  strncpy(mask_text, comma + 1, sizeof(mask_text) - 1);
  mask_text[sizeof(mask_text) - 1] = '\0';
  pat_n = stn_parse_hex_payload(pat_text, pattern, STN_FILTER_BYTES);
  mask_n = stn_parse_hex_payload(mask_text, mask, STN_FILTER_BYTES);
  if (pat_n <= 0 || pat_n != mask_n) {
    return false;
  }
  return stn_filter_add(kind, pattern, mask, (uint8_t)pat_n);
}

static void build_key(uint32_t id, bool extended, const uint8_t *data,
                      uint8_t len, uint8_t *key, uint8_t *key_len) {
  uint8_t copy = len;
  if (extended) {
    key[0] = (uint8_t)((id >> 24) & 0x1F);
    key[1] = (uint8_t)((id >> 16) & 0xFF);
    key[2] = (uint8_t)((id >> 8) & 0xFF);
    key[3] = (uint8_t)(id & 0xFF);
    if (copy > 1) {
      copy = 1;
    }
    if (copy > 0 && data != NULL) {
      memcpy(key + 4, data, copy);
    }
    *key_len = (uint8_t)(4 + copy);
    return;
  }
  key[0] = (uint8_t)((id >> 8) & 0x07);
  key[1] = (uint8_t)(id & 0xFF);
  if (copy > 3) {
    copy = 3;
  }
  if (copy > 0 && data != NULL) {
    memcpy(key + 2, data, copy);
  }
  *key_len = (uint8_t)(2 + copy);
}

static bool matches(const stn_filter_t *filter, const uint8_t *key,
                    uint8_t key_len) {
  if (!filter->used || key_len < filter->len) {
    return false;
  }
  for (uint8_t i = 0; i < filter->len; i++) {
    if ((key[i] & filter->mask[i]) != (filter->pattern[i] & filter->mask[i])) {
      return false;
    }
  }
  return true;
}

static bool any_used(int kind) {
  for (int i = 0; i < STN_FILTER_MAX; i++) {
    if (s_filters[kind][i].used) {
      return true;
    }
  }
  return false;
}

static bool any_match(int kind, const uint8_t *key, uint8_t key_len) {
  for (int i = 0; i < STN_FILTER_MAX; i++) {
    if (matches(&s_filters[kind][i], key, key_len)) {
      return true;
    }
  }
  return false;
}

bool stn_filter_allows(uint32_t id, bool extended, const uint8_t *data,
                       uint8_t len) {
  uint8_t key[8];
  uint8_t key_len = 0;
  build_key(id, extended, data, len, key, &key_len);
  if (any_match(STN_FILTER_BLOCK, key, key_len)) {
    return false;
  }
  if (!any_used(STN_FILTER_PASS)) {
    return true;
  }
  return any_match(STN_FILTER_PASS, key, key_len);
}

bool stn_filter_wants_fc(uint32_t id, bool extended, const uint8_t *data,
                         uint8_t len) {
  uint8_t key[8];
  uint8_t key_len = 0;
  if (!stn_state()->can_flow_control) {
    return false;
  }
  if (!any_used(STN_FILTER_FC)) {
    return true;
  }
  build_key(id, extended, data, len, key, &key_len);
  return any_match(STN_FILTER_FC, key, key_len);
}
