#pragma once

#include <stdbool.h>
#include <stdint.h>

void stn_filter_reset(void);
bool stn_filter_add(int kind, const uint8_t *pattern, const uint8_t *mask,
                    uint8_t len);
void stn_filter_clear(int kind);
void stn_filter_clear_all(void);
bool stn_filter_parse_add(int kind, const char *arg);
bool stn_filter_allows(uint32_t id, bool extended, const uint8_t *data,
                       uint8_t len);
bool stn_filter_wants_fc(uint32_t id, bool extended, const uint8_t *data,
                         uint8_t len);

#define STN_FILTER_PASS 0
#define STN_FILTER_BLOCK 1
#define STN_FILTER_FC 2
