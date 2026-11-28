#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void transport_start(void);

// Single command-engine consumer. Only bind at the top of its loop: all reads,
// writes and cancellation checks then refer to that generation until rebound.
bool transport_bind_session(bool *rx_overflow);
bool transport_session_changed(void);
int transport_read(uint8_t *buf, size_t len, uint32_t timeout_ms);
bool transport_rx_pending(void);
void transport_write(const void *data, size_t len);
void transport_write_str(const char *text);

// The TCP accept task alone owns/ closes sock. Detach before close.
void transport_set_wifi_client(int sock);
void transport_ingest_wifi(int sock, const uint8_t *data, size_t len);
bool transport_wifi_is_active(void);
