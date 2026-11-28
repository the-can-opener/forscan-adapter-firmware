#pragma once

#include <stdbool.h>
#include <stddef.h>

void wifi_ap_start(void);
// Called under the transport lock; must not wait for socket space indefinitely.
int wifi_ap_write(int sock, const void *data, size_t len);
bool wifi_ap_client_connected(void);
