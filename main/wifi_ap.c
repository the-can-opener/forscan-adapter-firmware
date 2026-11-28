#include "wifi_ap.h"

#include "sdkconfig.h"
#include "transport.h"

#ifdef CONFIG_FORSCAN_WIFI_ENABLED
#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

#define WIFI_TAG "WIFI"

// This task alone accepts, receives and closes. The command engine can only
// write under the transport mutex, which detach acquires before close.
static void accept_task(void *arg) {
  int listen_fd = (int)(intptr_t)arg;
  uint8_t buf[512];
  while (1) {
    int sock = accept(listen_fd, NULL, NULL);
    if (sock < 0) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    int yes = 1;
    int idle = 5;
    int interval = 1;
    int probes = 3;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
    setsockopt(sock, SOL_SOCKET, SO_KEEPALIVE, &yes, sizeof(yes));
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof(interval));
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPCNT, &probes, sizeof(probes));
    transport_set_wifi_client(sock);
    for (;;) {
      int n = recv(sock, buf, sizeof(buf), 0);
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) break;
      transport_ingest_wifi(sock, buf, (size_t)n);
    }
    transport_set_wifi_client(-1);
    close(sock);
  }
}

int wifi_ap_write(int sock, const void *data, size_t len) {
  int n = send(sock, data, len, MSG_DONTWAIT);
  // A partial response is not a valid session. Wake recv, leaving descriptor
  // lifetime to its one owner and avoiding unbounded retries on a stalled peer.
  if (n < 0 || (size_t)n != len) shutdown(sock, SHUT_RDWR);
  return n;
}

void wifi_ap_start(void) {
  const char *password = CONFIG_FORSCAN_WIFI_PASSWORD;
  size_t pass_len = strlen(password);
  if (pass_len < 8 || pass_len > 63) {
    ESP_LOGE(WIFI_TAG, "Wi-Fi disabled: configure an 8-63 byte WPA2 passphrase");
    return;
  }
  esp_netif_ip_info_t info = {0};
  if (esp_netif_str_to_ip4(CONFIG_FORSCAN_WIFI_IP, &info.ip) != ESP_OK) {
    ESP_LOGE(WIFI_TAG, "Wi-Fi disabled: invalid IPv4 address");
    return;
  }
  info.gw = info.ip;
  IP4_ADDR(&info.netmask, 255, 255, 255, 0);
  ESP_ERROR_CHECK(esp_netif_init());
  esp_err_t err = esp_event_loop_create_default();
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);
  esp_netif_t *netif = esp_netif_create_default_wifi_ap();
  if (netif == NULL) {
    ESP_LOGE(WIFI_TAG, "Failed to create AP netif");
    return;
  }
  ESP_ERROR_CHECK(esp_netif_dhcps_stop(netif));
  ESP_ERROR_CHECK(esp_netif_set_ip_info(netif, &info));
  ESP_ERROR_CHECK(esp_netif_dhcps_start(netif));

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));
  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
  char ssid[33];
  snprintf(ssid, sizeof(ssid), "%.27s-%02X%02X", CONFIG_FORSCAN_WIFI_SSID_PREFIX, mac[4], mac[5]);
  wifi_config_t ap = {0};
  ap.ap.ssid_len = strlen(ssid);
  memcpy(ap.ap.ssid, ssid, ap.ap.ssid_len);
  ap.ap.channel = 6;
  ap.ap.max_connection = 1;
  memcpy(ap.ap.password, password, pass_len);
  ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
  ESP_ERROR_CHECK(esp_wifi_start());

  int fd = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
  if (fd >= 0) {
    struct sockaddr_in addr = {
        .sin_family = AF_INET, .sin_port = htons(CONFIG_FORSCAN_WIFI_PORT),
        .sin_addr.s_addr = info.ip.addr,
    };
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) == 0 && listen(fd, 1) == 0 &&
        xTaskCreate(accept_task, "wifi_accept", 4096, (void *)(intptr_t)fd, 4, NULL) == pdPASS) {
      ESP_LOGI(WIFI_TAG, "SoftAP %s at %s port %d", ssid, CONFIG_FORSCAN_WIFI_IP, CONFIG_FORSCAN_WIFI_PORT);
      return;
    }
    close(fd);
  }
  ESP_LOGE(WIFI_TAG, "TCP listener unavailable, stopping Wi-Fi");
  esp_wifi_stop();
}
#else
void wifi_ap_start(void) {}
int wifi_ap_write(int sock, const void *data, size_t len) {
  (void)sock;
  (void)data;
  (void)len;
  return -1;
}
#endif

bool wifi_ap_client_connected(void) { return transport_wifi_is_active(); }
