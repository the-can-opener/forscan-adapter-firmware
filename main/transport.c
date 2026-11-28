#include "transport.h"

#include <string.h>

#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "soc/soc.h"
#include "soc/usb_serial_jtag_reg.h"
#include "wifi_ap.h"

#define TRANSPORT_TAG "HOST"
#define TRANSPORT_RX_BYTES (16 * 1024)
#define TRANSPORT_USB_RX 2048
#define WRITE_TICKS pdMS_TO_TICKS(100)

// No stream-buffer operation blocks. The mutex serializes producers, reset,
// reads and writes with the owner change. The binary semaphore only wakes the
// single consumer; data and ownership are always rechecked under the mutex.
static SemaphoreHandle_t s_lock, s_ready;
static StreamBufferHandle_t s_rx;
static uint64_t s_generation = 1, s_bound;
static int s_sock = -1;
static bool s_overflow, s_discard, s_usb_connected, s_saw_cr;

static void invalidate_locked(bool overflow) {
  ++s_generation;
  s_overflow = overflow;
  s_discard = overflow;
  s_saw_cr = false;
  xStreamBufferReset(s_rx);
  xSemaphoreGive(s_ready);
}

static void ingest_locked(const uint8_t *data, size_t len) {
  if (len > xStreamBufferSpacesAvailable(s_rx)) {
    // No prefix or suffix of the damaged line may be executed. Drop the
    // queued prefix and resynchronize at a command terminator before queuing.
    invalidate_locked(true);
  }
  if (s_discard) {
    const uint8_t *end = memchr(data, '\r', len);
    if (end == NULL) return;
    size_t skip = (size_t)(end - data) + 1;
    data += skip;
    len -= skip;
    s_discard = false;
    s_saw_cr = true;
  }
  // Drop LF right after CR so CRLF line endings do not stay queued and
  // immediately interrupt the command that CR just started.
  uint8_t filtered[256];
  size_t out = 0;
  bool queued = false;
  for (size_t i = 0; i < len; i++) {
    uint8_t b = data[i];
    if (s_saw_cr && b == '\n') {
      s_saw_cr = false;
      continue;
    }
    s_saw_cr = (b == '\r');
    filtered[out++] = b;
    if (out == sizeof(filtered)) {
      xStreamBufferSend(s_rx, filtered, out, 0);
      out = 0;
      queued = true;
    }
  }
  if (out != 0) {
    xStreamBufferSend(s_rx, filtered, out, 0);
    queued = true;
  }
  if (queued) {
    xSemaphoreGive(s_ready);
  }
}

static void usb_task(void *arg) {
  uint8_t buf[256];
  (void)arg;
  while (1) {
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool connected = usb_serial_jtag_is_connected();
    if (connected != s_usb_connected) {
      s_usb_connected = connected;
      if (s_sock < 0) invalidate_locked(false);
    }
    int n = usb_serial_jtag_read_bytes(buf, sizeof(buf), 0);
    if (n > 0 && connected && s_sock < 0) ingest_locked(buf, (size_t)n);
    xSemaphoreGive(s_lock);
    if (n <= 0) vTaskDelay(1);
  }
}

void transport_ingest_wifi(int sock, const uint8_t *data, size_t len) {
  xSemaphoreTake(s_lock, portMAX_DELAY);
  if (sock == s_sock && sock >= 0) ingest_locked(data, len);
  xSemaphoreGive(s_lock);
}

void transport_set_wifi_client(int sock) {
  uint8_t dump[256];
  xSemaphoreTake(s_lock, portMAX_DELAY);
  if (sock < 0) {
    // Remove anything already in the USB driver's RX ring before returning
    // ownership to USB. Bound the drain even if a host is continuously typing.
    size_t left = TRANSPORT_USB_RX;
    while (left > 0) {
      int n = usb_serial_jtag_read_bytes(dump, left < sizeof(dump) ? left : sizeof(dump), 0);
      if (n <= 0) break;
      left -= (size_t)n;
    }
  }
  s_sock = sock;
  invalidate_locked(false);
  xSemaphoreGive(s_lock);
}

bool transport_wifi_is_active(void) {
  if (s_lock == NULL) return false;
  xSemaphoreTake(s_lock, portMAX_DELAY);
  bool active = s_sock >= 0;
  xSemaphoreGive(s_lock);
  return active;
}

bool transport_bind_session(bool *rx_overflow) {
  if (s_lock == NULL) return false;
  xSemaphoreTake(s_lock, portMAX_DELAY);
  bool changed = s_generation != s_bound;
  s_bound = s_generation;
  *rx_overflow = s_overflow;
  xSemaphoreGive(s_lock);
  return changed;
}

bool transport_session_changed(void) {
  if (s_lock == NULL) return true;
  xSemaphoreTake(s_lock, portMAX_DELAY);
  bool changed = s_generation != s_bound;
  xSemaphoreGive(s_lock);
  return changed;
}

int transport_read(uint8_t *buf, size_t len, uint32_t timeout_ms) {
  TickType_t ticks = pdMS_TO_TICKS(timeout_ms);
  if (s_lock == NULL) {
    if (ticks) vTaskDelay(ticks);
    return 0;
  }
  for (;;) {
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool changed = s_bound != s_generation;
    int n = changed ? 0 : (int)xStreamBufferReceive(s_rx, buf, len, 0);
    xSemaphoreGive(s_lock);
    if (n || changed || ticks == 0) return n;
    xSemaphoreTake(s_ready, ticks);
    ticks = 0;
  }
}

bool transport_rx_pending(void) {
  if (s_lock == NULL) return true;
  xSemaphoreTake(s_lock, portMAX_DELAY);
  bool pending = s_bound != s_generation || xStreamBufferBytesAvailable(s_rx) > 0;
  xSemaphoreGive(s_lock);
  return pending;
}

void transport_write(const void *data, size_t len) {
  if (!data || !len || !s_lock) return;
  const uint8_t *bytes = data;
  size_t offset = 0;
  TickType_t start = xTaskGetTickCount();
  do {
    TickType_t elapsed = xTaskGetTickCount() - start;
    if (elapsed >= WRITE_TICKS || !xSemaphoreTake(s_lock, WRITE_TICKS - elapsed)) return;
    if (s_bound != s_generation) {
      xSemaphoreGive(s_lock);
      return;
    }
    if (s_sock >= 0) {
      // Nonblocking send, including partial-write failure; never redirect to USB.
      wifi_ap_write(s_sock, data, len);
      xSemaphoreGive(s_lock);
      return;
    }
    size_t chunk = len - offset < 512 ? len - offset : 512;
    int n = s_usb_connected ? usb_serial_jtag_write_bytes(bytes + offset, chunk, 0) : 0;
    bool connected = s_usb_connected;
    xSemaphoreGive(s_lock);
    if (!connected) return;
    if (n > 0) offset += (size_t)n;
    else vTaskDelay(1);
  } while (offset < len);
}

void transport_write_str(const char *text) {
  if (text != NULL) transport_write(text, strlen(text));
}

void transport_start(void) {
  REG_SET_BIT(USB_SERIAL_JTAG_CHIP_RST_REG, USB_SERIAL_JTAG_USB_UART_CHIP_RST_DIS);
  s_rx = xStreamBufferCreate(TRANSPORT_RX_BYTES, 1);
  s_ready = xSemaphoreCreateBinary();
  SemaphoreHandle_t lock = xSemaphoreCreateMutex();
  if (!s_rx || !s_ready || !lock) {
    ESP_LOGE(TRANSPORT_TAG, "Failed to allocate host buffers");
    return;
  }
  usb_serial_jtag_driver_config_t usb = {.tx_buffer_size = 4096, .rx_buffer_size = TRANSPORT_USB_RX};
  esp_err_t err = usb_serial_jtag_driver_install(&usb);
  if (err != ESP_OK) {
    ESP_LOGE(TRANSPORT_TAG, "USB serial install failed: %s", esp_err_to_name(err));
    return;
  }
  s_lock = lock;
  if (xTaskCreate(usb_task, "usb_host", 3072, NULL, 4, NULL) != pdPASS) {
    ESP_LOGE(TRANSPORT_TAG, "USB task failed");
    return;
  }
  wifi_ap_start();
  ESP_LOGI(TRANSPORT_TAG, "USB transport ready");
}
