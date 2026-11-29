#include "can_driver.h"

#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "hal/twai_types.h"

#define CAN_TAG "CAN"
#define CAN_RX_QUEUE_LEN 128
#define CAN_TX_TIMEOUT_MS 200
#define CAN_SAMPLE_POINT 800
#define CAN_TX_RETRIES 3

typedef struct {
  can_channel_t index;
  gpio_num_t tx_gpio;
  gpio_num_t rx_gpio;
  twai_node_handle_t node;
  QueueHandle_t rx_queue;
  uint32_t bitrate;
  bool listen_only;
  bool open;
  // IDF queues frame pointers, not copies. One slot per serialized bus.
  twai_frame_t tx_frame;
  uint8_t tx_data[8];
  bool tx_pending;
  volatile uint32_t tx_success;
  volatile uint32_t tx_failure;
  volatile twai_error_state_t state;
} can_bus_t;

static can_bus_t s_bus[CAN_CH_COUNT];
static SemaphoreHandle_t s_lock;
static bool s_ready;

static bool IRAM_ATTR on_tx_done(twai_node_handle_t handle,
                                 const twai_tx_done_event_data_t *edata,
                                 void *user_ctx) {
  can_bus_t *bus = user_ctx;
  (void)handle;
  if (bus != NULL && edata != NULL) {
    if (edata->is_tx_success) {
      bus->tx_success++;
    } else {
      bus->tx_failure++;
    }
  }
  return false;
}

static bool IRAM_ATTR on_state_change(twai_node_handle_t handle,
                                      const twai_state_change_event_data_t *edata,
                                      void *user_ctx) {
  can_bus_t *bus = user_ctx;
  (void)handle;
  if (bus != NULL && edata != NULL) {
    bus->state = edata->new_sta;
  }
  return false;
}

static bool IRAM_ATTR on_error(twai_node_handle_t handle,
                               const twai_error_event_data_t *edata,
                               void *user_ctx) {
  (void)handle;
  (void)edata;
  (void)user_ctx;
  return false;
}

static bool IRAM_ATTR on_rx_done(twai_node_handle_t handle,
                                 const twai_rx_done_event_data_t *edata,
                                 void *user_ctx) {
  can_bus_t *bus = user_ctx;
  uint8_t data[8] = {0};
  twai_frame_t frame = {
      .buffer = data,
      .buffer_len = sizeof(data),
  };
  BaseType_t woken = pdFALSE;
  (void)edata;

  if (bus == NULL || bus->rx_queue == NULL) {
    return false;
  }
  if (twai_node_receive_from_isr(handle, &frame) != ESP_OK || frame.header.fdf) {
    return false;
  }

  can_rx_frame_t copy = {
      .id = frame.header.id,
      .ide = frame.header.ide ? 1 : 0,
      .rtr = frame.header.rtr ? 1 : 0,
  };
  uint8_t len = frame.header.dlc > 8 ? 8 : (uint8_t)frame.header.dlc;
  if (frame.header.rtr) {
    len = 0;
  }
  copy.len = len;
  if (len > 0) {
    memcpy(copy.data, data, len);
  }
  if (xQueueSendFromISR(bus->rx_queue, &copy, &woken) != pdTRUE) {
    return woken == pdTRUE;
  }
  return woken == pdTRUE;
}

static void stop_bus(can_bus_t *bus) {
  if (bus == NULL || bus->node == NULL) {
    if (bus != NULL) {
      bus->open = false;
    }
    return;
  }
  esp_err_t err = twai_node_disable(bus->node);
  if (err != ESP_OK && bus->state != TWAI_ERROR_BUS_OFF) {
    ESP_LOGW(CAN_TAG, "CAN%u disable: %s", bus->index, esp_err_to_name(err));
  }
  err = twai_node_delete(bus->node);
  if (err != ESP_OK) {
    ESP_LOGW(CAN_TAG, "CAN%u delete: %s", bus->index, esp_err_to_name(err));
  }
  bus->node = NULL;
  bus->open = false;
  bus->tx_pending = false;
  bus->state = TWAI_ERROR_ACTIVE;
}

static bool start_bus(can_bus_t *bus, uint32_t bitrate, bool listen_only) {
  twai_onchip_node_config_t node_config = {
      .io_cfg =
          {
              .tx = bus->tx_gpio,
              .rx = bus->rx_gpio,
              .quanta_clk_out = GPIO_NUM_NC,
              .bus_off_indicator = GPIO_NUM_NC,
          },
      .bit_timing =
          {
              .bitrate = bitrate,
              .sp_permill = CAN_SAMPLE_POINT,
          },
      .data_timing =
          {
              .bitrate = bitrate,
              .sp_permill = CAN_SAMPLE_POINT,
              .ssp_permill = CAN_SAMPLE_POINT,
          },
      .fail_retry_cnt = CAN_TX_RETRIES,
      .tx_queue_depth = 1,
  };
  node_config.flags.enable_listen_only = listen_only ? 1 : 0;

  twai_mask_filter_config_t filter = {
      .id = 0,
      .mask = 0,
  };
  twai_event_callbacks_t callbacks = {
      .on_tx_done = on_tx_done,
      .on_rx_done = on_rx_done,
      .on_error = on_error,
      .on_state_change = on_state_change,
  };

  esp_err_t err = twai_new_node_onchip(&node_config, &bus->node);
  if (err != ESP_OK) {
    ESP_LOGE(CAN_TAG, "CAN%u create failed at %lu bit/s: %s", bus->index,
             (unsigned long)bitrate, esp_err_to_name(err));
    bus->node = NULL;
    return false;
  }
  err = twai_node_config_mask_filter(bus->node, 0, &filter);
  if (err != ESP_OK) {
    twai_node_delete(bus->node);
    bus->node = NULL;
    return false;
  }
  err = twai_node_register_event_callbacks(bus->node, &callbacks, bus);
  if (err != ESP_OK) {
    twai_node_delete(bus->node);
    bus->node = NULL;
    return false;
  }
  err = twai_node_enable(bus->node);
  if (err != ESP_OK) {
    twai_node_delete(bus->node);
    bus->node = NULL;
    return false;
  }

  bus->bitrate = bitrate;
  bus->listen_only = listen_only;
  bus->open = true;
  bus->state = TWAI_ERROR_ACTIVE;
  bus->tx_success = 0;
  bus->tx_failure = 0;
  xQueueReset(bus->rx_queue);
  ESP_LOGI(CAN_TAG, "CAN%u %s on TX %d RX %d at %lu bit/s", bus->index,
           listen_only ? "listen-only" : "open", bus->tx_gpio, bus->rx_gpio,
           (unsigned long)bitrate);
  return true;
}

void can_driver_init(void) {
  if (s_ready) {
    return;
  }
  gpio_config_t stb = {
      .pin_bit_mask = 1ULL << BOARD_CAN_STB_GPIO,
      .mode = GPIO_MODE_OUTPUT,
  };
  ESP_ERROR_CHECK(gpio_config(&stb));
  // TCAN3414 STB high is low-power standby. Drive it active for both buses.
  gpio_set_level(BOARD_CAN_STB_GPIO, 0);

  s_bus[CAN_CH_HS].index = CAN_CH_HS;
  s_bus[CAN_CH_HS].tx_gpio = BOARD_CAN0_TX_GPIO;
  s_bus[CAN_CH_HS].rx_gpio = BOARD_CAN0_RX_GPIO;
  s_bus[CAN_CH_MS].index = CAN_CH_MS;
  s_bus[CAN_CH_MS].tx_gpio = BOARD_CAN1_TX_GPIO;
  s_bus[CAN_CH_MS].rx_gpio = BOARD_CAN1_RX_GPIO;

  s_lock = xSemaphoreCreateMutex();
  for (int i = 0; i < CAN_CH_COUNT; i++) {
    s_bus[i].rx_queue = xQueueCreate(CAN_RX_QUEUE_LEN, sizeof(can_rx_frame_t));
    if (s_bus[i].rx_queue == NULL || s_lock == NULL) {
      ESP_LOGE(CAN_TAG, "Failed to allocate CAN queues");
      return;
    }
  }
  s_ready = true;
  ESP_LOGI(CAN_TAG, "Transceivers enabled (STB GPIO %d low)", BOARD_CAN_STB_GPIO);
}

bool can_driver_configure(can_channel_t channel, uint32_t bitrate,
                          bool listen_only) {
  if (!s_ready || channel >= CAN_CH_COUNT || bitrate < 10000 ||
      bitrate > 5000000) {
    return false;
  }
  xSemaphoreTake(s_lock, portMAX_DELAY);
  can_bus_t *bus = &s_bus[channel];
  if (bus->open && bus->bitrate == bitrate && bus->listen_only == listen_only &&
      bus->state != TWAI_ERROR_BUS_OFF) {
    xSemaphoreGive(s_lock);
    return true;
  }
  for (int i = 0; i < CAN_CH_COUNT; i++) {
    if (i != (int)channel) {
      stop_bus(&s_bus[i]);
    }
  }
  stop_bus(bus);
  bool ok = start_bus(bus, bitrate, listen_only);
  xSemaphoreGive(s_lock);
  return ok;
}

bool can_driver_open(can_channel_t channel, uint32_t bitrate) {
  if (!s_ready || channel >= CAN_CH_COUNT || bitrate < 10000 ||
      bitrate > 5000000) {
    return false;
  }
  xSemaphoreTake(s_lock, portMAX_DELAY);
  can_bus_t *bus = &s_bus[channel];
  if (bus->open && bus->node != NULL && !bus->listen_only &&
      bus->bitrate == bitrate && bus->state != TWAI_ERROR_BUS_OFF) {
    xSemaphoreGive(s_lock);
    return true;
  }
  if (bus->open && bus->node != NULL && !bus->listen_only &&
      bus->bitrate == bitrate && bus->state == TWAI_ERROR_BUS_OFF) {
    esp_err_t err = twai_node_recover(bus->node);
    bus->state = TWAI_ERROR_ACTIVE;
    xSemaphoreGive(s_lock);
    return err == ESP_OK;
  }
  stop_bus(bus);
  bool ok = start_bus(bus, bitrate, false);
  xSemaphoreGive(s_lock);
  return ok;
}

void can_driver_stop(void) {
  if (!s_ready) {
    return;
  }
  xSemaphoreTake(s_lock, portMAX_DELAY);
  for (int i = 0; i < CAN_CH_COUNT; i++) {
    stop_bus(&s_bus[i]);
  }
  xSemaphoreGive(s_lock);
}

bool can_driver_transmit(can_channel_t channel, uint32_t id, bool extended,
                         const uint8_t *data, uint8_t len, uint32_t timeout_ms) {
  if (!s_ready || channel >= CAN_CH_COUNT || len > 8) {
    return false;
  }
  xSemaphoreTake(s_lock, portMAX_DELAY);
  can_bus_t *bus = &s_bus[channel];
  if (!bus->open || bus->node == NULL || bus->listen_only) {
    xSemaphoreGive(s_lock);
    return false;
  }
  uint32_t wait = timeout_ms == 0 ? CAN_TX_TIMEOUT_MS : timeout_ms;
  if (bus->state == TWAI_ERROR_BUS_OFF) {
    twai_node_recover(bus->node);
    xSemaphoreGive(s_lock);
    return false;
  }
  if (bus->tx_pending &&
      twai_node_transmit_wait_all_done(bus->node, wait) != ESP_OK) {
    xSemaphoreGive(s_lock);
    return false;
  }
  bus->tx_pending = false;

  // The driver retains this pointer until the TX-done ISR, including after a
  // wait timeout, so it cannot refer to this function's stack.
  memset(bus->tx_data, 0, sizeof(bus->tx_data));
  if (len > 0 && data != NULL) {
    memcpy(bus->tx_data, data, len);
  }
  bus->tx_frame = (twai_frame_t){
      .header =
          {
              .id = id & (extended ? TWAI_EXT_ID_MASK : TWAI_STD_ID_MASK),
              .dlc = len,
              .ide = extended ? 1 : 0,
          },
      .buffer = bus->tx_data,
      .buffer_len = len,
  };
  uint32_t failures = bus->tx_failure;
  uint32_t successes = bus->tx_success;
  esp_err_t err = twai_node_transmit(bus->node, &bus->tx_frame, wait);
  if (err == ESP_OK) {
    bus->tx_pending = true;
    err = twai_node_transmit_wait_all_done(bus->node, wait);
    if (err == ESP_OK) {
      bus->tx_pending = false;
    }
  }
  bool ok = err == ESP_OK && bus->tx_failure == failures &&
            bus->tx_success != successes;
  if (!ok && bus->state == TWAI_ERROR_BUS_OFF) {
    twai_node_recover(bus->node);
  }
  xSemaphoreGive(s_lock);
  return ok;
}

bool can_driver_receive(can_channel_t channel, can_rx_frame_t *frame,
                        uint32_t timeout_ms) {
  if (!s_ready || channel >= CAN_CH_COUNT || frame == NULL ||
      s_bus[channel].rx_queue == NULL) {
    return false;
  }
  TickType_t ticks = timeout_ms == 0 ? 0 : pdMS_TO_TICKS(timeout_ms);
  if (timeout_ms > 0 && ticks == 0) {
    ticks = 1;
  }
  return xQueueReceive(s_bus[channel].rx_queue, frame, ticks) == pdTRUE;
}

void can_driver_flush(can_channel_t channel) {
  if (!s_ready || channel >= CAN_CH_COUNT || s_bus[channel].rx_queue == NULL) {
    return;
  }
  xQueueReset(s_bus[channel].rx_queue);
}

bool can_driver_recover(can_channel_t channel) {
  if (!s_ready || channel >= CAN_CH_COUNT || s_bus[channel].node == NULL) {
    return false;
  }
  xSemaphoreTake(s_lock, portMAX_DELAY);
  esp_err_t err = twai_node_recover(s_bus[channel].node);
  s_bus[channel].state = TWAI_ERROR_ACTIVE;
  xSemaphoreGive(s_lock);
  return err == ESP_OK;
}

bool can_driver_is_open(can_channel_t channel) {
  return s_ready && channel < CAN_CH_COUNT && s_bus[channel].open;
}

bool can_driver_bus_off(can_channel_t channel) {
  return s_ready && channel < CAN_CH_COUNT &&
         s_bus[channel].state == TWAI_ERROR_BUS_OFF;
}
