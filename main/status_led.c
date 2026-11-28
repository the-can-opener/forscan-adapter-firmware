#include "status_led.h"

#include "board_pins.h"
#include "wifi_ap.h"

#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LED_TAG "LED"
#define LED_RMT_HZ 10000000

static rmt_channel_handle_t s_rmt;
static rmt_encoder_handle_t s_bytes;
static rmt_encoder_handle_t s_copy;
static volatile int s_link = LED_LINK_IDLE;
static volatile int64_t s_activity_us;

static void write_rgb(uint8_t red, uint8_t green, uint8_t blue) {
  uint8_t grb[3] = {green, red, blue};
  rmt_transmit_config_t tx = {0};
  rmt_symbol_word_t reset = {
      .level0 = 0,
      .duration0 = 500,
      .level1 = 0,
      .duration1 = 500,
  };
  if (s_rmt == NULL) {
    return;
  }
  if (rmt_transmit(s_rmt, s_bytes, grb, sizeof(grb), &tx) != ESP_OK) {
    return;
  }
  rmt_transmit(s_rmt, s_copy, &reset, sizeof(reset), &tx);
  rmt_tx_wait_all_done(s_rmt, pdMS_TO_TICKS(20));
}

static void led_task(void *arg) {
  (void)arg;
  while (1) {
    int64_t now = esp_timer_get_time();
    bool flash_on = ((now / 1000) % 400) < 200;
    int link = s_link;
    if (link == LED_LINK_ERROR) {
      write_rgb(flash_on ? 24 : 0, 0, 0);
    } else if (now - s_activity_us < 120000) {
      if (link == LED_LINK_MS) {
        write_rgb(0, 16, 16);
      } else {
        write_rgb(0, 24, 0);
      }
    } else if (wifi_ap_client_connected() && link == LED_LINK_IDLE) {
      uint32_t phase = (uint32_t)((now / 1000) % 1600);
      uint8_t level = phase < 800 ? (uint8_t)(2 + phase / 80) : (uint8_t)(12 - (phase - 800) / 80);
      write_rgb(0, level, level);
    } else if (link == LED_LINK_HS) {
      write_rgb(0, 8, 0);
    } else if (link == LED_LINK_MS) {
      write_rgb(0, 6, 8);
    } else {
      write_rgb(14, 6, 0);
    }
    vTaskDelay(pdMS_TO_TICKS(40));
  }
}

void status_led_set_link(int link) { s_link = link; }

void status_led_activity(void) { s_activity_us = esp_timer_get_time(); }

void status_led_start(void) {
  rmt_tx_channel_config_t tx_cfg = {
      .gpio_num = BOARD_RGB_LED_GPIO,
      .clk_src = RMT_CLK_SRC_DEFAULT,
      .resolution_hz = LED_RMT_HZ,
      .mem_block_symbols = 64,
      .trans_queue_depth = 4,
  };
  rmt_bytes_encoder_config_t bytes_cfg = {
      .bit0 = {.level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9},
      .bit1 = {.level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3},
      .flags.msb_first = 1,
  };
  rmt_copy_encoder_config_t copy_cfg = {};
  if (rmt_new_tx_channel(&tx_cfg, &s_rmt) != ESP_OK ||
      rmt_new_bytes_encoder(&bytes_cfg, &s_bytes) != ESP_OK ||
      rmt_new_copy_encoder(&copy_cfg, &s_copy) != ESP_OK ||
      rmt_enable(s_rmt) != ESP_OK) {
    ESP_LOGE(LED_TAG, "WS2812 init failed");
    return;
  }
  write_rgb(14, 6, 0);
  if (xTaskCreate(led_task, "status_led", 2048, NULL, 1, NULL) != pdPASS) {
    ESP_LOGE(LED_TAG, "LED task failed");
    return;
  }
  ESP_LOGI(LED_TAG, "WS2812 on GPIO %d", BOARD_RGB_LED_GPIO);
}
