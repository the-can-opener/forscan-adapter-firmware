#include "can_driver.h"
#include "nvs_flash.h"
#include "status_led.h"
#include "stn_commands.h"
#include "stn_filter.h"
#include "stn_state.h"
#include "transport.h"
#include "vbat_adc.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void app_main(void) {
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);

  status_led_start();
  vbat_adc_init();
  can_driver_init();
  stn_state_init();
  stn_filter_reset();
  transport_start();
  stn_engine_start();
}
