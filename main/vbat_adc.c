#include "vbat_adc.h"

#include <stdint.h>

#include "board_pins.h"
#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *VBAT_TAG = "vbat_adc";

// 6 dB attenuation covers 0..1900 mV (0..30.4 V on VDC with the 16:1 divider),
// matching the 24 V board rating and SMAJ30A TVS region with +/-12 mV error.
#define VBAT_ADC_ATTEN ADC_ATTEN_DB_6

// Fallback nominal full-scale voltage for 6 dB atten (Vref=1100 mV, k=0.50)
// if eFuse curve-fitting calibration is unavailable on an engineering chip.
#define VBAT_ADC_FALLBACK_FS_MV 2200
#define VBAT_ADC_RAW_MAX 4095

// C18 (100 nF) with R14 || R15 (~9.4 kOhm) has tau ~ 0.94 ms; 20 ms gives >20
// time constants for full settling after changing internal pulls.
#define VBAT_PROBE_SETTLE_MS 20

// Presence detection bounds (calibrated pin millivolts at ADC_ATTEN_DB_6):
//   - Powered VDC (4.3..30 V) puts no-pull pin voltage in ~269..1875 mV.
//   - With Rth ~ 9.4 kOhm and Rpu/Rpd ~ 45 kOhm, pull-down keeps the pin well
//     above 0 mV (>= 120 mV even at weak USB) and (Vpu - Vpd) is ~570 mV
//     (bounded well inside 150..1200 mV across pull tolerances and 4.3..30 V).
//   - A floating v0.3 pin collapses near 0 mV under pull-down and saturates near
//     full scale under pull-up (Vpu - Vpd > 1700 mV).
#define VBAT_PROBE_FLOAT_MIN_MV 200
#define VBAT_PROBE_FLOAT_MAX_MV 2000
#define VBAT_PROBE_PD_MIN_MV 120
#define VBAT_PROBE_DELTA_MIN_MV 150
#define VBAT_PROBE_DELTA_MAX_MV 1200

static adc_oneshot_unit_handle_t s_adc_handle;
static adc_cali_handle_t s_cali_handle;
static adc_channel_t s_channel;
static bool s_present;

static bool adc_raw_to_mv(int raw, int *out_mv) {
  if (s_cali_handle != NULL) {
    return adc_cali_raw_to_voltage(s_cali_handle, raw, out_mv) == ESP_OK;
  }
  *out_mv = (int)(((int64_t)raw * VBAT_ADC_FALLBACK_FS_MV +
                   VBAT_ADC_RAW_MAX / 2) /
                  VBAT_ADC_RAW_MAX);
  return true;
}

static bool sample_pin_mv_sum(int samples, int64_t *out_sum_mv) {
  int64_t sum = 0;
  for (int i = 0; i < samples; i++) {
    int raw = 0;
    int mv = 0;
    if (adc_oneshot_read(s_adc_handle, s_channel, &raw) != ESP_OK) {
      return false;
    }
    if (!adc_raw_to_mv(raw, &mv)) {
      return false;
    }
    sum += mv;
  }
  *out_sum_mv = sum;
  return true;
}

static bool sample_pin_mv_avg(int samples, int *out_mv) {
  int64_t sum = 0;
  if (!sample_pin_mv_sum(samples, &sum)) {
    return false;
  }
  *out_mv = (int)((sum + samples / 2) / samples);
  return true;
}

static int apply_voltage_curve_from_sum(int64_t sum_pin_mv, int samples) {
  if (sum_pin_mv <= 0 || samples <= 0) {
    return 0;
  }
  int64_t denom = (int64_t)samples * (int64_t)VBAT_DIVIDER_RBOT_OHM;
  int64_t vdc_mv =
      (sum_pin_mv * ((int64_t)VBAT_DIVIDER_RTOP_OHM + VBAT_DIVIDER_RBOT_OHM) +
       denom / 2) /
      denom;
  int64_t input_mv = vdc_mv + VBAT_DIODE_VF_MV;
  int64_t scaled = input_mv * (int64_t)VBAT_CURVE_GAIN_PPM;
  int64_t reported = (scaled >= 0 ? (scaled + 500000) / 1000000
                                  : (scaled - 500000) / 1000000) +
                     VBAT_CURVE_OFFSET_MV;
  if (reported < 0) {
    return 0;
  }
  if (reported > 65535) {
    return 65535;
  }
  return (int)reported;
}

static void teardown_adc(void) {
  if (s_cali_handle != NULL) {
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_delete_scheme_curve_fitting(s_cali_handle);
#endif
    s_cali_handle = NULL;
  }
  if (s_adc_handle != NULL) {
    adc_oneshot_del_unit(s_adc_handle);
    s_adc_handle = NULL;
  }
}

static bool probe_divider_present(void) {
  int v_pd = 0;
  int v_pu = 0;
  int v_float = 0;
  bool ok = true;

  gpio_set_pull_mode(BOARD_VBAT_ADC_GPIO, GPIO_PULLDOWN_ONLY);
  vTaskDelay(pdMS_TO_TICKS(VBAT_PROBE_SETTLE_MS));
  ok = sample_pin_mv_avg(VBAT_ADC_SAMPLES, &v_pd);

  if (ok) {
    gpio_set_pull_mode(BOARD_VBAT_ADC_GPIO, GPIO_PULLUP_ONLY);
    vTaskDelay(pdMS_TO_TICKS(VBAT_PROBE_SETTLE_MS));
    ok = sample_pin_mv_avg(VBAT_ADC_SAMPLES, &v_pu);
  }

  gpio_set_pull_mode(BOARD_VBAT_ADC_GPIO, GPIO_FLOATING);
  vTaskDelay(pdMS_TO_TICKS(VBAT_PROBE_SETTLE_MS));
  if (ok) {
    ok = sample_pin_mv_avg(VBAT_ADC_SAMPLES, &v_float);
  }

  if (!ok) {
    ESP_LOGW(VBAT_TAG, "GPIO%d ADC probe read failed; using stored voltage fallback",
             (int)BOARD_VBAT_ADC_GPIO);
    return false;
  }

  int delta = v_pu - v_pd;
  bool detected = (v_float >= VBAT_PROBE_FLOAT_MIN_MV &&
                   v_float <= VBAT_PROBE_FLOAT_MAX_MV &&
                   v_pd >= VBAT_PROBE_PD_MIN_MV &&
                   delta >= VBAT_PROBE_DELTA_MIN_MV &&
                   delta <= VBAT_PROBE_DELTA_MAX_MV);

  ESP_LOGI(VBAT_TAG,
           "GPIO%d probe: float=%dmV pd=%dmV pu=%dmV delta=%dmV -> %s",
           (int)BOARD_VBAT_ADC_GPIO, v_float, v_pd, v_pu, delta,
           detected ? "ADC divider present" : "no ADC (stored voltage fallback)");
  return detected;
}

void vbat_adc_init(void) {
  adc_unit_t unit = ADC_UNIT_1;
  esp_err_t err =
      adc_oneshot_io_to_channel(BOARD_VBAT_ADC_GPIO, &unit, &s_channel);
  if (err != ESP_OK) {
    ESP_LOGW(VBAT_TAG, "GPIO%d is not an ADC pin (%s); using stored voltage fallback",
             (int)BOARD_VBAT_ADC_GPIO, esp_err_to_name(err));
    s_present = false;
    return;
  }

  adc_oneshot_unit_init_cfg_t unit_cfg = {
      .unit_id = unit,
      .ulp_mode = ADC_ULP_MODE_DISABLE,
  };
  err = adc_oneshot_new_unit(&unit_cfg, &s_adc_handle);
  if (err != ESP_OK) {
    ESP_LOGW(VBAT_TAG, "ADC unit init failed (%s); using stored voltage fallback",
             esp_err_to_name(err));
    s_present = false;
    return;
  }

  adc_oneshot_chan_cfg_t chan_cfg = {
      .atten = VBAT_ADC_ATTEN,
      .bitwidth = ADC_BITWIDTH_DEFAULT,
  };
  err = adc_oneshot_config_channel(s_adc_handle, s_channel, &chan_cfg);
  if (err != ESP_OK) {
    ESP_LOGW(VBAT_TAG, "ADC channel config failed (%s); using stored voltage fallback",
             esp_err_to_name(err));
    teardown_adc();
    s_present = false;
    return;
  }

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
  adc_cali_curve_fitting_config_t cali_cfg = {
      .unit_id = unit,
      .chan = s_channel,
      .atten = VBAT_ADC_ATTEN,
      .bitwidth = ADC_BITWIDTH_DEFAULT,
  };
  err = adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali_handle);
  if (err != ESP_OK) {
    ESP_LOGW(VBAT_TAG,
             "ADC curve-fitting calibration unavailable (%s); using nominal",
             esp_err_to_name(err));
    s_cali_handle = NULL;
  }
#endif

  s_present = probe_divider_present();
  if (!s_present) {
    teardown_adc();
    return;
  }

  int boot_mv = 0;
  if (vbat_adc_read_mv(&boot_mv)) {
    ESP_LOGI(VBAT_TAG, "VBAT ADC active on GPIO%d (ADC1_CH%d), initial %d.%02dV",
             (int)BOARD_VBAT_ADC_GPIO, (int)s_channel, boot_mv / 1000,
             (boot_mv % 1000) / 10);
  }
}

bool vbat_adc_present(void) { return s_present; }

bool vbat_adc_read_mv(int *out_mv) {
  if (!s_present || s_adc_handle == NULL || out_mv == NULL) {
    return false;
  }
  int64_t sum_pin_mv = 0;
  if (!sample_pin_mv_sum(VBAT_ADC_SAMPLES, &sum_pin_mv)) {
    return false;
  }
  *out_mv = apply_voltage_curve_from_sum(sum_pin_mv, VBAT_ADC_SAMPLES);
  return true;
}
