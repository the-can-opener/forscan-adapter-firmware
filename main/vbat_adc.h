#pragma once

#include <stdbool.h>

// CANOpener SE v0.4Rev.A battery-voltage sense divider (after D3/D4 OR-ing
// diodes, measuring VDC on GPIO6 / ADC1_CH5):
//
//   VDC -- R14 (150k) -- VBAT_ADC -- R15 (10k) -- GND
//                           |
//                        C18 (100nF)
//                           |
//                          GND
//
// Baseline curve from datasheets:
//   pin_mv   = ESP32-C5 curve-fitting calibrated ADC millivolts (6 dB atten)
//   vdc_mv   = pin_mv * (Rtop + Rbot) / Rbot
//   input_mv = vdc_mv + VBAT_DIODE_VF_MV
//   reported = (input_mv * VBAT_CURVE_GAIN_PPM) / 1000000 + VBAT_CURVE_OFFSET_MV
//
// Tune VBAT_DIODE_VF_MV, VBAT_CURVE_GAIN_PPM, and VBAT_CURVE_OFFSET_MV below
// against a known bench supply when calibrating a board revision.

#ifndef VBAT_DIVIDER_RTOP_OHM
#define VBAT_DIVIDER_RTOP_OHM 150000
#endif

#ifndef VBAT_DIVIDER_RBOT_OHM
#define VBAT_DIVIDER_RBOT_OHM 10000
#endif

// PMEG6030EP typical Vf at 25 C: 290 mV @ 0.1 A, 340 mV @ 0.5 A.
#ifndef VBAT_DIODE_VF_MV
#define VBAT_DIODE_VF_MV 290
#endif

// Compile-time board curve trim: parts-per-million gain and millivolt offset.
#ifndef VBAT_CURVE_GAIN_PPM
#define VBAT_CURVE_GAIN_PPM 1000000
#endif

#ifndef VBAT_CURVE_OFFSET_MV
#define VBAT_CURVE_OFFSET_MV 0
#endif

#ifndef VBAT_ADC_SAMPLES
#define VBAT_ADC_SAMPLES 16
#endif

void vbat_adc_init(void);
bool vbat_adc_present(void);
bool vbat_adc_read_mv(int *out_mv);
