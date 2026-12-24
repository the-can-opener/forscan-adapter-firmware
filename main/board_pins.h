#pragma once

#include "driver/gpio.h"

// CANOpener OBD SE, hardware revision v0.3 / v0.4. CAN 1 (schematic CAN_0) is
// the OBD-II HS-CAN pair on pins 6 and 14. CAN 2 (schematic CAN_1) is the
// MS-CAN pair on pins 3 and 11. RX/TX names are from the microcontroller side.
// VBAT_ADC (GPIO 6, ADC1_CH5) is populated on v0.4Rev.A and later.

#define BOARD_CAN0_TX_GPIO GPIO_NUM_1
#define BOARD_CAN0_RX_GPIO GPIO_NUM_0
#define BOARD_CAN1_TX_GPIO GPIO_NUM_8
#define BOARD_CAN1_RX_GPIO GPIO_NUM_7
#define BOARD_CAN_STB_GPIO GPIO_NUM_3
#define BOARD_RGB_LED_GPIO GPIO_NUM_2
#define BOARD_VBAT_ADC_GPIO GPIO_NUM_6
#define BOARD_BOOT_GPIO GPIO_NUM_28

#define BOARD_CAN0_BITRATE 500000
#define BOARD_CAN1_BITRATE 125000
