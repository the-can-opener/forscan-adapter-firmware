#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "board_pins.h"

typedef enum {
  CAN_CH_HS = 0,
  CAN_CH_MS = 1,
  CAN_CH_COUNT = 2,
} can_channel_t;

typedef struct {
  uint32_t id;
  uint8_t len;
  uint8_t ide;
  uint8_t rtr;
  uint8_t data[8];
} can_rx_frame_t;

void can_driver_init(void);

// One controller is active at a time, matching the STN2230. Configuring a
// channel stops the other one. Bitrate changes recreate the TWAI node.
bool can_driver_configure(can_channel_t channel, uint32_t bitrate,
                          bool listen_only);
// Start this controller without stopping the other. An open transmitter at
// the same bitrate is left alone.
bool can_driver_open(can_channel_t channel, uint32_t bitrate);
void can_driver_stop(void);

bool can_driver_transmit(can_channel_t channel, uint32_t id, bool extended,
                         const uint8_t *data, uint8_t len, uint32_t timeout_ms);
bool can_driver_receive(can_channel_t channel, can_rx_frame_t *frame,
                        uint32_t timeout_ms);
void can_driver_flush(can_channel_t channel);
bool can_driver_recover(can_channel_t channel);
bool can_driver_is_open(can_channel_t channel);
bool can_driver_bus_off(can_channel_t channel);
