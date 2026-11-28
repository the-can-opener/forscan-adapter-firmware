#pragma once

void status_led_start(void);
void status_led_set_link(int link);
void status_led_activity(void);

#define LED_LINK_IDLE 0
#define LED_LINK_HS 1
#define LED_LINK_MS 2
#define LED_LINK_ERROR 3
