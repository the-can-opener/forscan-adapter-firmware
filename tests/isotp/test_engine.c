// From repository root: cc -std=c11 -Wall -Wextra -Werror -Itests/isotp/mocks -Imain main/isotp_engine.c tests/isotp/test_engine.c -o /tmp/isotp-test && /tmp/isotp-test
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "isotp_engine.h"
#include "stn_filter.h"

#define CAP 720
static stn_state_t state;
static isotp_opts_t opts;
static isotp_result_t result;
static can_rx_frame_t rx[CAP], tx[CAP];
static int64_t now, stamp[CAP];
static int after_tx[CAP], queued, consumed, sent, fail_tx;
static uint8_t payload[4097];

stn_state_t *stn_state(void) { return &state; }
int64_t esp_timer_get_time(void) { return now; }
void esp_rom_delay_us(uint32_t us) { now += us; }
// Wake at the earliest tick boundary rather than rounding delay up.
void vTaskDelay(TickType_t ticks) { now += ticks ? (ticks - 1) * 10000 : 0; }
bool can_driver_configure(can_channel_t ch, uint32_t bitrate, bool listen) {
  (void)ch; (void)bitrate; (void)listen; return true;
}
bool can_driver_bus_off(can_channel_t ch) { (void)ch; return false; }
void can_driver_flush(can_channel_t ch) { (void)ch; }
bool can_driver_transmit(can_channel_t ch, uint32_t id, bool ext,
                         const uint8_t *data, uint8_t len, uint32_t timeout) {
  (void)ch; (void)timeout;
  assert(sent < CAP && len <= 8);
  tx[sent] = (can_rx_frame_t){.id = id, .ide = ext, .len = len};
  memcpy(tx[sent].data, data, len);
  stamp[sent++] = now;
  return sent != fail_tx;
}
bool can_driver_receive(can_channel_t ch, can_rx_frame_t *out, uint32_t ms) {
  (void)ch;
  if (consumed < queued) {
    // Assert the sender waits for each CTS at exactly the scripted boundary.
    assert(after_tx[consumed] == sent);
    *out = rx[consumed++];
    return true;
  }
  now += ms * 1000;
  return false;
}
bool stn_filter_allows(uint32_t id, bool ext, const uint8_t *data, uint8_t len) {
  (void)id; (void)ext; (void)data; (void)len; return true;
}
bool stn_filter_wants_fc(uint32_t id, bool ext, const uint8_t *data, uint8_t len) {
  (void)id; (void)ext; (void)data; (void)len; return state.can_flow_control;
}
static void reset(void) {
  now = queued = consumed = sent = fail_tx = 0;
  state = (stn_state_t){.can_auto_format = true, .can_flow_control = true,
                        .fc_timeout_ms = 25, .cf_timeout_ms = 50};
  opts = (isotp_opts_t){.can_id = 0x7E0, .timeout_ms = 30, .max_responses = 1};
}
static void enqueue(int n, can_rx_frame_t f) {
  assert(queued < CAP);
  after_tx[queued] = n;
  rx[queued++] = f;
}
static void run(unsigned len, isotp_status_t expected) {
  isotp_exchange(payload, len, &opts, &result, NULL);
  assert(result.status == expected);
}
static void boundaries(unsigned len, int ea) {
  reset();
  opts.has_ext_addr = ea;
  opts.ext_addr = 0xA5;
  can_rx_frame_t fc = {.id = 0x7E8, .len = ea + 3};
  if (ea) fc.data[0] = opts.ext_addr;
  fc.data[ea] = 0x30;
  enqueue(1, fc);
  run(len, ISOTP_NO_DATA); // successful send, no scripted diagnostic response
  const uint8_t ff12[] = {0x1F, 0xFF}, ff32[] = {0x10, 0, 0, 0, 0x10, 0};
  size_t header = len == 4096 ? sizeof(ff32) : sizeof(ff12);
  assert(memcmp(tx[0].data + ea, len == 4096 ? ff32 : ff12, header) == 0);
  unsigned got = 8 - ea - header;
  assert(memcmp(tx[0].data + ea + header, payload, got) == 0);
  for (int i = 1; i < sent; i++) {
    unsigned chunk = 7U - ea;
    if (chunk > len - got) chunk = len - got;
    assert(chunk && (!ea || tx[i].data[0] == opts.ext_addr));
    assert(tx[i].data[ea] == (0x20 | (i & 15)));
    assert(memcmp(tx[i].data + ea + 1, payload + got, chunk) == 0);
    got += chunk;
  }
  assert(got == len);
  // Feed independently checked wire frames back into production reassembly.
  int count = sent;
  reset(); opts.has_ext_addr = ea; opts.ext_addr = 0xA5;
  for (int i = 0; i < count; i++) {
    can_rx_frame_t f = tx[i]; f.id = 0x7E8;
    enqueue(i ? 2 : 1, f);
  }
  run(1, ISOTP_OK);
  assert(consumed == count && sent == 2 && now == 0);
  assert(result.msg_count == 1 && result.msgs[0].len == len);
  assert(memcmp(result.msgs[0].data, payload, len) == 0);
}
static void blocks(void) {
  can_rx_frame_t fc = {.id = 0x7E8, .len = 3, .data = {0x30, 2, 0xF9}};
  reset(); state.stmin_adjust_us = 350;
  enqueue(1, fc);
  fc.data[0] = 0x31; enqueue(3, fc);
  fc.data[0] = 0x30; fc.data[1] = 1; fc.data[2] = 12; enqueue(3, fc);
  fc.data[1] = 0; fc.data[2] = 0xFA; enqueue(4, fc);
  run(41, ISOTP_NO_DATA);
  assert(sent == 6 && consumed == 4);
  assert(stamp[2] - stamp[1] >= 1250 && stamp[2] - stamp[1] < 2250);
  assert(stamp[3] - stamp[2] >= 12350 && stamp[3] - stamp[2] < 22350);
  assert(stamp[5] - stamp[4] >= 127350);
  reset(); fc.data[1] = 1; enqueue(1, fc);
  run(30, ISOTP_DATA_ERROR); assert(sent == 2); // missing second CTS
  reset(); fc.data[0] = 0x32; enqueue(1, fc);
  run(30, ISOTP_DATA_ERROR); assert(sent == 1);
  reset(); fc.data[0] = 0x30; fc.len = 2; enqueue(1, fc);
  run(30, ISOTP_DATA_ERROR); assert(sent == 1);
  reset(); fc.len = 3; fc.data[0] = 0x31;
  for (int i = 0; i < 9; i++) enqueue(1, fc);
  run(30, ISOTP_DATA_ERROR); assert(sent == 1);
}
static void functional(bool ext, bool explicit_pair) {
  reset();
  uint32_t source = ext ? 0x18DAF11D : 0x7ED;
  uint32_t physical = ext ? 0x18DA1DF1 : 0x7E5;
  opts.can_id = ext ? 0x18DB33F1 : 0x7DF; opts.extended = ext;
  if (explicit_pair) {
    source = ext ? 0x18ABCDEF : 0x605; physical = ext ? 0x18ABCD12 : 0x601;
    state.fc_pairs[0] = (stn_fc_pair_t){.used = true, .extended = ext,
                                        .rx_id = source, .tx_id = physical};
  }
  enqueue(1, (can_rx_frame_t){.ide = ext, .id = source, .len = 8, .data = {0x10, 8}});
  enqueue(2, (can_rx_frame_t){.ide = ext, .id = source, .len = 3, .data = {0x21, 1, 2}});
  run(1, ISOTP_OK);
  assert(sent == 2 && tx[1].id == physical && tx[1].ide == ext && tx[1].data[0] == 0x30);
  assert(result.msgs[0].id == source && result.msgs[0].data[7] == 2);
  run(8, ISOTP_DATA_ERROR); assert(sent == 2); // no functional multi-frame TX
}
static bool interrupted(void) { return true; }

static void scheduling(void) {
  reset();
  can_rx_frame_t cts = {.id = 0x7E8, .len = 3, .data = {0x30, 1, 0xF1}};
  enqueue(1, cts);
  enqueue(2, cts);
  enqueue(3, (can_rx_frame_t){.id = 0x7E8, .len = 2, .data = {1, 0x51}});
  run(20, ISOTP_OK);  // exactly two one-CF blocks; no third CTS required
  assert(stamp[1] == 0 && stamp[2] == 100 && result.msg_count == 1);
  reset(); isotp_exchange(payload, 20, &opts, &result, interrupted);
  assert(sent == 1 && result.status == ISOTP_STOPPED);
}

static void invalid(void) {
  can_rx_frame_t ff = {.id = 0x7E8, .len = 8, .data = {0x10, 9}};
  reset(); enqueue(1, ff); run(1, ISOTP_DATA_ERROR); assert(!result.msg_count);
  reset(); enqueue(1, ff);
  enqueue(2, (can_rx_frame_t){.id = 0x7E8, .len = 8, .data = {0x22}});
  run(1, ISOTP_DATA_ERROR); assert(!result.msg_count);
  reset(); fail_tx = 2; enqueue(1, ff); run(1, ISOTP_BUS_BUSY);
  reset(); ff.data[1] = 0; ff.data[4] = 0x10; ff.data[5] = 1;
  enqueue(1, ff); run(1, ISOTP_DATA_ERROR); assert(sent == 1 && !result.msg_count);
  reset(); ff.data[4] = 0; enqueue(1, ff); run(1, ISOTP_DATA_ERROR); assert(sent == 1);
  reset(); run(4097, ISOTP_DATA_ERROR); assert(sent == 0);
  reset(); enqueue(1, (can_rx_frame_t){.id = 0x7E8, .len = 4, .data = {3, 0x7F, 1, 0x78}});
  run(1, ISOTP_NO_DATA); assert(!result.msg_count && result.raw_count == 1);
}
int main(void) {
  for (unsigned i = 0; i < sizeof(payload); i++) payload[i] = (uint8_t)(i ^ (i >> 8));
  for (int ea = 0; ea <= 1; ea++) {
    boundaries(4095, ea); boundaries(4096, ea);
    functional(ea, false); functional(ea, true);
  }
  blocks(); scheduling(); invalid();
  puts("ISO-TP engine host tests passed");
}
