// Host regression test for the production Hyundai CAN-FD hooks.
#include <assert.h>
#include <stdbool.h>
#include <string.h>
#include "fake_stm.h"
#include "can.h"
bool safety_tx_buffered_for_fwd = false;
#include "faults.h"
#include "safety.h"

int main(void) {
  hyundai_longitudinal = true;
  controls_allowed = true;
  for (int button = HYUNDAI_BTN_RESUME; button <= HYUNDAI_BTN_SET; ++button) {
    heartbeat_engaged_mismatches = 2U;
    hyundai_common_cruise_buttons_check(button, false);
    hyundai_common_cruise_buttons_check(button, false);
    assert(heartbeat_engaged_mismatches == 2U);
    hyundai_common_cruise_buttons_check(0, false);
    assert(controls_allowed && heartbeat_engaged_mismatches == 0U);
    heartbeat_engaged_mismatches = 1U;
    hyundai_common_cruise_buttons_check(0, false);
    assert(heartbeat_engaged_mismatches == 1U);
  }
  hyundai_common_cruise_buttons_check(HYUNDAI_BTN_CANCEL, false);
  assert(!controls_allowed);
  hyundai_longitudinal = false;
  cruise_engaged_prev = false;
  controls_allowed = true;
  heartbeat_engaged_mismatches = 2U;
  hyundai_common_cruise_state_check(true);
  assert(heartbeat_engaged_mismatches == 0U);
  heartbeat_engaged_mismatches = 2U;
  hyundai_common_cruise_state_check(true);
  assert(heartbeat_engaged_mismatches == 2U);
  hyundai_common_cruise_state_check(false);
  assert(!controls_allowed);

  CANPacket_t pkt = {0};
  for (int i = 0; i < 4096; ++i) {
    pkt.data[16] = i & 255;
    pkt.data[17] = ((i >> 8) & 7) | 8 | ((i & 15) << 4);
    pkt.data[18] = i >> 4;
    assert(hyundai_canfd_accel_raw(&pkt) == (i & 2047) - 1023);
    assert(hyundai_canfd_accel_val(&pkt) == i - 1023);
  }
  return 0;
}
