/*
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
  Parallel PWM RC input driver.

  Reads one PWM channel per GPIO pin (traditional 1-wire-per-channel
  receivers) using ChibiOS PAL line events (STM32 EXTI, both edges). Pin
  set is declared in hwdef.dat with the RCIN_PARALLEL extra:

      PA1  RCIN_PARALLEL_1 INPUT PULLDOWN RCIN_PARALLEL
      PA2  RCIN_PARALLEL_2 INPUT PULLDOWN RCIN_PARALLEL
      ...

  hwdef.py emits HAL_PWM_INPUT_CHANNELS and HAL_PWM_INPUT_LINE_<n>.
  When HAL_PWM_INPUT_CHANNELS == 0 the whole thing compiles to nothing.

  Note the tag is RCIN_PARALLEL, not PWM_INPUT, so it does not collide
  with the existing extra_value('PWM', type=int) prefix scan in hwdef.py.
 */
#pragma once

#include "AP_HAL_ChibiOS.h"

#ifndef HAL_PWM_INPUT_CHANNELS
#define HAL_PWM_INPUT_CHANNELS 0
#endif

#ifndef HAL_PWM_INPUT_MAX
#define HAL_PWM_INPUT_MAX 10
#endif

#if HAL_PWM_INPUT_CHANNELS > 0

#include <hal.h>
#include <stdint.h>

class ChibiOS::PWMInput {
public:
    void init();

    // number of channels declared in hwdef.dat
    uint8_t num_channels(void) const { return HAL_PWM_INPUT_CHANNELS; }

    // returns true if at least one channel has produced a fresh, in-range
    // pulse since the last call, and copies the latest widths (us) into
    // periods[0..num_channels()-1]. Silent channels keep their last value.
    bool read(uint16_t *periods);

    // ISR entry point -- must be public so the C callback can reach it
    void handle_edge(uint8_t ch);

private:
    struct channel {
        uint32_t rise_us;        // timestamp of most recent rising edge
        uint32_t last_valid_us;  // timestamp of most recent valid falling edge
        uint16_t pulse_us;       // most recent valid pulse width
        bool updated;            // set on valid falling edge, cleared by read()
    } _channels[HAL_PWM_INPUT_CHANNELS];

    ioline_t _lines[HAL_PWM_INPUT_CHANNELS];

    // per-channel silence timeout -- standard RC failsafe window
    static constexpr uint32_t CHANNEL_TIMEOUT_US = 500000;

    // sanity range for accepted pulse widths (us). Anything outside this
    // is treated as noise and dropped.
    static constexpr uint16_t MIN_PULSE_US = 700;
    static constexpr uint16_t MAX_PULSE_US = 2300;
};

#endif // HAL_PWM_INPUT_CHANNELS > 0
