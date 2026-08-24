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

#include "PWMInput.h"

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS && HAL_PWM_INPUT_CHANNELS > 0

#include <AP_HAL/AP_HAL.h>

using namespace ChibiOS;

// static line table -- one entry per declared channel, order matches
// HAL_PWM_INPUT_LINE_N. Kept in sync with _lines[] via init().
static const ioline_t pwm_input_line_table[HAL_PWM_INPUT_CHANNELS] = {
    HAL_PWM_INPUT_LINE_0,
#if HAL_PWM_INPUT_CHANNELS > 1
    HAL_PWM_INPUT_LINE_1,
#endif
#if HAL_PWM_INPUT_CHANNELS > 2
    HAL_PWM_INPUT_LINE_2,
#endif
#if HAL_PWM_INPUT_CHANNELS > 3
    HAL_PWM_INPUT_LINE_3,
#endif
#if HAL_PWM_INPUT_CHANNELS > 4
    HAL_PWM_INPUT_LINE_4,
#endif
#if HAL_PWM_INPUT_CHANNELS > 5
    HAL_PWM_INPUT_LINE_5,
#endif
#if HAL_PWM_INPUT_CHANNELS > 6
    HAL_PWM_INPUT_LINE_6,
#endif
#if HAL_PWM_INPUT_CHANNELS > 7
    HAL_PWM_INPUT_LINE_7,
#endif
#if HAL_PWM_INPUT_CHANNELS > 8
    HAL_PWM_INPUT_LINE_8,
#endif
#if HAL_PWM_INPUT_CHANNELS > 9
    HAL_PWM_INPUT_LINE_9,
#endif
};

// PAL callbacks fire in ISR context; a raw pointer to the singleton is
// the cheapest way to route them back into C++.
static PWMInput *pwm_input_singleton;

static void pwm_input_edge_cb(void *arg)
{
    if (pwm_input_singleton == nullptr) {
        return;
    }
    pwm_input_singleton->handle_edge((uint8_t)(uintptr_t)arg);
}

void PWMInput::init()
{
    pwm_input_singleton = this;
    for (uint8_t i = 0; i < HAL_PWM_INPUT_CHANNELS; i++) {
        _lines[i] = pwm_input_line_table[i];
        _channels[i] = {};
        palEnableLineEvent(_lines[i], PAL_EVENT_MODE_BOTH_EDGES);
        palSetLineCallback(_lines[i], pwm_input_edge_cb,
                           (void *)(uintptr_t)i);
    }
}

void PWMInput::handle_edge(uint8_t ch)
{
    if (ch >= HAL_PWM_INPUT_CHANNELS) {
        return;
    }
    // AP_HAL::micros() is ISR-safe on ChibiOS (reads a hardware counter).
    const uint32_t now_us = AP_HAL::micros();
    // Read the pin to decide edge direction -- more robust than tracking
    // expected state, which desyncs on missed edges.
    const bool high = palReadLine(_lines[ch]);
    channel &c = _channels[ch];
    if (high) {
        c.rise_us = now_us;
        return;
    }
    // Falling edge -- rise_us must be set from a prior rising edge in the
    // same cycle. On first-ever edge or after glitches this can be zero;
    // the width sanity check below will discard it.
    const uint32_t width = now_us - c.rise_us;
    if (width < MIN_PULSE_US || width > MAX_PULSE_US) {
        return;
    }
    c.pulse_us = (uint16_t)width;
    c.last_valid_us = now_us;
    c.updated = true;
}

bool PWMInput::read(uint16_t *periods)
{
    const uint32_t now_us = AP_HAL::micros();
    bool any_updated = false;
    for (uint8_t i = 0; i < HAL_PWM_INPUT_CHANNELS; i++) {
        channel &c = _channels[i];
        // Snapshot then clear the updated flag with interrupts off so we
        // don't miss an edge that fires between the read and the clear.
        chSysLock();
        const bool updated = c.updated;
        c.updated = false;
        const uint16_t pulse = c.pulse_us;
        const uint32_t last_valid = c.last_valid_us;
        chSysUnlock();

        if (updated) {
            any_updated = true;
        }
        // Report last valid width until the per-channel timeout expires,
        // then hold at 0 so callers can detect a dead channel.
        if ((now_us - last_valid) > CHANNEL_TIMEOUT_US) {
            periods[i] = 0;
        } else {
            periods[i] = pulse;
        }
    }
    return any_updated;
}

#endif // HAL_BOARD_CHIBIOS && HAL_PWM_INPUT_CHANNELS > 0
