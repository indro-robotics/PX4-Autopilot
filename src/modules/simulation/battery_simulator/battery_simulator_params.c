/****************************************************************************
 *
 *   Copyright (c) 2020 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * Simulator Battery enabled
 *
 * Enable or disable the internal battery simulation. This is useful
 * when the battery is simulated externally and interfaced with PX4
 * through MAVLink for example.
 *
 * @boolean
 * @group SITL
 */
PARAM_DEFINE_INT32(SIM_BAT_ENABLE, 1);

/**
 * Simulator Battery drain interval
 *
 * @min 1
 * @max 86400
 * @increment 1
 * @unit s
 *
 * @group SITL
 */
PARAM_DEFINE_FLOAT(SIM_BAT_DRAIN, 60);

/**
 * Simulator Battery minimal percentage.
 *
 * Can be used to alter the battery level during SITL- or HITL-simulation on the fly.
 * Particularly useful for testing different low-battery behaviour.
 *
 * @min 0
 * @max 100
 * @increment 0.1
 * @unit %
 *
 * @group SITL
 */
PARAM_DEFINE_FLOAT(SIM_BAT_MIN_PCT, 50.0f);

/**
 * Simulator Battery power model enabled
 *
 * Draws the pack current from the motor command: power is
 * SIM_BAT_P_IDLE + SIM_BAT_P_K * throttle^SIM_BAT_P_N, the voltage sags
 * by SIM_BAT_R times the current, and the state of charge follows the
 * consumed charge over BAT1_CAPACITY. Disabled, the current reads -1.
 *
 * @boolean
 * @group SITL
 */
PARAM_DEFINE_INT32(SIM_BAT_PWR_EN, 0);

/**
 * Simulator Battery power at zero throttle in watts
 *
 * @min 0
 * @max 1000
 * @decimal 1
 * @increment 0.1
 *
 * @group SITL
 */
PARAM_DEFINE_FLOAT(SIM_BAT_P_IDLE, 0.0f);

/**
 * Simulator Battery power at full throttle above idle in watts
 *
 * @min 0
 * @max 10000
 * @decimal 1
 * @increment 1
 *
 * @group SITL
 */
PARAM_DEFINE_FLOAT(SIM_BAT_P_K, 0.0f);

/**
 * Simulator Battery power exponent of throttle
 *
 * @min 0.1
 * @max 5
 * @decimal 2
 * @increment 0.05
 *
 * @group SITL
 */
PARAM_DEFINE_FLOAT(SIM_BAT_P_N, 3.0f);

/**
 * Simulator Battery pack resistance
 *
 * Resistance of the whole pack, the slope of terminal voltage against current.
 *
 * @min 0
 * @max 1
 * @decimal 4
 * @increment 0.0001
 * @unit Ohm
 *
 * @group SITL
 */
PARAM_DEFINE_FLOAT(SIM_BAT_R, 0.0f);
