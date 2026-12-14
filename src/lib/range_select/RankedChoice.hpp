/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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


#pragma once

#include <stdint.h>

namespace range_select
{

static constexpr int kRankSlots = 3;
static constexpr uint64_t kReadyTime = 1'000'000;
static constexpr uint64_t kSettleTime = 1'000'000;
static constexpr uint64_t kRefuseTime = 2'000'000;
static constexpr uint64_t kHoldTime = 10'000'000;

struct Candidate {
	uint8_t node{0}; // DroneCAN node id, 0 on any other bus
	bool eligible{false}; // fresh, facing down
	bool usable{false}; // nonzero quality, in range, not frozen
};

// The range finder that feeds the filter: the first usable one in the order of the listed node ids, or of the instances with no id listed.
template<int N>
struct RankedChoice {
	int selected{-1};
	uint64_t changed{0};
	uint64_t refused_since{0};
	uint64_t usable_since[N] {};
	uint64_t held_until[N] {};

	static int rank(const Candidate &c, int instance, const int32_t ids[kRankSlots])
	{
		bool listed = false;

		for (int s = 0; s < kRankSlots; s++) {
			if (ids[s] > 0) {
				listed = true;

				if (c.node == ids[s]) {
					return s;
				}
			}
		}

		return listed ? -1 : instance;
	}

	bool held(int i, uint64_t now) const { return now < held_until[i]; }

	// refused: the filter rejects the samples of the sensor in use
	int choose(const Candidate c[N], const int32_t ids[kRankSlots], bool refused, uint64_t now)
	{
		// the first verdicts after a change still judge the sensor before it
		if (selected >= 0 && refused && now >= changed + kSettleTime) {
			if (refused_since == 0) {
				refused_since = now;
			}

			if (now >= refused_since + kRefuseTime) {
				// a refusal that no other sensor can answer holds none
				for (int i = 0; i < N; i++) {
					if (i != selected && c[i].eligible && c[i].usable && rank(c[i], i, ids) >= 0 && !held(i, now)) {
						held_until[selected] = now + kHoldTime;
						break;
					}
				}

				refused_since = 0;
			}

		} else {
			refused_since = 0;
		}

		int ready = -1;
		int usable = -1;
		int any = -1;
		int ready_rank = 0;
		int usable_rank = 0;
		int any_rank = 0;
		bool kept = false;

		for (int i = 0; i < N; i++) {
			const int r = rank(c[i], i, ids);

			if (!c[i].eligible || r < 0) {
				usable_since[i] = 0;
				continue;
			}

			kept |= (i == selected);

			if (any < 0 || r < any_rank) {
				any = i;
				any_rank = r;
			}

			if (!c[i].usable) {
				usable_since[i] = 0;
				continue;
			}

			if (usable_since[i] == 0) {
				usable_since[i] = now;
			}

			// a held sensor is usable only when no other is
			if (usable < 0 || (held(usable, now) && !held(i, now))
			    || (held(usable, now) == held(i, now) && r < usable_rank)) {
				usable = i;
				usable_rank = r;
			}

			// a sensor that returns displaces the one in use only after kReadyTime of usable readings
			const bool steady = (i == selected) || (now >= usable_since[i] + kReadyTime);

			if (steady && !held(i, now) && (ready < 0 || r < ready_rank)) {
				ready = i;
				ready_rank = r;
			}
		}

		// readings that drop out in turn change the choice once per kSettleTime, not per sample
		const bool settled = !kept || held(selected, now) || now >= changed + kSettleTime;

		// with no usable reading the sensor in use, or else the first eligible one, goes through and the filter rejects it
		const int pick = (ready >= 0) ? ready : ((usable >= 0 && settled) ? usable : (kept ? selected : any));

		// the choice outlasts a gap with no eligible sensor
		if (pick < 0) {
			return -1;
		}

		if (pick != selected) {
			selected = pick;
			changed = now;
			refused_since = 0;
		}

		return selected;
	}
};

} // namespace range_select
