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

#include <lib/range_select/RankedChoice.hpp>

namespace range_select
{

// The topic place of each range finder instance: its place in the listed node ids, or the instance number with no id listed.
template<int N>
struct TopicSlots {
	bool seen[N] {};
	bool listed[N] {};

	// -1 with no place left
	int slot(int instance, uint8_t node, const int32_t ids[kRankSlots])
	{
		bool any = false;
		int own = -1;

		for (int s = 0; s < kRankSlots; s++) {
			if (ids[s] > 0) {
				any = true;

				if (own < 0 && node == ids[s]) {
					own = s;
				}
			}
		}

		seen[instance] = true;
		listed[instance] = (own >= 0);

		if (!any) {
			return instance;
		}

		if (own >= 0) {
			return own;
		}

		// a range finder that is not listed takes the next place after the first that no id holds, in instance order
		int before = 0;

		for (int i = 0; i < instance; i++) {
			if (seen[i] && !listed[i]) {
				before++;
			}
		}

		for (int s = 1; s < N; s++) {
			if ((s >= kRankSlots || ids[s] <= 0) && before-- == 0) {
				return s;
			}
		}

		return -1;
	}
};

} // namespace range_select
