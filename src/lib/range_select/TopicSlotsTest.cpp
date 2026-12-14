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


#include <gtest/gtest.h>
#include <lib/range_select/TopicSlots.hpp>

using namespace range_select;

static constexpr int kN = 4;
static constexpr int32_t kNoIds[kRankSlots] {0, 0, 0};
static constexpr int32_t kLaserFirst[kRankSlots] {124, 32, 0};

TEST(TopicSlotsTest, NoIdListedKeepsTheInstanceNumber)
{
	TopicSlots<kN> slots;
	EXPECT_EQ(slots.slot(0, 32, kNoIds), 0);
	EXPECT_EQ(slots.slot(1, 124, kNoIds), 1);
	EXPECT_EQ(slots.slot(3, 0, kNoIds), 3);
}

TEST(TopicSlotsTest, ListedSensorTakesThePlaceOfItsId)
{
	TopicSlots<kN> slots;
	// the radar took instance 0 at boot: the laser is still first
	EXPECT_EQ(slots.slot(0, 32, kLaserFirst), 1);
	EXPECT_EQ(slots.slot(1, 124, kLaserFirst), 0);
	const int32_t third[kRankSlots] {50, 51, 124};
	EXPECT_EQ(slots.slot(1, 124, third), 2);
}

TEST(TopicSlotsTest, UnlistedSensorTakesTheFirstPlaceNoIdHolds)
{
	const int32_t laser_only[kRankSlots] {124, 0, 0};
	TopicSlots<kN> a;
	EXPECT_EQ(a.slot(0, 32, laser_only), 1);
	EXPECT_EQ(a.slot(1, 124, laser_only), 0);
	// a gap in the list is a free place
	const int32_t gap[kRankSlots] {124, 0, 32};
	TopicSlots<kN> b;
	EXPECT_EQ(b.slot(2, 60, gap), 1);
	// with three ids listed the place after them is free
	const int32_t full[kRankSlots] {124, 32, 50};
	TopicSlots<kN> c;
	EXPECT_EQ(c.slot(0, 60, full), 3);
}

TEST(TopicSlotsTest, UnlistedSensorsKeepInstanceOrder)
{
	const int32_t laser_only[kRankSlots] {124, 0, 0};
	TopicSlots<kN> slots;
	EXPECT_EQ(slots.slot(0, 60, laser_only), 1);
	EXPECT_EQ(slots.slot(1, 124, laser_only), 0);
	EXPECT_EQ(slots.slot(2, 61, laser_only), 2);
	EXPECT_EQ(slots.slot(3, 62, laser_only), 3);
	// the listed instance between them takes no free place
	EXPECT_EQ(slots.slot(0, 60, laser_only), 1);
	EXPECT_EQ(slots.slot(2, 61, laser_only), 2);
}

TEST(TopicSlotsTest, UnlistedSensorPastTheLastPlaceHasNone)
{
	const int32_t full[kRankSlots] {124, 32, 50};
	TopicSlots<kN> slots;
	EXPECT_EQ(slots.slot(0, 60, full), 3);
	EXPECT_EQ(slots.slot(1, 61, full), -1);
}

TEST(TopicSlotsTest, SensorOffDroneCanIsNotListed)
{
	// node 0 does not match an empty id
	TopicSlots<kN> slots;
	EXPECT_EQ(slots.slot(0, 0, kLaserFirst), 2);
	const int32_t negative[kRankSlots] {-1, 124, 0};
	TopicSlots<kN> other;
	EXPECT_EQ(other.slot(0, 124, negative), 1);
	EXPECT_EQ(other.slot(1, 0, negative), 2);
}

TEST(TopicSlotsTest, FirstPlaceCarriesOnlyTheFirstChoice)
{
	const int32_t radar_second[kRankSlots] {0, 32, 0};
	TopicSlots<kN> slots;
	EXPECT_EQ(slots.slot(0, 32, radar_second), 1);
	EXPECT_EQ(slots.slot(1, 0, radar_second), 2);
}

TEST(TopicSlotsTest, NegativeIdAloneListsNothing)
{
	const int32_t negative_only[kRankSlots] {-1, 0, 0};
	TopicSlots<kN> slots;
	EXPECT_EQ(slots.slot(0, 60, negative_only), 0);
	EXPECT_EQ(slots.slot(1, 61, negative_only), 1);
}

TEST(TopicSlotsTest, IdListedTwiceTakesItsFirstPlace)
{
	const int32_t twice[kRankSlots] {32, 124, 32};
	TopicSlots<kN> slots;
	EXPECT_EQ(slots.slot(0, 32, twice), 0);
}
