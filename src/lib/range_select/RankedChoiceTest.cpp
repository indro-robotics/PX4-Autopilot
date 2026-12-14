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
#include <lib/range_select/RankedChoice.hpp>

using namespace range_select;

static constexpr int kN = 4;
static constexpr uint64_t kStart = 5'000'000;
static constexpr uint64_t kPeriod = 100'000;
static constexpr int32_t kNoIds[kRankSlots] {0, 0, 0};
static constexpr int32_t kLaserFirst[kRankSlots] {124, 32, 0};

static Candidate sensor(uint8_t node, bool usable = true)
{
	Candidate c;
	c.node = node;
	c.eligible = true;
	c.usable = usable;
	return c;
}

// runs the choice at 10 Hz for a duration and returns the last pick
static int run(RankedChoice<kN> &choice, const Candidate c[kN], const int32_t ids[kRankSlots], bool refused,
	       uint64_t &now, uint64_t duration)
{
	int pick = choice.selected;

	for (const uint64_t end = now + duration; now < end; now += kPeriod) {
		pick = choice.choose(c, ids, refused, now);
	}

	return pick;
}

TEST(RankedChoiceTest, NoIdListedTakesTheFirstUsableInstance)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(32), sensor(124)};
	EXPECT_EQ(choice.choose(c, kNoIds, false, kStart), 0);

	RankedChoice<kN> other;
	Candidate d[kN] {sensor(32, false), sensor(124)};
	EXPECT_EQ(other.choose(d, kNoIds, false, kStart), 1);
}

TEST(RankedChoiceTest, ListedOrderOutranksInstanceOrder)
{
	RankedChoice<kN> choice;
	// the radar took instance 0 at boot
	Candidate c[kN] {sensor(32), sensor(124)};
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, kStart), 1);

	RankedChoice<kN> reversed;
	const int32_t radar_first[kRankSlots] {32, 124, 0};
	EXPECT_EQ(reversed.choose(c, radar_first, false, kStart), 0);
}

TEST(RankedChoiceTest, UnlistedSensorIsNeverChosen)
{
	RankedChoice<kN> choice;
	const int32_t laser_only[kRankSlots] {124, 0, 0};
	// node 124 unusable, then absent: node 32 is usable throughout and not listed
	Candidate c[kN] {sensor(32), sensor(124, false)};
	EXPECT_EQ(choice.choose(c, laser_only, false, kStart), 1);
	c[1] = Candidate{};
	EXPECT_EQ(choice.choose(c, laser_only, false, kStart + kPeriod), -1);
	// a sensor on another bus has node 0 and matches no empty slot
	Candidate d[kN] {sensor(0)};
	RankedChoice<kN> other;
	EXPECT_EQ(other.choose(d, laser_only, false, kStart), -1);
}

TEST(RankedChoiceTest, UnusableFirstChoiceFallsToTheNextAtOnce)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), sensor(32)};
	uint64_t now = kStart;
	EXPECT_EQ(run(choice, c, kLaserFirst, false, now, 3'000'000), 0);
	c[0].usable = false;
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, now), 1);
}

TEST(RankedChoiceTest, ReturningFirstChoiceWaitsOneSecondOfUsableReadings)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), sensor(32)};
	uint64_t now = kStart;
	run(choice, c, kLaserFirst, false, now, 3'000'000);
	c[0].usable = false;
	EXPECT_EQ(run(choice, c, kLaserFirst, false, now, 2'000'000), 1);
	c[0].usable = true;
	const uint64_t returned = now;
	// 0.9 s of usable readings is under kReadyTime, 1.0 s meets it
	EXPECT_EQ(run(choice, c, kLaserFirst, false, now, 1'000'000), 1);
	EXPECT_EQ(now - returned, kReadyTime);
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, now), 0);
}

TEST(RankedChoiceTest, FirstChoiceBrokenOffBeforeOneSecondStartsOver)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), sensor(32)};
	uint64_t now = kStart;
	run(choice, c, kLaserFirst, false, now, 3'000'000);
	c[0].usable = false;
	run(choice, c, kLaserFirst, false, now, 2'000'000);
	c[0].usable = true;
	run(choice, c, kLaserFirst, false, now, 800'000);
	c[0].usable = false;
	run(choice, c, kLaserFirst, false, now, 100'000);
	c[0].usable = true;
	// 0.8 s before the break does not count: 0.9 s after it the radar is still in use
	EXPECT_EQ(run(choice, c, kLaserFirst, false, now, 1'000'000), 1);
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, now), 0);
}

TEST(RankedChoiceTest, RefusedSensorIsPassedOverAfterSettleAndRefuseTime)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), sensor(32)};
	uint64_t now = kStart;
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, now), 0);
	now += kPeriod;
	// refused from 0.1 s after the choice: counted from kSettleTime, passed over kRefuseTime later
	const uint64_t passed_over = kStart + kSettleTime + kRefuseTime;
	EXPECT_EQ(run(choice, c, kLaserFirst, true, now, passed_over - now), 0);
	EXPECT_EQ(choice.choose(c, kLaserFirst, true, now), 1);
	EXPECT_EQ(now, passed_over);
}

TEST(RankedChoiceTest, RefusedSensorReturnsAfterHoldTime)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), sensor(32)};
	uint64_t now = kStart;
	run(choice, c, kLaserFirst, true, now, kSettleTime + kRefuseTime);
	const uint64_t passed_over = now;
	EXPECT_EQ(choice.choose(c, kLaserFirst, true, now), 1);
	now += kPeriod;
	// the filter accepts the radar: the laser stays out for kHoldTime
	EXPECT_EQ(run(choice, c, kLaserFirst, false, now, passed_over + kHoldTime - now), 1);
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, now), 0);
	EXPECT_EQ(now, passed_over + kHoldTime);
}

TEST(RankedChoiceTest, RefusalInterruptedBeforeRefuseTimeDoesNotCount)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), sensor(32)};
	uint64_t now = kStart;
	run(choice, c, kLaserFirst, false, now, kSettleTime);
	run(choice, c, kLaserFirst, true, now, kRefuseTime - kPeriod);
	run(choice, c, kLaserFirst, false, now, kPeriod);
	// 1.9 s refused, one accepted sample, 1.9 s refused: never kRefuseTime in one run
	EXPECT_EQ(run(choice, c, kLaserFirst, true, now, kRefuseTime - kPeriod), 0);
}

TEST(RankedChoiceTest, RefusedOnlySensorStaysInUse)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124)};
	uint64_t now = kStart;
	EXPECT_EQ(run(choice, c, kLaserFirst, true, now, 30'000'000), 0);
}

TEST(RankedChoiceTest, RefusalOfEverySensorChangesTheChoiceOncePerHoldTime)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), sensor(32)};
	uint64_t now = kStart;
	run(choice, c, kLaserFirst, true, now, kSettleTime + kRefuseTime);
	const uint64_t passed_over = now;
	EXPECT_EQ(choice.choose(c, kLaserFirst, true, now), 1);
	now += kPeriod;
	// the radar is refused in its turn with the laser held: no sensor answers the refusal, the radar stays
	EXPECT_EQ(run(choice, c, kLaserFirst, true, now, passed_over + kHoldTime - now), 1);
	EXPECT_EQ(choice.choose(c, kLaserFirst, true, now), 0);
}

TEST(RankedChoiceTest, HeldSensorIsNotTakenBackWhileAnotherIsUsable)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), sensor(32)};
	uint64_t now = kStart;
	run(choice, c, kLaserFirst, true, now, kSettleTime + kRefuseTime);
	EXPECT_EQ(choice.choose(c, kLaserFirst, true, now), 1);
	now += kPeriod;
	EXPECT_EQ(run(choice, c, kLaserFirst, false, now, 2'000'000), 1);
	// the radar misses samples for 0.3 s: the laser, 2 s into its hold, is the only sensor
	c[1].eligible = false;
	EXPECT_EQ(run(choice, c, kLaserFirst, false, now, 300'000), 0);
	c[1].eligible = true;
	// the radar is back and not held: it is taken at once, with no kReadyTime wait behind a held sensor
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, now), 1);
}

TEST(RankedChoiceTest, SensorInUseStaysWhileNoReadingIsUsable)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124, false), sensor(32)};
	uint64_t now = kStart;
	EXPECT_EQ(run(choice, c, kLaserFirst, false, now, 500'000), 1);

	// the radar alternates between a usable and an unusable reading: the laser, first in rank, is unusable throughout
	for (int k = 0; k < 20; k++) {
		c[1].usable = (k % 2) != 0;
		EXPECT_EQ(choice.choose(c, kLaserFirst, false, now), 1) << "sample " << k;
		now += kPeriod;
	}
}

TEST(RankedChoiceTest, ReadingsDroppingOutInTurnChangeTheChoiceOncePerSettleTime)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), sensor(32)};
	uint64_t now = kStart;
	run(choice, c, kLaserFirst, false, now, 3'000'000);
	int last = choice.selected;
	uint64_t last_change = 0;

	// each sample one of the two is usable and the other is not, for 5 s
	for (int k = 0; k < 50; k++, now += kPeriod) {
		c[0].usable = (k % 2) != 0;
		c[1].usable = (k % 2) == 0;
		const int pick = choice.choose(c, kLaserFirst, false, now);

		if (pick != last) {
			EXPECT_GE(now - last_change, kSettleTime) << "sample " << k;
			last = pick;
			last_change = now;
		}
	}

	EXPECT_NE(last_change, 0u);
}

TEST(RankedChoiceTest, UnusableSensorInUseHandsOverAtSettleTime)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), Candidate{}};
	uint64_t now = kStart;
	run(choice, c, kLaserFirst, false, now, 500'000);
	// the radar appears 0.5 s after the laser was chosen, the laser loses its reading 0.4 s later
	c[1] = sensor(32);
	run(choice, c, kLaserFirst, false, now, 400'000);
	c[0].usable = false;
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, now), 0);
	now += kPeriod;
	EXPECT_EQ(now, kStart + kSettleTime);
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, now), 1);
}

TEST(RankedChoiceTest, StaleSensorInUseHandsOverToAUsableOneAtOnce)
{
	RankedChoice<kN> choice;
	const int32_t three[kRankSlots] {124, 32, 50};
	Candidate c[kN] {sensor(124), sensor(32, false), sensor(50)};
	uint64_t now = kStart;
	run(choice, c, three, false, now, 300'000);
	// 0.3 s after it was chosen the laser stops sending: the usable third choice is taken, not the unusable second
	c[0].eligible = false;
	EXPECT_EQ(choice.choose(c, three, false, now), 2);
}

TEST(RankedChoiceTest, ChoiceOutlastsAGapWithNoEligibleSensor)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), sensor(32)};
	uint64_t now = kStart;
	run(choice, c, kLaserFirst, false, now, 3'000'000);
	const uint64_t chosen = choice.changed;
	Candidate none[kN] {};
	EXPECT_EQ(run(choice, none, kLaserFirst, false, now, 500'000), -1);
	// the same sensor returns: no new choice, so no settle time starts
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, now), 0);
	EXPECT_EQ(choice.changed, chosen);
}

TEST(RankedChoiceTest, ThirdSlotIsListed)
{
	RankedChoice<kN> choice;
	const int32_t third_only[kRankSlots] {0, 0, 124};
	Candidate c[kN] {sensor(32), sensor(124)};
	EXPECT_EQ(choice.choose(c, third_only, false, kStart), 1);
}

TEST(RankedChoiceTest, LastInstanceIsChosen)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {};
	c[kN - 1] = sensor(124);
	EXPECT_EQ(choice.choose(c, kNoIds, false, kStart), kN - 1);
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, kStart + kPeriod), kN - 1);
}

TEST(RankedChoiceTest, StaleFirstChoiceWaitsOneSecondOnReturn)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), sensor(32)};
	uint64_t now = kStart;
	run(choice, c, kLaserFirst, false, now, 3'000'000);
	c[0].eligible = false;
	EXPECT_EQ(run(choice, c, kLaserFirst, false, now, 2'000'000), 1);
	c[0].eligible = true;
	EXPECT_EQ(run(choice, c, kLaserFirst, false, now, kReadyTime), 1);
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, now), 0);
}

TEST(RankedChoiceTest, HoldLastsTenSecondsFromTheVerdict)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), sensor(32)};
	uint64_t now = kStart;
	run(choice, c, kLaserFirst, true, now, kSettleTime + kRefuseTime);
	const uint64_t passed_over = now;
	EXPECT_EQ(choice.choose(c, kLaserFirst, true, now), 1);
	now += kPeriod;
	// the radar drops out for 1.5 s and the held laser, still refused, is the only sensor: its hold is not renewed
	c[1].eligible = false;
	EXPECT_EQ(run(choice, c, kLaserFirst, true, now, 1'500'000), 0);
	c[1].eligible = true;
	EXPECT_EQ(run(choice, c, kLaserFirst, false, now, passed_over + kHoldTime - now), 1);
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, now), 0);
}

TEST(RankedChoiceTest, RefusalCountStartsAfterAChange)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), sensor(32)};
	uint64_t now = kStart;
	run(choice, c, kLaserFirst, false, now, 3'000'000);
	run(choice, c, kLaserFirst, true, now, 1'500'000);
	c[0].usable = false;
	EXPECT_EQ(choice.choose(c, kLaserFirst, true, now), 1);
	// the next verdict comes kSettleTime later with the laser usable again: its 1.5 s of refusal is not counted against the radar
	now += kSettleTime;
	c[0].usable = true;
	EXPECT_EQ(choice.choose(c, kLaserFirst, true, now), 1);
	now += kPeriod;
	EXPECT_EQ(run(choice, c, kLaserFirst, false, now, kReadyTime - kPeriod), 1);
}

// the laser is refused for kSettleTime + kRefuseTime with the radar in the given state, then the radar is a usable listed sensor
static int laserAfterUnansweredRefusal(const Candidate &radar, const int32_t ids[kRankSlots])
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), radar};
	uint64_t now = kStart;
	run(choice, c, ids, true, now, kSettleTime + kRefuseTime + kPeriod);
	c[1] = sensor(32);
	return run(choice, c, kLaserFirst, false, now, kReadyTime + 500'000);
}

TEST(RankedChoiceTest, RefusalHoldsNoSensorWithoutAnotherToUse)
{
	// 1.5 s after the radar becomes usable the laser is still in use: it was not held
	Candidate stale = sensor(32);
	stale.eligible = false;
	EXPECT_EQ(laserAfterUnansweredRefusal(stale, kLaserFirst), 0);
	EXPECT_EQ(laserAfterUnansweredRefusal(sensor(32, false), kLaserFirst), 0);
	const int32_t laser_only[kRankSlots] {124, 0, 0};
	EXPECT_EQ(laserAfterUnansweredRefusal(sensor(32), laser_only), 0);
	// the same refusal with the radar usable and listed does hold the laser
	EXPECT_EQ(laserAfterUnansweredRefusal(sensor(32), kLaserFirst), 1);
}

TEST(RankedChoiceTest, UnansweredRefusalIsCountedAgainFromZero)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124), Candidate{}};
	uint64_t now = kStart;
	// alone, the laser is refused from kStart: verdict at 3.0 s with no sensor to answer, count restarts at 3.1 s
	EXPECT_EQ(run(choice, c, kLaserFirst, true, now, 3'200'000), 0);
	c[1] = sensor(32);
	// the radar is there from 3.2 s: the laser is passed over at 3.1 s + kRefuseTime, not at the radar's first sample
	EXPECT_EQ(run(choice, c, kLaserFirst, true, now, 1'900'000), 0);
	EXPECT_EQ(now, kStart + 3'100'000 + kRefuseTime);
	EXPECT_EQ(choice.choose(c, kLaserFirst, true, now), 1);
}

TEST(RankedChoiceTest, SensorInUseKeepsItsPlaceForOneSecondAfterAGap)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(124, false), sensor(32)};
	uint64_t now = kStart;
	EXPECT_EQ(run(choice, c, kLaserFirst, false, now, 3'000'000), 1);
	Candidate none[kN] {};
	run(choice, none, kLaserFirst, false, now, 500'000);
	// both return usable in the same cycle: the laser waits kReadyTime behind the radar in use
	c[0].usable = true;
	EXPECT_EQ(run(choice, c, kLaserFirst, false, now, kReadyTime), 1);
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, now), 0);
}

TEST(RankedChoiceTest, RefusalWithNoSensorChangesNothing)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {};
	uint64_t now = kStart;
	EXPECT_EQ(run(choice, c, kLaserFirst, true, now, kSettleTime + kRefuseTime + kPeriod), -1);
	EXPECT_EQ(choice.refused_since, 0u);

	for (int i = 0; i < kN; i++) {
		EXPECT_EQ(choice.held_until[i], 0u);
		EXPECT_EQ(choice.usable_since[i], 0u);
	}
}

TEST(RankedChoiceTest, NoUsableReadingPassesTheFirstListedSensor)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {sensor(32, false), sensor(124, false)};
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, kStart), 1);
}

TEST(RankedChoiceTest, NoEligibleSensorGivesNoChoice)
{
	RankedChoice<kN> choice;
	Candidate c[kN] {};
	EXPECT_EQ(choice.choose(c, kNoIds, false, kStart), -1);
	EXPECT_EQ(choice.choose(c, kLaserFirst, false, kStart + kPeriod), -1);
}
