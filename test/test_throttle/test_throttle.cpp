// Use the native Arduino stubs provided by the repo and the first-party ring buffer
#include <gtest/gtest.h>
#include <algorithm>
#include <cstdlib>
#include "../native_stubs/Arduino.h"

// Include the real implementations under test
#include "../../inc/sp140/shared-config.h"
#include "../../inc/sp140/throttle.h"
#include "../../src/sp140/throttle.cpp"

TEST(ThrottleTest, LimitedThrottleNoLimiting) {
    // Test cases where no limiting should occur

    // No change - should return current value
    EXPECT_EQ(limitedThrottle(1500, 1500, 50), 1500);

    // Small acceleration within threshold
    EXPECT_EQ(limitedThrottle(1540, 1500, 50), 1540);  // +40, threshold 50
    EXPECT_EQ(limitedThrottle(1549, 1500, 50), 1549);  // +49, threshold 50

    // Small deceleration within threshold (considering DECEL_MULTIPLIER = 2.0)
    EXPECT_EQ(limitedThrottle(1400, 1500, 50), 1400);  // -100, threshold*2 = 100
    EXPECT_EQ(limitedThrottle(1401, 1500, 50), 1401);  // -99, threshold*2 = 100
}

TEST(ThrottleTest, LimitedThrottleAccelerationLimiting) {
    // Test acceleration limiting (current > last + threshold)

    // Accelerating too fast - should limit to last + threshold
    EXPECT_EQ(limitedThrottle(1600, 1500, 50), 1550);  // +100 -> +50
    EXPECT_EQ(limitedThrottle(1580, 1500, 50), 1550);  // +80 -> +50

    // Edge case: exactly at threshold (should still limit)
    EXPECT_EQ(limitedThrottle(1550, 1500, 50), 1550);  // +50 -> +50

    // Different threshold values
    EXPECT_EQ(limitedThrottle(1650, 1500, 100), 1600);  // +150 -> +100
    EXPECT_EQ(limitedThrottle(1520, 1500, 10), 1510);  // +20 -> +10
}

TEST(ThrottleTest, LimitedThrottleDecelerationLimiting) {
    // Test deceleration limiting (last - current >= threshold * DECEL_MULTIPLIER)
    // DECEL_MULTIPLIER = 2.0

    // Decelerating too fast - should limit to last - (threshold * 2)
    EXPECT_EQ(limitedThrottle(1300, 1500, 50), 1400);  // -200 -> -100 (50*2)
    EXPECT_EQ(limitedThrottle(1350, 1500, 50), 1400);  // -150 -> -100 (50*2)
    EXPECT_EQ(limitedThrottle(1200, 1500, 50), 1400);  // -300 -> -100 (50*2)

    // Edge case: exactly at decel threshold (should still limit)
    EXPECT_EQ(limitedThrottle(1400, 1500, 50), 1400);  // -100 -> -100 (50*2)

    // Different threshold values
    EXPECT_EQ(limitedThrottle(1300, 1500, 75), 1350);  // -200 -> -150 (75*2)
    EXPECT_EQ(limitedThrottle(1480, 1500, 10), 1480);  // -20 -> -20 (10*2=20, so -20 is OK)
    EXPECT_EQ(limitedThrottle(1470, 1500, 10), 1480);  // -30 -> -20 (10*2)
}

TEST(ThrottleTest, LimitedThrottleRealWorldScenarios) {
    // Test realistic PWM values (ESC_MIN_PWM = 1035, ESC_MAX_PWM = 1950)

    // Gradual acceleration from idle
    EXPECT_EQ(limitedThrottle(1100, 1035, 30), 1065);  // +65 -> +30
    EXPECT_EQ(limitedThrottle(1065, 1035, 30), 1065);  // +30 -> +30 (no limit)

    // Emergency deceleration from high throttle
    EXPECT_EQ(limitedThrottle(1035, 1500, 100), 1300); // -465 -> -200 (100*2)
    EXPECT_EQ(limitedThrottle(1035, 1800, 50), 1700);  // -765 -> -100 (50*2)

    // Performance mode differences (different thresholds)
    // Chill mode (lower threshold)
    EXPECT_EQ(limitedThrottle(1600, 1500, 50), 1550);  // +100 -> +50
    // Sport mode (higher threshold)
    EXPECT_EQ(limitedThrottle(1650, 1500, 120), 1620); // +150 -> +120
}

TEST(ThrottleTest, LimitedThrottleEdgeCases) {
    // Test edge cases and boundary conditions

    // Zero values
    EXPECT_EQ(limitedThrottle(0, 0, 10), 0);
    EXPECT_EQ(limitedThrottle(20, 0, 10), 10);      // +20 -> +10
    EXPECT_EQ(limitedThrottle(0, 50, 10), 30);      // -50 -> -20 (10*2)

    // Large values
    EXPECT_EQ(limitedThrottle(2000, 1000, 100), 1100); // +1000 -> +100
    EXPECT_EQ(limitedThrottle(500, 1000, 100), 800);   // -500 -> -200 (100*2)

    // Negative values (shouldn't occur in practice but test robustness)
    EXPECT_EQ(limitedThrottle(-10, 0, 5), -10);     // -10 -> -10 (exactly at limit 5*2=10)
    EXPECT_EQ(limitedThrottle(-20, 0, 5), -10);     // -20 -> -10 (5*2)

    // Very small threshold
    EXPECT_EQ(limitedThrottle(1002, 1000, 1), 1001); // +2 -> +1
    EXPECT_EQ(limitedThrottle(997, 1000, 1), 998);   // -3 -> -2 (1*2)
}

TEST(ThrottleTest, LimitedThrottleSequentialCalls) {
    // Test multiple sequential calls to simulate real usage

    int current = 1035;  // Start at ESC_MIN_PWM
    int threshold = 50;

    // Gradual acceleration
    current = limitedThrottle(1200, current, threshold);
    EXPECT_EQ(current, 1085);  // 1035 + 50

    current = limitedThrottle(1200, current, threshold);
    EXPECT_EQ(current, 1135);  // 1085 + 50

    current = limitedThrottle(1200, current, threshold);
    EXPECT_EQ(current, 1185);  // 1135 + 50

    current = limitedThrottle(1200, current, threshold);
    EXPECT_EQ(current, 1200);  // 1185 + 15 (finally reaches target)

    // Emergency stop
    current = limitedThrottle(1035, current, threshold);
    EXPECT_EQ(current, 1100);  // 1200 - 100 (50*2)

    current = limitedThrottle(1035, current, threshold);
    EXPECT_EQ(current, 1035);  // 1100 - 65 (reaches target)
}

// Test potRawToPwm mapping function
TEST(ThrottleTest, PotRawToPwmMapping) {
    // Test basic mapping from ADC range (0-4095) to PWM range (1035-1950)
    EXPECT_EQ(potRawToPwm(0), 1035);        // Min ADC -> Min PWM
    EXPECT_EQ(potRawToPwm(4095), 1950);     // Max ADC -> Max PWM
    EXPECT_EQ(potRawToPwm(2047), 1492);     // Mid ADC -> Mid PWM (approx)

    // Test quarter points
    EXPECT_EQ(potRawToPwm(1024), 1263);     // 25% -> 25% of range
    EXPECT_EQ(potRawToPwm(3072), 1721);     // 75% -> 75% of range
}

// Test applyModeRampClamp function
TEST(ThrottleTest, ApplyModeRampClamp) {
    int prevPwm;

    // Test CHILL mode (mode 0) - slower ramp, lower max
    prevPwm = 1035;
    int result = applyModeRampClamp(1500, prevPwm, 0);
    EXPECT_EQ(prevPwm, result);  // prevPwm should be updated
    EXPECT_EQ(result, 1043);     // Should ramp by CHILL_MODE_RAMP_RATE (8)

    // Test SPORT mode (mode 1) - faster ramp, higher max
    prevPwm = 1035;
    result = applyModeRampClamp(1500, prevPwm, 1);
    EXPECT_EQ(result, 1062);     // Should ramp by SPORT_MODE_RAMP_RATE (27)

    // A previous Sport output above Chill's cap must come down smoothly.
    prevPwm = 1840;
    result = applyModeRampClamp(1900, prevPwm, 0);
    EXPECT_EQ(result, 1824);
    for (int i = 0; i < 5; ++i) applyModeRampClamp(1900, prevPwm, 0);
    EXPECT_EQ(prevPwm, CHILL_MODE_MAX_PWM);

    // Test SPORT mode allows higher PWM
    prevPwm = 1840;
    result = applyModeRampClamp(1900, prevPwm, 1);
    EXPECT_EQ(result, 1867);     // Should ramp by 27, not clamp yet
}

TEST(ThrottleTest, SteadyLeverSwitchRampsBothWaysAcrossEntireAdcRange) {
    for (int raw = 0; raw <= 4095; ++raw) {
        setTestAnalogReadValue(raw);
        for (uint8_t mode : {0, 1}) {
            int prev = potRawToModePwm(raw, 1 - mode);
            getSmoothedThrottlePwm(1 - mode, true);
            const int target = potRawToModePwm(raw, mode);
            const int ticks = mode ? 7 : 12;
            for (int tick = 0; tick <= ticks; ++tick) {
                const int before = prev;
                const int out = applyModeRampClamp(getSmoothedThrottlePwm(mode), prev, mode);
                ASSERT_GE(out, std::min(before, target)) << raw;
                ASSERT_LE(out, std::max(before, target)) << raw;
                ASSERT_LE(out - before, SPORT_MODE_RAMP_RATE) << raw;
                ASSERT_LE(before - out, CHILL_MODE_RAMP_RATE * DECEL_MULTIPLIER) << raw;
                if (tick + 1 >= ticks) ASSERT_EQ(out, target) << raw;
            }
        }
    }
}

TEST(ThrottleTest, CruiseHoldsThroughModeChangesAndExitsTowardFreshTrigger) {
    int prev = 1600;
    setTestAnalogReadValue(3150);
    ASSERT_EQ(getSmoothedThrottlePwm(0, true), prev);
    uint16_t held = 0;
    ASSERT_EQ(cruiseOutputTick(true, nullptr, held, prev, 0), 1600);
    setTestAnalogReadValue(0);
    const uint16_t trim = 1300;
    cruiseOutputTick(false, &trim, held, prev, 0);
    for (int i = 0; i < 20; ++i) cruiseOutputTick(false, nullptr, held, prev, 0);
    ASSERT_EQ(prev, trim);
    for (uint8_t mode : {1, 0}) {
        EXPECT_EQ(cruiseOutputTick(false, nullptr, held, prev, mode), trim);
        EXPECT_EQ(held, trim);
    }
    // Seven stale 1600 samples would pull the first command UP after release.
    EXPECT_EQ(applyModeRampClamp(getSmoothedThrottlePwm(0, true), prev, 0), 1284);
    EXPECT_EQ(getSmoothedThrottlePwm(0), ESC_MIN_PWM);

    // Taking over with more trigger after a switch uses the new mode's map.
    ASSERT_EQ(cruiseOutputTick(true, nullptr, held, prev, 0), 1284);
    ASSERT_EQ(cruiseOutputTick(false, nullptr, held, prev, 1), 1284);
    setTestAnalogReadValue(4095);
    const int fresh = getSmoothedThrottlePwm(1, true);
    EXPECT_EQ(fresh, ESC_MAX_PWM);
    EXPECT_EQ(applyModeRampClamp(fresh, prev, 1), 1284 + SPORT_MODE_RAMP_RATE);
}

// Test deceleration clamping at ESC minimum floor
TEST(ThrottleTest, ApplyModeRampClampDecelToFloor) {
    int prevPwm = 1040;

    // Large decel in CHILL mode should never go below ESC_MIN_PWM
    int result = applyModeRampClamp(500, prevPwm, 0);
    EXPECT_EQ(result, 1035);
    EXPECT_EQ(prevPwm, 1035);

    // Large decel in SPORT mode should also clamp at ESC_MIN_PWM
    prevPwm = 1040;
    result = applyModeRampClamp(500, prevPwm, 1);
    EXPECT_EQ(result, 1035);
    EXPECT_EQ(prevPwm, 1035);
}

TEST(ThrottleTest, ThrottleFiltering) {
    throttleFilterClear();
    setTestAnalogReadValue(0);
    EXPECT_EQ(getSmoothedThrottlePwm(1), 1035);
    setTestAnalogReadValue(1365);
    EXPECT_EQ(getSmoothedThrottlePwm(1), 1187);  // (1035 + 1340) / 2
    setTestAnalogReadValue(2730);
    EXPECT_EQ(getSmoothedThrottlePwm(1), 1340);
    EXPECT_EQ(getSmoothedThrottlePwm(1, true), 1645);
}

TEST(ThrottleTest, ThrottleFilterRollover) {
    throttleFilterClear();
    setTestAnalogReadValue(0);
    for (int i = 0; i < 8; ++i) EXPECT_EQ(getSmoothedThrottlePwm(1), ESC_MIN_PWM);
    setTestAnalogReadValue(4095);
    EXPECT_EQ(getSmoothedThrottlePwm(1), 1149);  // Seven idle samples and one full
    EXPECT_EQ(getSmoothedThrottlePwm(1), 1263);
    for (int i = 0; i < 6; ++i) getSmoothedThrottlePwm(1);
    EXPECT_EQ(getSmoothedThrottlePwm(1), ESC_MAX_PWM);
}

TEST(ThrottleTest, ResetThrottleState) {
    int prevPwm = 1500;
    setTestAnalogReadValue(4095);
    getSmoothedThrottlePwm(1, true);
    resetThrottleState(prevPwm);
    EXPECT_EQ(prevPwm, ESC_MIN_PWM);
    setTestAnalogReadValue(0);
    EXPECT_EQ(getSmoothedThrottlePwm(1), ESC_MIN_PWM);
}

TEST(ThrottleTest, SwitchingBackMidRampUsesLatestModeOnTheVeryNextTick) {
    for (int raw = 0; raw <= 4095; ++raw) {
        setTestAnalogReadValue(raw);
        for (uint8_t mode : {0, 1}) {
            for (int hold = 1; hold <= 12; ++hold) {
                const int start = getSmoothedThrottlePwm(1 - mode, true);
                int prev = start;
                for (int tick = 0; tick < hold; ++tick) {
                    applyModeRampClamp(getSmoothedThrottlePwm(mode), prev, mode);
                }
                if (prev == start) continue;
                const int before = prev;
                const int out = applyModeRampClamp(getSmoothedThrottlePwm(1 - mode), prev, 1 - mode);
                ASSERT_LT(std::abs(out - start), std::abs(before - start)) << raw;
                ASSERT_GE(out, std::min(start, before));
                ASSERT_LE(out, std::max(start, before));
            }
        }
    }
}

// Settles the output at `raw` in `mode`, as if the lever had been held there.
static int settleArmed(int raw, uint8_t mode) {
    int prev = ESC_MIN_PWM;
    resetThrottleState(prev);
    setTestAnalogReadValue(raw);
    for (int i = 0; i < 200; ++i) armedOutputTick(prev, mode, mode, false);
    return prev;
}

// Ticks until idle after the lever is let go.
static int ticksToIdle(int& prev, uint8_t mode, uint8_t previousMode) {
    setTestAnalogReadValue(0);
    for (int tick = 1; tick <= 200; ++tick) {
        const int before = prev;
        const int out = armedOutputTick(prev, mode, previousMode, false);
        previousMode = mode;
        EXPECT_LE(out, before);
        EXPECT_LE(before - out, SPORT_MODE_RAMP_RATE * DECEL_MULTIPLIER);
        EXPECT_GE(out, ESC_MIN_PWM);
        if (out == ESC_MIN_PWM) return tick;
    }
    return -1;
}

TEST(ThrottleTest, LettingGoDuringSwitchToChillFallsAtSportRate) {
    int prev = settleArmed(4095, 1);
    const int sport = ticksToIdle(prev, 1, 1);
    prev = settleArmed(4095, 0);
    const int chill = ticksToIdle(prev, 0, 0);
    EXPECT_EQ(sport, 17);   // 340 ms
    EXPECT_EQ(chill, 46);   // 920 ms, unchanged

    // Let go on the same tick as the switch, or anywhere during the ramp.
    for (int raw = 400; raw <= 4095; raw += 5) {
        prev = settleArmed(raw, 1);
        const int sportTicks = ticksToIdle(prev, 1, 1);
        for (int held = 0; held <= 11; ++held) {
            prev = settleArmed(raw, 1);
            uint8_t previousMode = 1;
            for (int i = 0; i < held; ++i) {
                armedOutputTick(prev, 0, previousMode, false);
                previousMode = 0;
            }
            if (held > 0 && prev <= potRawToModePwm(raw, 0)) break;  // switch finished
            ASSERT_LE(ticksToIdle(prev, 0, previousMode), sportTicks) << raw << " held " << held;
        }
    }
}

TEST(ThrottleTest, FasterLetGoIsLimitedToTheSwitch) {
    // Lever still held: the switch itself keeps Chill's gentle ramp.
    int prev = settleArmed(4095, 1);
    EXPECT_EQ(armedOutputTick(prev, 0, 1, false), 1934);
    // Easing off part way is still Chill's rate.
    setTestAnalogReadValue(2048);
    EXPECT_EQ(armedOutputTick(prev, 0, 0, false), 1918);
    // Let go: Sport's rate. Squeeze again: straight back to Chill's.
    setTestAnalogReadValue(0);
    EXPECT_EQ(armedOutputTick(prev, 0, 0, false), 1864);
    setTestAnalogReadValue(4095);
    EXPECT_GE(armedOutputTick(prev, 0, 0, false), 1864 - 16);

    // Once the switch has finished, letting go is ordinary Chill.
    prev = settleArmed(4095, 1);
    armedOutputTick(prev, 0, 1, false);
    for (int i = 0; i < 20; ++i) armedOutputTick(prev, 0, 0, false);
    ASSERT_EQ(prev, CHILL_MODE_MAX_PWM);
    EXPECT_EQ(ticksToIdle(prev, 0, 0), 46);

    // Neither a disarm nor a cruise exit carries it over.
    prev = settleArmed(4095, 1);
    armedOutputTick(prev, 0, 1, false);
    resetThrottleState(prev);
    prev = 1500;
    setTestAnalogReadValue(0);
    EXPECT_EQ(armedOutputTick(prev, 0, 0, false), 1484);
    prev = settleArmed(2048, 1);
    armedOutputTick(prev, 0, 1, false);
    prev = 1500;
    setTestAnalogReadValue(0);
    EXPECT_EQ(armedOutputTick(prev, 0, 0, true), 1484);
    EXPECT_EQ(armedOutputTick(prev, 0, 0, false), 1468);

    // Switching back to Sport part way ends it.
    prev = settleArmed(4095, 1);
    armedOutputTick(prev, 0, 1, false);
    armedOutputTick(prev, 1, 0, false);
    setTestAnalogReadValue(0);
    const int before = prev;
    EXPECT_EQ(armedOutputTick(prev, 1, 1, false), before - 54);
}

// Test getSmoothedThrottlePwm mode-aware mapping + smoothing behavior
TEST(ThrottleTest, GetSmoothedThrottlePwmModeAwareAndSmoothing) {
    // CHILL full-stick should map to chill max
    throttleFilterClear();
    setTestAnalogReadValue(4095);
    EXPECT_EQ(getSmoothedThrottlePwm(0), 1770);

    // SPORT full-stick should map to full ESC max
    throttleFilterClear();
    setTestAnalogReadValue(4095);
    EXPECT_EQ(getSmoothedThrottlePwm(1), 1950);

    // Verify smoothing in SPORT mode across two samples
    throttleFilterClear();
    setTestAnalogReadValue(0);              // 1035
    EXPECT_EQ(getSmoothedThrottlePwm(1), 1035);
    setTestAnalogReadValue(4095);           // 1950
    EXPECT_EQ(getSmoothedThrottlePwm(1), 1492);  // (1035 + 1950) / 2
}

// Test potRawToModePwm - mode-aware mapping
TEST(ThrottleTest, PotRawToModePwmMapping) {
    // SPORT mode (mode 1) should be identical to potRawToPwm (full range)
    EXPECT_EQ(potRawToModePwm(0, 1), 1035);
    EXPECT_EQ(potRawToModePwm(4095, 1), 1950);
    EXPECT_EQ(potRawToModePwm(2047, 1), 1492);
    EXPECT_EQ(potRawToModePwm(1024, 1), 1263);
    EXPECT_EQ(potRawToModePwm(3072, 1), 1721);

    // CHILL mode (mode 0) maps full physical range to 1035-1770
    // Range: 1770 - 1035 = 735
    EXPECT_EQ(potRawToModePwm(0, 0), 1035);        // Min ADC -> Min PWM
    EXPECT_EQ(potRawToModePwm(4095, 0), 1770);     // Max ADC -> CHILL max
    EXPECT_EQ(potRawToModePwm(2048, 0), 1402);     // 50% -> mid chill range
    EXPECT_EQ(potRawToModePwm(1024, 0), 1218);     // 25% -> 25% of chill range
    EXPECT_EQ(potRawToModePwm(3072, 0), 1586);     // 75% -> 75% of chill range
}

// Chill max is 80% and cruise max is 70% of the ESC's 1050-1950us window
TEST(ThrottleTest, OutputLimitsAsPercentOfEscWindow) {
    const int escStart = 1050;
    const int escSpan = 1950 - 1050;
    EXPECT_EQ(CHILL_MODE_MAX_PWM, escStart + escSpan * 80 / 100);  // 1770
    EXPECT_EQ(CRUISE_MAX_PWM, escStart + escSpan * 70 / 100);      // 1680

    // Chill reaches above the cruise max, so both modes hit the same cap
    EXPECT_GT(CHILL_MODE_MAX_PWM, CRUISE_MAX_PWM);
}

// Cruise refuses (never clamps) outputs above the cruise max
TEST(ThrottleTest, IsCruiseOutputAllowed) {
    EXPECT_TRUE(isCruiseOutputAllowed(ESC_MIN_PWM));
    EXPECT_TRUE(isCruiseOutputAllowed(1400));
    EXPECT_TRUE(isCruiseOutputAllowed(1680));   // Exactly at cruise max

    EXPECT_FALSE(isCruiseOutputAllowed(1681));  // Just above cruise max
    EXPECT_FALSE(isCruiseOutputAllowed(CHILL_MODE_MAX_PWM));
    EXPECT_FALSE(isCruiseOutputAllowed(ESC_MAX_PWM));
}

// The cruise max is the same output in both modes; only the lever position
// that reaches it differs (~70% lever in sport, ~88% in chill)
TEST(ThrottleTest, CruiseMaxSameOutputBothModes) {
    // SPORT: last lever position that can set cruise
    EXPECT_EQ(potRawToModePwm(2891, 1), 1680);
    EXPECT_TRUE(isCruiseOutputAllowed(potRawToModePwm(2891, 1)));
    EXPECT_FALSE(isCruiseOutputAllowed(potRawToModePwm(2892, 1)));

    // CHILL: last lever position that can set cruise
    EXPECT_EQ(potRawToModePwm(3599, 0), 1680);
    EXPECT_TRUE(isCruiseOutputAllowed(potRawToModePwm(3599, 0)));
    EXPECT_FALSE(isCruiseOutputAllowed(potRawToModePwm(3600, 0)));

    // Full lever is above the cruise max in both modes
    EXPECT_FALSE(isCruiseOutputAllowed(potRawToModePwm(4095, 0)));
    EXPECT_FALSE(isCruiseOutputAllowed(potRawToModePwm(4095, 1)));
}

// Test cruise disengagement threshold
TEST(ThrottleTest, ShouldPotDisengageCruise) {
    // Using 80% threshold
    const float thresholdPct = 0.80;

    // Cruise activated at 50% pot (2048)
    // Disengage threshold = 2048 * 0.80 = 1638

    // Below threshold - should NOT disengage
    EXPECT_FALSE(shouldPotDisengageCruise(0, 2048, thresholdPct));
    EXPECT_FALSE(shouldPotDisengageCruise(1000, 2048, thresholdPct));
    EXPECT_FALSE(shouldPotDisengageCruise(1637, 2048, thresholdPct));

    // At or above threshold - should disengage
    EXPECT_TRUE(shouldPotDisengageCruise(1638, 2048, thresholdPct));
    EXPECT_TRUE(shouldPotDisengageCruise(2000, 2048, thresholdPct));
    EXPECT_TRUE(shouldPotDisengageCruise(2048, 2048, thresholdPct));  // At activation point
    EXPECT_TRUE(shouldPotDisengageCruise(3000, 2048, thresholdPct));  // Above activation
    EXPECT_TRUE(shouldPotDisengageCruise(4095, 2048, thresholdPct));  // Full throttle
}

// Test disengagement at different activation points
TEST(ThrottleTest, ShouldPotDisengageCruiseVariousActivations) {
    const float thresholdPct = 0.80;

    // Low cruise (25% pot = 1024), threshold = 819
    EXPECT_FALSE(shouldPotDisengageCruise(818, 1024, thresholdPct));
    EXPECT_TRUE(shouldPotDisengageCruise(819, 1024, thresholdPct));
    EXPECT_TRUE(shouldPotDisengageCruise(1024, 1024, thresholdPct));

    // High cruise (60% pot = 2457), threshold = 1965
    EXPECT_FALSE(shouldPotDisengageCruise(1964, 2457, thresholdPct));
    EXPECT_TRUE(shouldPotDisengageCruise(1965, 2457, thresholdPct));
    EXPECT_TRUE(shouldPotDisengageCruise(2457, 2457, thresholdPct));

    // Very low cruise (10% pot = 409), threshold = 327
    EXPECT_FALSE(shouldPotDisengageCruise(326, 409, thresholdPct));
    EXPECT_TRUE(shouldPotDisengageCruise(327, 409, thresholdPct));
}

// Runs cruise for `ticks` 20 ms ticks with no new setpoint; returns the
// largest change in output between consecutive ticks.
static int cruiseTicks(int ticks, uint16_t& setpoint, int& prevPwm, uint8_t mode, int* lastOut) {
    int maxStep = 0;
    for (int i = 0; i < ticks; i++) {
        const int before = prevPwm;
        *lastOut = cruiseOutputTick(false, nullptr, setpoint, prevPwm, mode);
        maxStep = std::max(maxStep, std::abs(*lastOut - before));
    }
    return maxStep;
}

TEST(ThrottleTest, CruiseEntryHoldsTheOutputBeingFlown) {
    uint16_t setpoint = 0;
    int prevPwm = 1500;
    EXPECT_EQ(cruiseOutputTick(true, nullptr, setpoint, prevPwm, 1), 1500);
    EXPECT_EQ(setpoint, 1500);
    EXPECT_EQ(prevPwm, 1500);

    // Output rose one tick past the cruise max after the button check.
    prevPwm = CRUISE_MAX_PWM + CHILL_MODE_RAMP_RATE;
    EXPECT_EQ(cruiseOutputTick(true, nullptr, setpoint, prevPwm, 0), CRUISE_MAX_PWM);
}

// A setpoint written over BLE must reach the motor through the same ramp as
// the throttle lever, in both modes, up and down.
TEST(ThrottleTest, BleCruiseSetpointFollowsTheModeRamp) {
    for (uint8_t mode = 0; mode <= 1; mode++) {
        const int rate = (mode == 0) ? CHILL_MODE_RAMP_RATE : SPORT_MODE_RAMP_RATE;
        uint16_t setpoint = 0;
        int prevPwm = 1100;
        cruiseOutputTick(true, nullptr, setpoint, prevPwm, mode);

        const uint16_t up = 1600;
        const int first = cruiseOutputTick(false, &up, setpoint, prevPwm, mode);
        EXPECT_EQ(first, 1100 + rate) << "mode " << int(mode) << ": BLE setpoint stepped the output";
        int out = first;
        const int maxUp = cruiseTicks(200, setpoint, prevPwm, mode, &out);
        EXPECT_LE(maxUp, rate);
        EXPECT_EQ(out, 1600) << "setpoint must still be reached";

        const uint16_t down = ESC_MIN_PWM;
        const int firstDown = cruiseOutputTick(false, &down, setpoint, prevPwm, mode);
        EXPECT_EQ(firstDown, 1600 - rate * DECEL_MULTIPLIER);
        const int maxDown = cruiseTicks(200, setpoint, prevPwm, mode, &out);
        EXPECT_LE(maxDown, rate * DECEL_MULTIPLIER);
        EXPECT_EQ(out, ESC_MIN_PWM);
    }
}

// The throttle task applies the same range the BLE handler checks.
TEST(ThrottleTest, CruiseSetpointOutsideCruiseRangeIsIgnored) {
    EXPECT_TRUE(isCruiseSetpointAllowed(ESC_MIN_PWM));
    EXPECT_TRUE(isCruiseSetpointAllowed(CRUISE_MAX_PWM));
    EXPECT_FALSE(isCruiseSetpointAllowed(ESC_MIN_PWM - 1));
    EXPECT_FALSE(isCruiseSetpointAllowed(CRUISE_MAX_PWM + 1));
    EXPECT_FALSE(isCruiseSetpointAllowed(0));

    uint16_t setpoint = 0;
    int prevPwm = 1300;
    cruiseOutputTick(true, nullptr, setpoint, prevPwm, 1);
    for (uint16_t bad : {static_cast<uint16_t>(CRUISE_MAX_PWM + 1),
                         static_cast<uint16_t>(ESC_MAX_PWM),
                         static_cast<uint16_t>(ESC_DISARMED_PWM),
                         static_cast<uint16_t>(0xFFFF)}) {
        EXPECT_EQ(cruiseOutputTick(false, &bad, setpoint, prevPwm, 1), 1300) << bad;
        EXPECT_EQ(setpoint, 1300) << bad;
    }
}

// Changing performance mode while armed with the throttle off is deliberate
// (the BLE mode write is accepted in any state): the next tick uses the new
// mode's ramp and ceiling.
TEST(ThrottleTest, PerformanceModeChangeWhileArmedAtIdleTakesEffect) {
    int prevPwm = ESC_MIN_PWM;
    EXPECT_EQ(applyModeRampClamp(ESC_MIN_PWM, prevPwm, 0), ESC_MIN_PWM);
    EXPECT_EQ(applyModeRampClamp(ESC_MAX_PWM, prevPwm, 0), ESC_MIN_PWM + CHILL_MODE_RAMP_RATE);
    prevPwm = ESC_MIN_PWM;
    EXPECT_EQ(applyModeRampClamp(ESC_MAX_PWM, prevPwm, 1), ESC_MIN_PWM + SPORT_MODE_RAMP_RATE);
    int out = 0;
    for (int i = 0; i < 100; i++) out = applyModeRampClamp(ESC_MAX_PWM, prevPwm, 1);
    EXPECT_EQ(out, ESC_MAX_PWM);
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    RUN_ALL_TESTS();
    // Always return zero-code and allow PlatformIO to parse results
    return 0;
}
