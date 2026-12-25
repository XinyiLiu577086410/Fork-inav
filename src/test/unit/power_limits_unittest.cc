/*
 * This file is part of INAV.
 *
 * INAV is free software: you can redistribute it and/or modify this software
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option) any
 * later version.
 *
 * INAV is distributed in the hope that it will be useful, but WITHOUT ANY
 * WARRANTY; without even the implied warranty of FITNESS FOR A PARTICULAR
 * PURPOSE. See the GNU General Public License for more details.
 */

#include "gtest/gtest.h"

#include <cmath>

extern "C" {
    #include <stdbool.h>
    #include <stdint.h>
    #include <string.h>

    #include "common/filter.h"
    #include "common/maths.h"
    #include "common/time.h"
    #include "config/parameter_group.h"
    #include "config/parameter_group_ids.h"
    #include "flight/power_limits.h"
    #include "rx/rx.h"
    #include "sensors/battery.h"
}

static timeUs_t g_nowUs = 1000000;
static int16_t g_amperage = 0;
static int16_t g_amperageSample = 0;
static uint16_t g_voltageSample = 1600;
static int32_t g_power = 0;

extern "C" {
    const batteryProfile_t *currentBatteryProfile = nullptr;
    extern const powerLimitsConfig_t pgResetTemplate_powerLimitsConfig;

    timeUs_t micros(void) { return g_nowUs; }
    int16_t getAmperage(void) { return g_amperage; }
    int16_t getAmperageSample(void) { return g_amperageSample; }
    uint16_t getBatteryVoltageSample(void) { return g_voltageSample; }
    int32_t getPower(void) { return g_power; }
}

namespace {

class PowerLimitsTest : public ::testing::Test {
protected:
    batteryProfile_t profile;

    void SetUp() override
    {
        memset(&profile, 0, sizeof(profile));
        currentBatteryProfile = &profile;

        *powerLimitsConfigMutable() = pgResetTemplate_powerLimitsConfig;
        powerLimitsConfigMutable()->piP = 100;
        powerLimitsConfigMutable()->piI = 100;
        powerLimitsConfigMutable()->attnFilterCutoff = 100.0f;

        g_nowUs = 1000000;
        g_amperage = 0;
        g_amperageSample = 0;
        g_voltageSample = 1600;
        g_power = 0;
    }
};

TEST_F(PowerLimitsTest, BurstEqualContinuousWithFalldownDoesNotDisableLimiting)
{
    profile.powerLimits.continuousCurrent = 100;       // 10 A
    profile.powerLimits.burstCurrent = 100;            // == continuous
    profile.powerLimits.burstCurrentTime = 50;         // 5 s
    profile.powerLimits.burstCurrentFalldownTime = 20; // 2 s

    profile.powerLimits.continuousPower = 1000;        // 100 W
    profile.powerLimits.burstPower = 500;              // 0 < burst < continuous -> clamped to 1000
    profile.powerLimits.burstPowerTime = 50;
    profile.powerLimits.burstPowerFalldownTime = 20;

    powerLimiterInit();

    EXPECT_EQ(1000u, profile.powerLimits.burstPower);
    EXPECT_EQ(1000u, powerLimiterGetActiveCurrentLimit());
    EXPECT_EQ(10000u, powerLimiterGetActivePowerLimit());

    g_amperage = 1500;
    g_power = 15000;
    currentLimiterUpdate(10000);
    powerLimiterUpdate(10000);

    EXPECT_EQ(1000u, powerLimiterGetActiveCurrentLimit());
    EXPECT_EQ(10000u, powerLimiterGetActivePowerLimit());

    const float remaining = powerLimiterGetRemainingBurstTime();
    EXPECT_TRUE(std::isfinite(remaining));
    EXPECT_FLOAT_EQ(0.0f, remaining);
}

TEST_F(PowerLimitsTest, BurstZeroDisablesBurstWithoutUnderflow)
{
    profile.powerLimits.continuousCurrent = 100;       // 10 A
    profile.powerLimits.burstCurrent = 0;              // burst disabled
    profile.powerLimits.burstCurrentTime = 50;
    profile.powerLimits.burstCurrentFalldownTime = 10;

    profile.powerLimits.continuousPower = 1000;        // 100 W
    profile.powerLimits.burstPower = 0;                // burst disabled
    profile.powerLimits.burstPowerTime = 50;
    profile.powerLimits.burstPowerFalldownTime = 10;

    powerLimiterInit();

    EXPECT_EQ(0u, profile.powerLimits.burstCurrent);
    EXPECT_EQ(0u, profile.powerLimits.burstPower);
    EXPECT_EQ(1000u, powerLimiterGetActiveCurrentLimit());
    EXPECT_EQ(10000u, powerLimiterGetActivePowerLimit());

    g_amperage = 2000;
    g_power = 20000;
    currentLimiterUpdate(10000);
    powerLimiterUpdate(10000);

    EXPECT_EQ(1000u, powerLimiterGetActiveCurrentLimit());
    EXPECT_EQ(10000u, powerLimiterGetActivePowerLimit());

    const float remaining = powerLimiterGetRemainingBurstTime();
    EXPECT_TRUE(std::isfinite(remaining));
    EXPECT_FLOAT_EQ(0.0f, remaining);
}

TEST_F(PowerLimitsTest, PowerFalldownUsesPowerFalldownTimeNotCurrentFalldownTime)
{
    // Current falldown is 0, power falldown is 2.0 s (20 ds)
    profile.powerLimits.continuousCurrent = 0;
    profile.powerLimits.burstCurrent = 0;
    profile.powerLimits.burstCurrentTime = 0;
    profile.powerLimits.burstCurrentFalldownTime = 0;

    profile.powerLimits.continuousPower = 1000;        // 100 W (10000 cW)
    profile.powerLimits.burstPower = 2000;             // 200 W (20000 cW)
    profile.powerLimits.burstPowerTime = 50;           // 5.0 s -> reserve = 5e10 cW.us
    profile.powerLimits.burstPowerFalldownTime = 20;   // 2.0 s -> falldown = 2e10 cW.us

    powerLimiterInit();
    EXPECT_EQ(20000u, powerLimiterGetActivePowerLimit());
    EXPECT_NEAR(5.0f, powerLimiterGetRemainingBurstTime(), 1e-4f);

    // Draw 20000 cW (10000 cW over continuous) for 4.0 s -> 1.0 s reserve left (half of 2.0 s falldown)
    g_power = 20000;
    for (int i = 0; i < 400; i++) {
        powerLimiterUpdate(10000); // 10 ms * 400 = 4.0 s
    }

    EXPECT_NEAR(1.0f, powerLimiterGetRemainingBurstTime(), 1e-3f);
    // Midpoint of falldown ramp between 10000 cW and 20000 cW is 15000 cW
    EXPECT_NEAR(15000.0, (double)powerLimiterGetActivePowerLimit(), 50.0);
}

TEST_F(PowerLimitsTest, PowerWithoutFalldownNotBrokenByCurrentFalldown)
{
    // Current falldown is non-zero, power falldown is 0
    profile.powerLimits.continuousCurrent = 100;
    profile.powerLimits.burstCurrent = 200;
    profile.powerLimits.burstCurrentTime = 50;
    profile.powerLimits.burstCurrentFalldownTime = 20;

    profile.powerLimits.continuousPower = 1000;
    profile.powerLimits.burstPower = 2000;
    profile.powerLimits.burstPowerTime = 50;
    profile.powerLimits.burstPowerFalldownTime = 0;

    powerLimiterInit();
    g_power = 20000;
    powerLimiterUpdate(10000);

    // Must remain at burst power (20000 cW), NOT NaN/0 from scaling against burstPowerReserveFalldown == 0
    EXPECT_EQ(20000u, powerLimiterGetActivePowerLimit());
}

TEST_F(PowerLimitsTest, ApplyWithZeroVoltageDoesNotDivideByZero)
{
    profile.powerLimits.continuousCurrent = 0;
    profile.powerLimits.continuousPower = 1000; // 100 W
    profile.powerLimits.burstPower = 0;

    powerLimiterInit();

    g_voltageSample = 0;
    g_amperageSample = 3000;
    g_power = 0;

    int16_t throttle = 1800;
    powerLimiterApply(&throttle);
    g_nowUs += 2000;
    powerLimiterApply(&throttle);

    EXPECT_EQ(1800, throttle);
    EXPECT_FALSE(powerLimiterIsLimitingPower());
}

TEST_F(PowerLimitsTest, ApplyLargeNegativeOverPowerDoesNotOverflowInt32)
{
    // Case 1: overPower = -15000 cW, piI = 400, callTimeDelta = 2000 us
    // In int32: -15000 * 400 * 2000 = -12,000,000,000 wraps to +884,901,888 (positive!),
    // which used to wind up the integrator at idle and cut throttle.
    profile.powerLimits.continuousPower = 1500; // 150 W -> 15000 cW
    profile.powerLimits.burstPower = 0;
    powerLimitsConfigMutable()->piI = 400;
    powerLimitsConfigMutable()->piP = 100;

    powerLimiterInit();

    g_voltageSample = 1600; // 16 V
    g_amperageSample = 0;
    g_power = 0;

    int16_t throttle = 1800;
    for (int i = 0; i < 20; i++) {
        throttle = 1800;
        powerLimiterApply(&throttle);
        g_nowUs += 2000;
    }
    EXPECT_EQ(1800, throttle);
    EXPECT_FALSE(powerLimiterIsLimitingPower());

    // Case 2: overPower = -50000 cW at looptime = 2000 us, piI = 400
    // First engage limiting with overpower, then drop to 0 W (overPower = -50000 cW)
    // and verify the integrator cleanly unwinds to 0 without int32 wraparound.
    profile.powerLimits.continuousPower = 5000; // 500 W -> 50000 cW
    profile.powerLimits.burstPower = 0;
    powerLimiterInit();

    // Prime lastCallTimestamp, then apply overpower (40 A * 16 V = 640 W = 64000 cW -> +14000 cW)
    g_amperageSample = 4000;
    g_power = 64000;
    throttle = 1800;
    powerLimiterApply(&throttle);
    for (int i = 0; i < 50; i++) {
        g_nowUs += 2000;
        throttle = 1800;
        powerLimiterApply(&throttle);
    }
    ASSERT_LT(throttle, 1800);
    ASSERT_TRUE(powerLimiterIsLimitingPower());

    // Now drop draw to 0 W -> overPower = -50000 cW.
    // Expected integrator step = -50000 * 400 * 2000 / 1600 * 2e-5 = -500 per 2 ms step,
    // so within a few steps the attenuation must unwind completely and stop limiting.
    g_amperageSample = 0;
    g_power = 0;
    for (int i = 0; i < 20; i++) {
        g_nowUs += 2000;
        throttle = 1800;
        powerLimiterApply(&throttle);
    }
    EXPECT_EQ(1800, throttle);
    EXPECT_FALSE(powerLimiterIsLimitingPower());
}

TEST_F(PowerLimitsTest, RemainingBurstTimeWhenAllDisabledIsZeroNotNaN)
{
    powerLimiterInit();
    const float remaining = powerLimiterGetRemainingBurstTime();
    EXPECT_TRUE(std::isfinite(remaining));
    EXPECT_FLOAT_EQ(0.0f, remaining);
}

} // namespace
