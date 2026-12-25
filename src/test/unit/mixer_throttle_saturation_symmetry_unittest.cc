/*
 * This file is part of INAV.
 *
 * INAV is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * INAV is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with INAV.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "gtest/gtest.h"

extern "C" {
    #include <stdbool.h>
    #include <stdint.h>
    #include <string.h>

    #include "build/debug.h"
    #include "common/time.h"
    #include "config/feature.h"
    #include "config/parameter_group.h"
    #include "config/parameter_group_ids.h"
    #include "fc/config.h"
    #include "fc/rc_controls.h"
    #include "fc/runtime_config.h"
    #include "flight/mixer.h"
    #include "flight/mixer_profile.h"
    #include "flight/pid.h"
    #include "io/beeper.h"
    #include "navigation/navigation.h"
    #include "programming/logic_condition.h"
    #include "rx/rx.h"
    #include "sensors/battery.h"
}

extern "C" {
    PG_REGISTER_ARRAY(mixerProfile_t, MAX_MIXER_PROFILE_COUNT, mixerProfiles, PG_MIXER_PROFILE, 1);
    PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);

    void pgResetFn_batteryProfiles(batteryProfile_t *instance);

    mixerConfig_t currentMixerConfig;
    bool isMixerTransitionMixing = false;

    uint32_t stateFlags = 0;
    uint32_t flightModeFlags = 0;
    uint32_t armingFlags = 0;

    int16_t rcCommand[4] = {};
    int16_t axisPID[FLIGHT_DYNAMICS_INDEX_COUNT] = {};

    uint64_t logicConditionsGlobalFlags = 0;
    int logicConditionValuesByType[LOGIC_CONDITION_LAST] = {};

    systemConfig_t systemConfig_System = {};
    systemConfig_t systemConfig_Copy = {};
    navConfig_t navConfig_System = {};
    navConfig_t navConfig_Copy = {};

    int32_t debug[DEBUG32_VALUE_COUNT] = {};
    uint8_t debugMode = 0;
    simulatorData_t simulatorData = {};
}

typedef int navigationFSMStateFlags_t;
typedef struct navigationPosControl_s {
    int navState;
} navigationPosControl_t;

extern "C" {
    navigationPosControl_t posControl = {};

    bool feature(uint32_t mask)
    {
        (void)mask;
        return false;
    }

    bool setConfigProfile(uint8_t profileIndex)
    {
        (void)profileIndex;
        return true;
    }

    timeMs_t millis(void) { return 0; }
    timeUs_t micros(void) { return 0; }
    void delay(timeMs_t ms) { (void)ms; }

    bool failsafeIsActive(void) { return false; }
    void beeper(beeperMode_e mode) { (void)mode; }

    uint16_t adcGetChannel(uint8_t channel) { (void)channel; return 0; }
    uint16_t fakeBattSensorGetVBat(void) { return 0; }
    uint16_t fakeBattSensorGetAmerperage(void) { return 0; }

    navigationFSMStateFlags_t navGetCurrentStateFlags(void) { return 0; }
    bool throttleStickIsLow(void) { return false; }

    bool navigationRequiresAutoThrottleMode(void) { return false; }
    bool navigationIsFlyingAutonomousMode(void) { return false; }
    bool isFixedwingAutoSpeedActive(void) { return false; }
    bool navigationIsExecutingAnEmergencyLanding(void) { return false; }
    int16_t rxGetChannelValue(unsigned channelNumber) { (void)channelNumber; return 1500; }

    float getThrottleScale(float globalThrottleScale) { return globalThrottleScale; }

    float getFlightTime(void) { return 0.0f; }
    uint32_t getFlyingEnergy(void) { return 0; }
    uint32_t getTotalTravelDistance(void) { return 0; }
}

namespace {

constexpr int16_t kMinCommand = 1000;
constexpr int16_t kMaxThrottle = 2000;
constexpr float kThrottleIdlePercent = 8.0f;
constexpr int16_t kThrottleMin = 1080; // 1000 + (2000 - 1000) * 8% = 1080, range = 920

class MixerThrottleSaturationSymmetryTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        stateFlags = 0;
        flightModeFlags = 0;
        armingFlags = ARMED;
        memset(rcCommand, 0, sizeof(rcCommand));
        memset(axisPID, 0, sizeof(axisPID));
        memset(&currentMixerConfig, 0, sizeof(currentMixerConfig));
        memset(&systemConfig_System, 0, sizeof(systemConfig_System));
        memset(mixerProfilesMutable(0), 0, sizeof(mixerProfile_t));

        motorConfigMutable()->mincommand = kMinCommand;

        pgResetFn_batteryProfiles(*batteryProfiles_array());
        batteryProfile_t *bp = batteryProfilesMutable(0);
        bp->motor.throttleIdle = kThrottleIdlePercent;
        bp->motor.throttleScale = 1.0f;
        bp->motor.throttleRateLimiter = 0;
        currentBatteryProfile = bp;

        currentMixerConfig.platformType = PLATFORM_MULTIROTOR;
        currentMixerConfig.motorstopOnLow = false;

        // Symmetric 4-motor quad roll mixer: motors 0,1 = +roll, motors 2,3 = -roll
        motorMixer_t *mm = mixerProfilesMutable(0)->MotorMixers;
        mm[0] = { 1.0f, +1.0f, 0.0f, 0.0f };
        mm[1] = { 1.0f, +1.0f, 0.0f, 0.0f };
        mm[2] = { 1.0f, -1.0f, 0.0f, 0.0f };
        mm[3] = { 1.0f, -1.0f, 0.0f, 0.0f };

        mixerInit();
        ASSERT_EQ(kThrottleMin, getThrottleIdleValue());
        ASSERT_EQ(kMaxThrottle, getMaxThrottle());
        ASSERT_EQ(4, getMotorCount());
    }

    void runMix(int16_t throttle, int16_t rollPid, int16_t &highSide, int16_t &lowSide)
    {
        rcCommand[THROTTLE] = throttle;
        axisPID[ROLL] = rollPid;
        axisPID[PITCH] = 0;
        axisPID[YAW] = 0;
        mixTable(0.001f);
        ASSERT_EQ(motor[0], motor[1]);
        ASSERT_EQ(motor[2], motor[3]);
        highSide = motor[0];
        lowSide = motor[2];
    }
};

TEST_F(MixerThrottleSaturationSymmetryTest, MotorMixRangeAboveOneIsSymmetricAtTopAndBottomThrottle)
{
    // rpyMix = +/-600 -> rpyMixRange = 1200, motorMixRange = 1200.0f/920.0f > 1.0 -> scaled rpyMix = +/-459
    // throttleClipMargin = 920/2 - floor(920 * 0.33 / 2) = 460 - 151 = 309
    // throttleMin = 1080 + 309 = 1389, throttleMax = 2000 - 309 = 1691
    int16_t lowThrHighMotor = 0, lowThrLowMotor = 0;
    runMix(kThrottleMin, 600, lowThrHighMotor, lowThrLowMotor);

    int16_t highThrHighMotor = 0, highThrLowMotor = 0;
    runMix(kMaxThrottle, 600, highThrHighMotor, highThrLowMotor);

    EXPECT_EQ(kThrottleMin, lowThrLowMotor);
    EXPECT_EQ(1848, lowThrHighMotor);

    EXPECT_EQ(kMaxThrottle, highThrHighMotor);
    EXPECT_EQ(1232, highThrLowMotor);

    // Exact mirror symmetry: authority spread at full throttle equals authority spread at idle throttle
    EXPECT_EQ(lowThrHighMotor - lowThrLowMotor, highThrHighMotor - highThrLowMotor);
}

TEST_F(MixerThrottleSaturationSymmetryTest, MotorMixRangeBelowOneAboveClipMarginIsSymmetric)
{
    // rpyMix = +/-400 -> rpyMixRange = 800 <= 920 (else branch), rpyMixRange/2 = 400 > 309
    // throttleMin = MIN(1480, 1389) = 1389, throttleMax = MAX(1600, 1691) = 1691
    int16_t lowThrHighMotor = 0, lowThrLowMotor = 0;
    runMix(kThrottleMin, 400, lowThrHighMotor, lowThrLowMotor);

    int16_t highThrHighMotor = 0, highThrLowMotor = 0;
    runMix(kMaxThrottle, 400, highThrHighMotor, highThrLowMotor);

    EXPECT_EQ(kThrottleMin, lowThrLowMotor);
    EXPECT_EQ(1789, lowThrHighMotor);

    EXPECT_EQ(kMaxThrottle, highThrHighMotor);
    EXPECT_EQ(1291, highThrLowMotor);

    EXPECT_EQ(lowThrHighMotor - lowThrLowMotor, highThrHighMotor - highThrLowMotor);
}

TEST_F(MixerThrottleSaturationSymmetryTest, MotorMixRangeBelowOneModerateRpyIsSymmetric)
{
    // rpyMix = +/-200 -> rpyMixRange = 400 <= 920 (else branch), rpyMixRange/2 = 200 < 309
    // throttleMin = MIN(1280, 1389) = 1280, throttleMax = MAX(1800, 1691) = 1800
    // Previously throttleMax used mutated throttleMin (1280 + 460 + 151.8 = 1891), clipping roll authority!
    int16_t lowThrHighMotor = 0, lowThrLowMotor = 0;
    runMix(kThrottleMin, 200, lowThrHighMotor, lowThrLowMotor);

    int16_t highThrHighMotor = 0, highThrLowMotor = 0;
    runMix(kMaxThrottle, 200, highThrHighMotor, highThrLowMotor);

    EXPECT_EQ(kThrottleMin, lowThrLowMotor);
    EXPECT_EQ(1480, lowThrHighMotor);

    EXPECT_EQ(kMaxThrottle, highThrHighMotor);
    EXPECT_EQ(1600, highThrLowMotor);

    EXPECT_EQ(400, lowThrHighMotor - lowThrLowMotor);
    EXPECT_EQ(400, highThrHighMotor - highThrLowMotor);
}

TEST_F(MixerThrottleSaturationSymmetryTest, MidThrottleWithinBoundsIsUnclipped)
{
    const int16_t midThrottle = (kThrottleMin + kMaxThrottle) / 2; // 1540
    int16_t highMotor = 0, lowMotor = 0;
    runMix(midThrottle, 200, highMotor, lowMotor);

    EXPECT_EQ(midThrottle + 200, highMotor);
    EXPECT_EQ(midThrottle - 200, lowMotor);
}

} // namespace
