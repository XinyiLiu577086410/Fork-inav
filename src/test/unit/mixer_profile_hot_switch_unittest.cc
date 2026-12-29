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

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "platform.h"

#if !defined(USE_AUTO_TRANSITION) || (MAX_MIXER_PROFILE_COUNT != 2)
#error "mixer_profile_hot_switch_unittest expects USE_AUTO_TRANSITION and MAX_MIXER_PROFILE_COUNT == 2"
#endif

#include "build/debug.h"
#include "common/axis.h"
#include "common/time.h"
#include "common/utils.h"
#include "config/feature.h"
#include "config/parameter_group.h"
#include "config/parameter_group_ids.h"
#include "fc/cli.h"
#include "fc/config.h"
#include "fc/fc_core.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/mixer_profile.h"
#include "flight/pid.h"
#include "flight/servos.h"
#include "navigation/navigation.h"
#include "navigation/navigation_private.h"
#include "sensors/pitotmeter.h"
#include "sensors/sensors.h"

void pgResetFn_mixerProfiles(mixerProfile_t *instance);

// Controllable test state
static timeMs_t fakeMillis = 0;
static bool fakeSensorsCalibrating = false;
static bool fakeMixerProfileModePresent = true;
static int mixerInitCalls = 0;
static int navigationUsePidsCalls = 0;

// PG storage needed by mixer_profile.c
systemConfig_t systemConfig_System = {};
systemConfig_t systemConfig_Copy = {};
pitotmeterConfig_t pitotmeterConfig_System = {};
pitotmeterConfig_t pitotmeterConfig_Copy = {};
navConfig_t navConfig_System = {};
navConfig_t navConfig_Copy = {};

// Runtime globals
uint32_t armingFlags = 0;
uint32_t stateFlags = 0;
uint32_t flightModeFlags = 0;
bool cliMode = false;
int32_t debug[DEBUG32_VALUE_COUNT] = {};
uint8_t debugMode = 0;
int16_t motor[MAX_SUPPORTED_MOTORS] = {};
int16_t servo[MAX_SUPPORTED_SERVOS] = {};
attitudeEulerAngles_t attitude = {};
navigationPosControl_t posControl = {};

// Stubs exercised by outputProfileHotSwitch() and mixerATUpdateState()
timeMs_t millis(void) { return fakeMillis; }
bool areSensorsCalibrating(void) { return fakeSensorsCalibrating; }

uint8_t getConfigMixerProfile(void)
{
    return systemConfig_System.current_mixer_profile_index;
}

bool setConfigMixerProfile(uint8_t profileIndex)
{
    if (profileIndex >= MAX_MIXER_PROFILE_COUNT) {
        return false;
    }
    systemConfig_System.current_mixer_profile_index = profileIndex;
    return true;
}

bool setConfigProfile(uint8_t profileIndex)
{
    UNUSED(profileIndex);
    return true;
}

void servosInit(void) {}
void mixerUpdateStateFlags(void)
{
    DISABLE_STATE(AIRPLANE);
    DISABLE_STATE(MULTIROTOR);
    DISABLE_STATE(FIXED_WING_LEGACY);
    if (currentMixerConfig.platformType == PLATFORM_AIRPLANE) {
        ENABLE_STATE(AIRPLANE);
        ENABLE_STATE(FIXED_WING_LEGACY);
    } else if (isMultirotorTypePlatform((flyingPlatformType_e)currentMixerConfig.platformType)) {
        ENABLE_STATE(MULTIROTOR);
    }
}
void mixerInit(void) { mixerInitCalls++; }
void pidInit(void) {}
bool pidInitFilters(void) { return true; }
void pidResetErrorAccumulators(void) {}
void schedulePidGainsUpdate(void) {}
void navigationUsePIDs(void) { navigationUsePidsCalls++; }

bool isModeActivationConditionPresent(boxId_e boxId)
{
    if (boxId == BOXMIXERPROFILE) {
        return fakeMixerProfileModePresent;
    }
    return false;
}

bool IS_RC_MODE_ACTIVE(boxId_e boxId)
{
    UNUSED(boxId);
    return false;
}

bool sensors(uint32_t mask) { UNUSED(mask); return false; }
bool feature(uint32_t mask) { UNUSED(mask); return false; }
bool pitotIsHealthy(void) { return false; }
bool pitotIsValid(void) { return false; }
float getAirspeedEstimate(void) { return 0.0f; }
bool navIsAirspeedEstimateValid(void) { return false; }
bool hasUsableTransitionAirspeed(float *airspeedCmS) { UNUSED(airspeedCmS); return false; }
uint8_t getMotorCount(void) { return 4; }
int getThrottleIdleValue(void) { return 1000; }
bool isMotorOutputEnabled(void) { return true; }
int32_t servoMixerGetVtolTransitionDebug(uint8_t slot) { UNUSED(slot); return 0; }
void servoMixerSetCarryoverOnNextLoad(bool enabled) { UNUSED(enabled); }
navigationFSMStateFlags_t navGetCurrentStateFlags(void) { return (navigationFSMStateFlags_t)0; }
pidType_e pidIndexGetType(pidIndex_e pidIndex) { UNUSED(pidIndex); return PID_TYPE_NONE; }
} // extern "C"

namespace {

class MixerProfileHotSwitchTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        fakeMillis = 1000;
        fakeSensorsCalibrating = false;
        fakeMixerProfileModePresent = true;
        mixerInitCalls = 0;
        navigationUsePidsCalls = 0;

        armingFlags = 0;
        stateFlags = 0;
        flightModeFlags = 0;
        cliMode = false;
        memset(&posControl, 0, sizeof(posControl));
        memset(&systemConfig_System, 0, sizeof(systemConfig_System));
        memset(&mixerProfileAT, 0, sizeof(mixerProfileAT));
        memset(motor, 0, sizeof(motor));
        memset(servo, 0, sizeof(servo));

        pgResetFn_mixerProfiles(mixerProfiles_SystemArray);
        mixerProfiles_SystemArray[0].mixer_config.platformType = PLATFORM_MULTIROTOR;
        mixerProfiles_SystemArray[0].mixer_config.switchTransitionTimer = 1; // 100 ms
        mixerProfiles_SystemArray[1].mixer_config.platformType = PLATFORM_AIRPLANE;
        mixerProfiles_SystemArray[1].mixer_config.switchTransitionTimer = 1; // 100 ms

        mixerConfigInit();
        mixerInitCalls = 0;
        navigationUsePidsCalls = 0;
    }
};

TEST_F(MixerProfileHotSwitchTest, SucceedsInIdleNavState)
{
    posControl.navState = NAV_STATE_IDLE;

    EXPECT_TRUE(outputProfileHotSwitch(1));
    EXPECT_EQ(currentMixerProfileIndex, 1);
    EXPECT_EQ(mixerInitCalls, 1);
    EXPECT_EQ(navigationUsePidsCalls, 1);
}

TEST_F(MixerProfileHotSwitchTest, SucceedsInMixerATInProgressNavState)
{
    posControl.navState = NAV_STATE_MIXERAT_IN_PROGRESS;

    EXPECT_TRUE(outputProfileHotSwitch(1));
    EXPECT_EQ(currentMixerProfileIndex, 1);
    EXPECT_EQ(mixerInitCalls, 1);
    EXPECT_EQ(navigationUsePidsCalls, 1);
}

TEST_F(MixerProfileHotSwitchTest, SucceedsInAltHoldInProgressNavState)
{
    posControl.navState = NAV_STATE_ALTHOLD_IN_PROGRESS;

    EXPECT_TRUE(outputProfileHotSwitch(1));
    EXPECT_EQ(currentMixerProfileIndex, 1);
    EXPECT_EQ(mixerInitCalls, 1);
    EXPECT_EQ(navigationUsePidsCalls, 1);
}

TEST_F(MixerProfileHotSwitchTest, SucceedsInFwToMcProtectionNavStates)
{
    const navigationFSMState_t allowedProtectionStates[] = {
        NAV_STATE_POSHOLD_3D_IN_PROGRESS,
        NAV_STATE_CRUISE_IN_PROGRESS,
        NAV_STATE_COURSE_HOLD_IN_PROGRESS,
    };

    for (navigationFSMState_t navState : allowedProtectionStates) {
        // Reset back to profile 0 via IDLE before each state check
        posControl.navState = NAV_STATE_IDLE;
        if (currentMixerProfileIndex != 0) {
            ASSERT_TRUE(outputProfileHotSwitch(0));
        }
        mixerInitCalls = 0;
        navigationUsePidsCalls = 0;

        posControl.navState = navState;
        EXPECT_TRUE(outputProfileHotSwitch(1)) << "Expected hot-switch allowed for navState=" << navState;
        EXPECT_EQ(currentMixerProfileIndex, 1);
        EXPECT_EQ(mixerInitCalls, 1);
        EXPECT_EQ(navigationUsePidsCalls, 1);
    }
}

TEST_F(MixerProfileHotSwitchTest, RejectsDisallowedNavStates)
{
    const navigationFSMState_t disallowedStates[] = {
        NAV_STATE_WAYPOINT_IN_PROGRESS,
        NAV_STATE_RTH_HEAD_HOME,
        NAV_STATE_RTH_LANDING,
        NAV_STATE_EMERGENCY_LANDING_IN_PROGRESS,
    };

    for (navigationFSMState_t navState : disallowedStates) {
        posControl.navState = navState;
        EXPECT_FALSE(outputProfileHotSwitch(1)) << "Expected rejection for navState=" << navState;
        EXPECT_EQ(currentMixerProfileIndex, 0);
        EXPECT_EQ(mixerInitCalls, 0);
        EXPECT_EQ(navigationUsePidsCalls, 0);
    }
}

TEST_F(MixerProfileHotSwitchTest, AutoTransitionFwToMcProtectionCompletesInPosholdCruiseCourseHold)
{
    const navigationFSMState_t protectionStates[] = {
        NAV_STATE_POSHOLD_3D_IN_PROGRESS,
        NAV_STATE_CRUISE_IN_PROGRESS,
        NAV_STATE_COURSE_HOLD_IN_PROGRESS,
    };

    for (navigationFSMState_t navState : protectionStates) {
        // Start armed in FW profile (index 1)
        memset(&mixerProfileAT, 0, sizeof(mixerProfileAT));
        posControl.navState = NAV_STATE_IDLE;
        if (currentMixerProfileIndex != 1) {
            ASSERT_TRUE(outputProfileHotSwitch(1));
        }
        ASSERT_TRUE(STATE(AIRPLANE));

        ENABLE_ARMING_FLAG(ARMED);
        posControl.navState = navState;

        EXPECT_FALSE(mixerATUpdateState(MIXERAT_REQUEST_FW_TO_MC_PROTECTION)) << "navState=" << navState;
        EXPECT_EQ(mixerProfileAT.phase, MIXERAT_PHASE_TRANSITIONING) << "navState=" << navState;
        EXPECT_EQ(currentMixerProfileIndex, 1) << "navState=" << navState;

        // Advance past the 100 ms timed transition so mixerATReadyForHotSwitch() triggers
        fakeMillis += 500;
        EXPECT_TRUE(mixerATUpdateState(MIXERAT_REQUEST_FW_TO_MC_PROTECTION)) << "navState=" << navState;

        EXPECT_FALSE(mixerATWasAborted()) << "navState=" << navState;
        EXPECT_TRUE(mixerProfileAT.hotSwitchDone) << "navState=" << navState;
        EXPECT_EQ(currentMixerProfileIndex, 0) << "navState=" << navState;
        EXPECT_TRUE(STATE(MULTIROTOR)) << "navState=" << navState;
    }
}

TEST_F(MixerProfileHotSwitchTest, AutoTransitionCompletesHotSwitchInAltHold)
{
    ENABLE_ARMING_FLAG(ARMED);
    posControl.navState = NAV_STATE_ALTHOLD_IN_PROGRESS;

    // Start manual MC -> FW transition in ALTHOLD
    EXPECT_FALSE(mixerATUpdateState(MIXERAT_REQUEST_MANUAL_TO_FW));
    EXPECT_EQ(mixerProfileAT.phase, MIXERAT_PHASE_TRANSITIONING);
    EXPECT_EQ(currentMixerProfileIndex, 0);

    // Advance past the 100 ms timed transition so mixerATReadyForHotSwitch() triggers
    fakeMillis += 500;
    EXPECT_TRUE(mixerATUpdateState(MIXERAT_REQUEST_MANUAL_TO_FW));

    EXPECT_FALSE(mixerATWasAborted());
    EXPECT_TRUE(mixerProfileAT.hotSwitchDone);
    EXPECT_EQ(currentMixerProfileIndex, 1);
    EXPECT_TRUE(STATE(AIRPLANE));
}

} // namespace
