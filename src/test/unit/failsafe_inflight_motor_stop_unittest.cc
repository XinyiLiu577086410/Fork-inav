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

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "platform.h"

#include "common/axis.h"
#include "common/maths.h"
#include "common/utils.h"

#include "config/feature.h"

#include "drivers/time.h"

#include "fc/fc_core.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/failsafe.h"
#include "flight/mixer.h"

#include "io/beeper.h"

#include "navigation/navigation.h"
#include "navigation/navigation_private.h"

#include "rx/rx.h"

#include "sensors/sensors.h"
}

#include "gtest/gtest.h"

extern "C" {

// Controllable stubs for failsafe.c dependencies
static timeMs_t fakeMillis = 0;
static bool fakeThrottleLow = false;
static bool fakeBoxFailsafe = false;
static bool fakeBoxArm = false;
static uint8_t fakeLaunchStatus = 0;
static rthState_e fakeRthState = RTH_IN_PROGRESS;
static emergLandState_e fakeEmergLandState = EMERG_LAND_IN_PROGRESS;
static int disarmCallCount = 0;
static disarmReason_e lastDisarmReason = DISARM_NONE;
static int activateForcedRthCallCount = 0;
static int abortForcedRthCallCount = 0;
static int activateForcedEmergLandingCallCount = 0;
static int abortForcedEmergLandingCallCount = 0;
static int16_t fakeRxChannels[4] = { PWM_RANGE_MIDDLE, PWM_RANGE_MIDDLE, PWM_RANGE_MIDDLE, 1500 };

uint32_t armingFlags = 0;
uint32_t flightModeFlags = 0;
uint32_t stateFlags = 0;
int16_t rcCommand[4] = { 0 };
navigationPosControl_t posControl;

timeMs_t millis(void)
{
    return fakeMillis;
}

bool feature(uint32_t mask)
{
    UNUSED(mask);
    return false;
}

bool sensors(uint32_t mask)
{
    UNUSED(mask);
    return false;
}

void beeper(beeperMode_e mode)
{
    UNUSED(mode);
}

void disarm(disarmReason_e disarmReason)
{
    disarmCallCount++;
    lastDisarmReason = disarmReason;
    DISABLE_ARMING_FLAG(ARMED);
}

int getThrottleIdleValue(void)
{
    return 1000;
}

bool throttleStickIsLow(void)
{
    return fakeThrottleLow;
}

int16_t rxGetChannelValue(unsigned channelNumber)
{
    if (channelNumber < 4) {
        return fakeRxChannels[channelNumber];
    }
    return PWM_RANGE_MIDDLE;
}

bool IS_RC_MODE_ACTIVE(boxId_e boxId)
{
    if (boxId == BOXFAILSAFE) {
        return fakeBoxFailsafe;
    }
    if (boxId == BOXARM) {
        return fakeBoxArm;
    }
    return false;
}

bool isWaypointMissionRTHActive(void)
{
    return false;
}

uint32_t calculateDistanceToDestination(const fpVector3_t *destinationPos)
{
    UNUSED(destinationPos);
    return 0;
}

void activateForcedRTH(void)
{
    activateForcedRthCallCount++;
}

void abortForcedRTH(void)
{
    abortForcedRthCallCount++;
}

rthState_e getStateOfForcedRTH(void)
{
    return fakeRthState;
}

void activateForcedEmergLanding(void)
{
    activateForcedEmergLandingCallCount++;
}

void abortForcedEmergLanding(void)
{
    abortForcedEmergLandingCallCount++;
}

emergLandState_e getStateOfForcedEmergLanding(void)
{
    return fakeEmergLandState;
}

uint8_t fixedWingLaunchStatus(void)
{
    return fakeLaunchStatus;
}

} // extern "C"

class FailsafeInflightMotorStopTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        // If a previous test left failsafe active, recover it cleanly before zeroing counters.
        if (failsafeIsActive()) {
            recoverFailsafeToIdle();
        }
        failsafeInit();
        failsafeReset();
        failsafeStartMonitoring();

        fakeMillis = 1000;
        fakeThrottleLow = false;
        fakeBoxFailsafe = false;
        fakeBoxArm = false;
        fakeLaunchStatus = 0;
        fakeRthState = RTH_IN_PROGRESS;
        fakeEmergLandState = EMERG_LAND_IN_PROGRESS;
        disarmCallCount = 0;
        lastDisarmReason = DISARM_NONE;
        activateForcedRthCallCount = 0;
        abortForcedRthCallCount = 0;
        activateForcedEmergLandingCallCount = 0;
        abortForcedEmergLandingCallCount = 0;
        fakeRxChannels[ROLL] = PWM_RANGE_MIDDLE;
        fakeRxChannels[PITCH] = PWM_RANGE_MIDDLE;
        fakeRxChannels[YAW] = PWM_RANGE_MIDDLE;
        fakeRxChannels[THROTTLE] = 1500;

        armingFlags = 0;
        flightModeFlags = 0;
        stateFlags = 0;
        memset(rcCommand, 0, sizeof(rcCommand));
        memset(&posControl, 0, sizeof(posControl));

        failsafeConfigMutable()->failsafe_delay = 5;
        failsafeConfigMutable()->failsafe_recovery_delay = 5;
        failsafeConfigMutable()->failsafe_off_delay = 200; // 20s
        failsafeConfigMutable()->failsafe_throttle_low_delay = 50; // 5s
        failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_RTH;
        failsafeConfigMutable()->failsafe_stick_motion_threshold = 0;
        failsafeConfigMutable()->failsafe_min_distance = 0;
        failsafeConfigMutable()->failsafe_min_distance_procedure = FAILSAFE_PROCEDURE_DROP_IT;
        failsafeConfigMutable()->failsafe_mission_delay = 0;

        failsafeReset();
    }

    void establishRxLinkAndArm()
    {
        failsafeOnValidDataFailed();
        fakeMillis += PERIOD_RXDATA_RECOVERY + failsafeConfig()->failsafe_recovery_delay * MILLIS_PER_TENTH_SECOND + 10;
        failsafeOnValidDataReceived();
        ASSERT_TRUE(failsafeIsReceivingRxData());

        ENABLE_ARMING_FLAG(ARMED | WAS_EVER_ARMED);
        failsafeUpdateState();
        ASSERT_EQ(FAILSAFE_IDLE, failsafePhase());
        ASSERT_FALSE(failsafeIsActive());
    }

    void loseRxLink()
    {
        fakeMillis += PERIOD_RXDATA_FAILURE + failsafeConfig()->failsafe_delay * MILLIS_PER_TENTH_SECOND + 10;
        failsafeOnValidDataFailed();
        ASSERT_FALSE(failsafeIsReceivingRxData());
    }

    void recoverRxLink()
    {
        fakeMillis += PERIOD_RXDATA_RECOVERY + failsafeConfig()->failsafe_recovery_delay * MILLIS_PER_TENTH_SECOND + 10;
        // Tick failsafe while link is still down so receivingRxDataPeriod tracks actual link-down end
        failsafeUpdateState();
        failsafeOnValidDataReceived();
        ASSERT_TRUE(failsafeIsReceivingRxData());
    }

    void recoverFailsafeToIdle()
    {
        fakeBoxFailsafe = false;
        fakeBoxArm = false;
        recoverRxLink();
        fakeMillis += PERIOD_OF_30_SECONDS + 1000;
        failsafeOnValidDataReceived();
        failsafeUpdateState();
    }
};

TEST_F(FailsafeInflightMotorStopTest, EmergLandIdleFallbackEnforcesThreeSecondReArmLockout)
{
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;
    failsafeReset();
    establishRxLinkAndArm();

    // Emergency landing cannot run / was aborted immediately
    fakeEmergLandState = EMERG_LAND_IDLE;

    loseRxLink();
    failsafeUpdateState();

    // Must have fallen back to DROP_IT -> LANDED -> RX_LOSS_MONITORING
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, disarmCallCount);
    EXPECT_EQ(DISARM_FAILSAFE, lastDisarmReason);
    EXPECT_TRUE(ARMING_FLAG(ARMING_DISABLED_FAILSAFE_SYSTEM));
    EXPECT_EQ(1, abortForcedEmergLandingCallCount);

    // Recover RX link with BOXARM off; receivingRxDataPeriod starts from the last
    // tick while link was down (when FAILSAFE_LANDED ran) or updated until link up.
    recoverRxLink();
    const timeMs_t linkRecoveredAt = fakeMillis;
    failsafeUpdateState();
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_TRUE(ARMING_FLAG(ARMING_DISABLED_FAILSAFE_SYSTEM));

    // Must remain locked out for the full 3 seconds (not bypassed by preset == 0)
    fakeMillis = linkRecoveredAt + 1;
    failsafeOnValidDataReceived();
    failsafeUpdateState();
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_TRUE(ARMING_FLAG(ARMING_DISABLED_FAILSAFE_SYSTEM));

    fakeMillis = linkRecoveredAt + PERIOD_OF_3_SECONDS - 100;
    failsafeOnValidDataReceived();
    failsafeUpdateState();
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_TRUE(ARMING_FLAG(ARMING_DISABLED_FAILSAFE_SYSTEM));

    // Once > 3 seconds of valid RX data has elapsed, lockout clears
    fakeMillis = linkRecoveredAt + PERIOD_OF_3_SECONDS + 100;
    failsafeOnValidDataReceived();
    failsafeUpdateState();
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_FALSE(ARMING_FLAG(ARMING_DISABLED_FAILSAFE_SYSTEM));
}

TEST_F(FailsafeInflightMotorStopTest, RthIdleToEmergLandIdleFallbackEnforcesThreeSecondLockout)
{
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_RTH;
    failsafeReset();
    establishRxLinkAndArm();

    fakeRthState = RTH_IDLE;
    fakeEmergLandState = EMERG_LAND_IDLE;

    loseRxLink();
    failsafeUpdateState();

    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, disarmCallCount);
    EXPECT_TRUE(ARMING_FLAG(ARMING_DISABLED_FAILSAFE_SYSTEM));

    recoverRxLink();
    const timeMs_t linkRecoveredAt = fakeMillis;
    failsafeUpdateState();
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_TRUE(ARMING_FLAG(ARMING_DISABLED_FAILSAFE_SYSTEM));

    fakeMillis = linkRecoveredAt + PERIOD_OF_3_SECONDS - 100;
    failsafeOnValidDataReceived();
    failsafeUpdateState();
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_TRUE(ARMING_FLAG(ARMING_DISABLED_FAILSAFE_SYSTEM));

    fakeMillis = linkRecoveredAt + PERIOD_OF_3_SECONDS + 100;
    failsafeOnValidDataReceived();
    failsafeUpdateState();
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_FALSE(ARMING_FLAG(ARMING_DISABLED_FAILSAFE_SYSTEM));
}

TEST_F(FailsafeInflightMotorStopTest, InflightFwAutolandMotorStopDoesNotJustDisarm)
{
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_RTH;
    failsafeReset();
    establishRxLinkAndArm();

    // Simulate FW autoland glide/flare requesting motor stop while airborne
    ENABLE_FLIGHT_MODE(NAV_FW_AUTOLAND);
    ENABLE_STATE(NAV_MOTOR_STOP_OR_IDLE);

    loseRxLink();
    failsafeUpdateState();

    // Must NOT JustDisarm in flight; should run configured RTH procedure
    EXPECT_EQ(FAILSAFE_RETURN_TO_HOME, failsafePhase());
    EXPECT_EQ(0, disarmCallCount);
    EXPECT_TRUE(ARMING_FLAG(ARMED));
    EXPECT_EQ(1, activateForcedRthCallCount);
}

TEST_F(FailsafeInflightMotorStopTest, InflightSoaringMotorStopDoesNotJustDisarm)
{
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_RTH;
    failsafeReset();
    establishRxLinkAndArm();

    // Simulate soaring mode motor stop while airborne
    ENABLE_FLIGHT_MODE(SOARING_MODE);
    ENABLE_STATE(NAV_MOTOR_STOP_OR_IDLE);

    loseRxLink();
    failsafeUpdateState();

    EXPECT_EQ(FAILSAFE_RETURN_TO_HOME, failsafePhase());
    EXPECT_EQ(0, disarmCallCount);
    EXPECT_TRUE(ARMING_FLAG(ARMED));
    EXPECT_EQ(1, activateForcedRthCallCount);
}

TEST_F(FailsafeInflightMotorStopTest, PostThrowLaunchDetectedDoesNotJustDisarm)
{
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_RTH;
    failsafeReset();
    establishRxLinkAndArm();

    // Launch has been detected (plane already thrown), motor still stopped
    ENABLE_FLIGHT_MODE(NAV_LAUNCH_MODE);
    ENABLE_STATE(NAV_MOTOR_STOP_OR_IDLE);
    fakeLaunchStatus = FW_LAUNCH_DETECTED;

    loseRxLink();
    failsafeUpdateState();

    EXPECT_EQ(FAILSAFE_RETURN_TO_HOME, failsafePhase());
    EXPECT_EQ(0, disarmCallCount);
    EXPECT_TRUE(ARMING_FLAG(ARMED));
    EXPECT_EQ(1, activateForcedRthCallCount);
}

TEST_F(FailsafeInflightMotorStopTest, PostThrowLaunchMotorDelayDoesNotJustDisarm)
{
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_RTH;
    failsafeReset();
    establishRxLinkAndArm();

    // Post-throw motor delay (FW_LAUNCH_STATE_MOTOR_DELAY == FW_LAUNCH_DETECTED + 1)
    ENABLE_FLIGHT_MODE(NAV_LAUNCH_MODE);
    ENABLE_STATE(NAV_MOTOR_STOP_OR_IDLE);
    fakeLaunchStatus = FW_LAUNCH_DETECTED + 1;

    loseRxLink();
    failsafeUpdateState();

    EXPECT_EQ(FAILSAFE_RETURN_TO_HOME, failsafePhase());
    EXPECT_EQ(0, disarmCallCount);
    EXPECT_TRUE(ARMING_FLAG(ARMED));
    EXPECT_EQ(1, activateForcedRthCallCount);
}

TEST_F(FailsafeInflightMotorStopTest, WaitingForLaunchOnGroundStillJustDisarms)
{
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_RTH;
    failsafeReset();
    establishRxLinkAndArm();

    // Still on the ground waiting for throw detection (status < FW_LAUNCH_DETECTED)
    ENABLE_FLIGHT_MODE(NAV_LAUNCH_MODE);
    ENABLE_STATE(NAV_MOTOR_STOP_OR_IDLE);
    fakeLaunchStatus = FW_LAUNCH_DETECTED - 1; // FW_LAUNCH_STATE_WAIT_DETECTION

    loseRxLink();
    failsafeUpdateState();

    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, disarmCallCount);
    EXPECT_EQ(DISARM_FAILSAFE, lastDisarmReason);
    EXPECT_FALSE(ARMING_FLAG(ARMED));
    EXPECT_TRUE(ARMING_FLAG(ARMING_DISABLED_FAILSAFE_SYSTEM));
    EXPECT_EQ(0, activateForcedRthCallCount);
}
