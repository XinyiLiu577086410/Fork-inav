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

#include <cmath>
#include <cstdint>
#include <cstring>

#include "gtest/gtest.h"
#include "unittest_macros.h"

extern "C" {
#define _Static_assert static_assert

#include "platform.h"

#include "common/axis.h"
#include "common/fp_pid.h"
#include "common/maths.h"

#include "drivers/time.h"

#include "fc/config.h"
#include "fc/control_profile.h"
#include "fc/fc_core.h"
#include "fc/rc_controls.h"
#include "fc/rc_curves.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"

#include "navigation/navigation.h"
#include "navigation/navigation_private.h"
#include "navigation/navigation_vtol_mc_protection.h"

#include "rx/rx.h"

#include "sensors/acceleration.h"
#include "sensors/battery.h"
#include "sensors/gyro.h"
#include "sensors/sensors.h"

#undef _Static_assert

// Function under test from navigation/navigation_multicopter.c
void updatePositionVelocityController_MC(const float maxSpeed);

// Controllable test state
static navigationFSMStateFlags_t fakeNavStateFlags;
static bool fakeHoldPositionActive;

// Globals referenced by navigation/navigation_multicopter.c
uint32_t armingFlags;
uint32_t flightModeFlags;
uint32_t stateFlags;
int16_t rcCommand[4];
navigationPosControl_t posControl;
multicopterPosXyCoefficients_t multicopterPosXyCoefficients;
fpVector3_t imuMeasuredAccelBF;
attitudeEulerAngles_t attitude;
navConfig_t navConfig_System;
pidProfile_t pidProfile_System;
pidProfile_t *pidProfile_ProfileCurrent = &pidProfile_System;
batteryProfile_t batteryProfile_System;
const batteryProfile_t *currentBatteryProfile = &batteryProfile_System;
controlConfig_t controlConfig_System;
const controlConfig_t *currentControlProfile = &controlConfig_System;
rxConfig_t rxConfig_System;
reversibleMotorsConfig_t reversibleMotorsConfig_System;
failsafeConfig_t failsafeConfig_System;
rcControlsConfig_t rcControlsConfig_System;
navSystemStatus_t NAV_Status;
int16_t navDesiredVelocity[3];
acc_t acc;

float averageAbsGyroRates(void)
{
    return 0.0f;
}

void disarm(disarmReason_e disarmReason)
{
    UNUSED(disarmReason);
}

float getDesiredClimbRate(float targetAltitude, timeDelta_t deltaMicros)
{
    UNUSED(targetAltitude);
    UNUSED(deltaMicros);
    return 0.0f;
}

uint16_t getMaxThrottle(void)
{
    return 2000;
}

flightModeFlags_e navGetMappedFlightModes(navigationFSMState_t state)
{
    UNUSED(state);
    return static_cast<flightModeFlags_e>(0);
}

bool navigationIsExecutingAnEmergencyLanding(void)
{
    return false;
}

bool navigationIsFlyingAutonomousMode(void)
{
    return true;
}

bool navigationRequiresAutoThrottleMode(void)
{
    return true;
}

uint16_t setDesiredThrottle(uint16_t throttle, bool allowMotorStop)
{
    UNUSED(allowMotorStop);
    return throttle;
}

bool throttleStickIsLow(void)
{
    return false;
}

void updateClimbRateToAltitudeController(float desiredClimbRate, float targetAltitude, climbRateToAltitudeControllerMode_e mode)
{
    UNUSED(desiredClimbRate);
    UNUSED(targetAltitude);
    UNUSED(mode);
}

void updateHeadingHoldTarget(int16_t heading)
{
    UNUSED(heading);
}

const navEstimatedPosVel_t *navGetCurrentActualPositionAndVelocity(void)
{
    return &posControl.actualState.abs;
}

navigationFSMStateFlags_t navGetCurrentStateFlags(void)
{
    return fakeNavStateFlags;
}

bool isNavHoldPositionActive(void)
{
    return fakeHoldPositionActive;
}

void setDesiredPosition(const fpVector3_t *pos, int32_t yaw, navSetWaypointFlags_t useMask)
{
    UNUSED(pos);
    UNUSED(yaw);
    UNUSED(useMask);
}

void setDesiredSurfaceOffset(float surfaceOffset)
{
    UNUSED(surfaceOffset);
}

timeMs_t millis(void)
{
    return 10000;
}

bool sensors(uint32_t mask)
{
    UNUSED(mask);
    return false;
}

bool IS_RC_MODE_ACTIVE(boxId_e boxId)
{
    UNUSED(boxId);
    return false;
}

bool failsafeIsActive(void)
{
    return false;
}

int getThrottleIdleValue(void)
{
    return 1080;
}

uint8_t getMotorCount(void)
{
    return 4;
}

uint16_t rcLookupThrottle(uint16_t tmp)
{
    return tmp;
}

int16_t rcLookupThrottleMid(void)
{
    return 1500;
}

bool isThrustFacingDownwards(void)
{
    return true;
}

float calculateCosTiltAngle(void)
{
    return 1.0f;
}

int16_t pidAngleToRcCommand(float angleDeciDegrees, int16_t maxInclination)
{
    UNUSED(angleDeciDegrees);
    UNUSED(maxInclination);
    return 0;
}

float pidRateToRcCommand(float rateDPS, uint8_t rate)
{
    UNUSED(rateDPS);
    UNUSED(rate);
    return 0.0f;
}

float getActiveSpeed(void)
{
    return 500.0f;
}

bool isWaypointNavTrackingActive(void)
{
    return false;
}

float getTakeoffAltitude(void)
{
    return 0.0f;
}

bool isLandingDetected(void)
{
    return false;
}

bool isFlightDetected(void)
{
    return true;
}

} // extern "C"

class NavigationMcWpSlowdownTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        armingFlags = 0;
        flightModeFlags = 0;
        stateFlags = 0;
        memset(rcCommand, 0, sizeof(rcCommand));
        memset(&posControl, 0, sizeof(posControl));
        memset(&multicopterPosXyCoefficients, 0, sizeof(multicopterPosXyCoefficients));
        memset(&navConfig_System, 0, sizeof(navConfig_System));
        memset(&pidProfile_System, 0, sizeof(pidProfile_System));
        memset(&batteryProfile_System, 0, sizeof(batteryProfile_System));
        memset(&controlConfig_System, 0, sizeof(controlConfig_System));
        memset(&rxConfig_System, 0, sizeof(rxConfig_System));
        memset(&reversibleMotorsConfig_System, 0, sizeof(reversibleMotorsConfig_System));

        fakeNavStateFlags = NAV_AUTO_WP;
        fakeHoldPositionActive = false;

        posControl.pids.pos[X].param.kP = 0.65f;
        posControl.pids.pos[Y].param.kP = 0.65f;
        posControl.posResponseExpo = 0.0f;
        posControl.desiredState.yaw = 0;
        posControl.actualState.yaw = 0;
    }
};

TEST_F(NavigationMcWpSlowdownTest, WpModeSlowdownOffZeroPosErrorDoesNotProduceNaN)
{
    navConfigMutable()->mc.slowDownForTurning = false;
    fakeNavStateFlags = NAV_AUTO_WP;
    fakeHoldPositionActive = false;

    // Coincident WP XY / wpAltitudeEnforceHoldPos == actualState.pos -> exact posError == (0, 0)
    posControl.actualState.abs.pos.x = 1234.0f;
    posControl.actualState.abs.pos.y = -567.0f;
    posControl.desiredState.pos.x = 1234.0f;
    posControl.desiredState.pos.y = -567.0f;

    updatePositionVelocityController_MC(500.0f);

    EXPECT_TRUE(std::isfinite(posControl.desiredState.vel.x));
    EXPECT_TRUE(std::isfinite(posControl.desiredState.vel.y));
    EXPECT_FLOAT_EQ(0.0f, posControl.desiredState.vel.x);
    EXPECT_FLOAT_EQ(0.0f, posControl.desiredState.vel.y);
    EXPECT_FLOAT_EQ(0.0f, posControl.pids.pos[X].output_constrained);
    EXPECT_FLOAT_EQ(0.0f, posControl.pids.pos[Y].output_constrained);
}

TEST_F(NavigationMcWpSlowdownTest, RthTrackbackSlowdownOffZeroPosErrorDoesNotProduceNaN)
{
    navConfigMutable()->mc.slowDownForTurning = false;
    fakeNavStateFlags = static_cast<navigationFSMStateFlags_t>(0);
    posControl.flags.rthTrackbackActive = true;
    fakeHoldPositionActive = false;

    posControl.actualState.abs.pos.x = 500.0f;
    posControl.actualState.abs.pos.y = 500.0f;
    posControl.desiredState.pos.x = 500.0f;
    posControl.desiredState.pos.y = 500.0f;

    updatePositionVelocityController_MC(500.0f);

    EXPECT_TRUE(std::isfinite(posControl.desiredState.vel.x));
    EXPECT_TRUE(std::isfinite(posControl.desiredState.vel.y));
    EXPECT_FLOAT_EQ(0.0f, posControl.desiredState.vel.x);
    EXPECT_FLOAT_EQ(0.0f, posControl.desiredState.vel.y);
}

TEST_F(NavigationMcWpSlowdownTest, SlowdownOffZeroKpDoesNotProduceNaN)
{
    navConfigMutable()->mc.slowDownForTurning = false;
    fakeNavStateFlags = NAV_AUTO_WP;
    fakeHoldPositionActive = false;

    // nav_mc_pos_xy_p == 0 -> kP == 0 -> neuVelTotal == 0 even with large position error
    posControl.pids.pos[X].param.kP = 0.0f;
    posControl.pids.pos[Y].param.kP = 0.0f;
    posControl.desiredState.pos.x = 1000.0f;
    posControl.desiredState.pos.y = 500.0f;

    updatePositionVelocityController_MC(500.0f);

    EXPECT_TRUE(std::isfinite(posControl.desiredState.vel.x));
    EXPECT_TRUE(std::isfinite(posControl.desiredState.vel.y));
    EXPECT_FLOAT_EQ(0.0f, posControl.desiredState.vel.x);
    EXPECT_FLOAT_EQ(0.0f, posControl.desiredState.vel.y);
    EXPECT_FLOAT_EQ(0.0f, posControl.pids.pos[X].output_constrained);
    EXPECT_FLOAT_EQ(0.0f, posControl.pids.pos[Y].output_constrained);
}

TEST_F(NavigationMcWpSlowdownTest, SlowdownOffSmallNonZeroPosErrorScalesUpToMaxSpeed)
{
    navConfigMutable()->mc.slowDownForTurning = false;
    fakeNavStateFlags = NAV_AUTO_WP;
    fakeHoldPositionActive = false;

    // posError = (30, 40) -> neuVel = (19.5, 26.0), neuVelTotal = 32.5 < 500.0
    posControl.desiredState.pos.x = 30.0f;
    posControl.desiredState.pos.y = 40.0f;

    updatePositionVelocityController_MC(500.0f);

    EXPECT_NEAR(300.0f, posControl.desiredState.vel.x, 1e-2f);
    EXPECT_NEAR(400.0f, posControl.desiredState.vel.y, 1e-2f);
}

TEST_F(NavigationMcWpSlowdownTest, SlowdownOnSmallNonZeroPosErrorDoesNotScaleUp)
{
    navConfigMutable()->mc.slowDownForTurning = true;
    fakeNavStateFlags = NAV_AUTO_WP;
    fakeHoldPositionActive = false;

    posControl.desiredState.pos.x = 30.0f;
    posControl.desiredState.pos.y = 40.0f;

    updatePositionVelocityController_MC(500.0f);

    EXPECT_NEAR(19.5f, posControl.desiredState.vel.x, 1e-2f);
    EXPECT_NEAR(26.0f, posControl.desiredState.vel.y, 1e-2f);
}

TEST_F(NavigationMcWpSlowdownTest, LargePosErrorClampsDownToMaxSpeed)
{
    navConfigMutable()->mc.slowDownForTurning = true;
    fakeNavStateFlags = NAV_AUTO_WP;
    fakeHoldPositionActive = false;

    // posError = (3000, 4000) -> neuVelTotal = 3250 > 500
    posControl.desiredState.pos.x = 3000.0f;
    posControl.desiredState.pos.y = 4000.0f;

    updatePositionVelocityController_MC(500.0f);

    EXPECT_NEAR(300.0f, posControl.desiredState.vel.x, 1e-2f);
    EXPECT_NEAR(400.0f, posControl.desiredState.vel.y, 1e-2f);
}
