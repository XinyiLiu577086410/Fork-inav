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
#include "platform.h"

#include "blackbox/blackbox.h"

#include "common/axis.h"
#include "common/log.h"
#include "common/maths.h"
#include "common/quaternion.h"
#include "common/vector.h"

#include "config/feature.h"

#include "drivers/time.h"

#include "fc/runtime_config.h"

#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/wind_estimator.h"

#include "io/beeper.h"
#include "io/gps.h"

#include "sensors/acceleration.h"
#include "sensors/compass.h"
#include "sensors/gyro.h"
#include "sensors/pitotmeter.h"
#include "sensors/sensors.h"

// Exposed from flight/imu.c under UNIT_TEST
extern fpVector3_t imuMeasuredRotationBFFiltered;
extern fpVector3_t imuMeasuredAccelBFFiltered;
float imuCalculateMcCogWeight(void);
void imuMahonyAHRSupdate(float dt, const fpVector3_t *gyroBF, const fpVector3_t *accBF,
                         const fpVector3_t *magBF, const fpVector3_t *vCOG,
                         const fpVector3_t *vCOGAcc, float accWScaler, float magWScaler);

// Globals and stubs referenced by flight/imu.c
uint32_t armingFlags;
uint32_t flightModeFlags;
uint32_t stateFlags;
gpsSolutionData_t gpsSol;
mag_t mag;
acc_t acc;
bool isMixerTransitionMixing;
simulatorData_t simulatorData;
compassConfig_t compassConfig_System;
pidProfile_t pidProfile_System;
pidProfile_t *pidProfile_ProfileCurrent = &pidProfile_System;

void _logf(logTopic_e topic, unsigned level, const char *fmt, ...)
{
    UNUSED(topic);
    UNUSED(level);
    UNUSED(fmt);
}

void blackboxLogEvent(FlightLogEvent event, flightLogEventData_t *data)
{
    UNUSED(event);
    UNUSED(data);
}

bool compassIsHealthy(void)
{
    return false;
}

bool compassIsCalibrating(void)
{
    return false;
}

float getAirspeedEstimate(void)
{
    return 0.0f;
}

bool pitotIsValidForAirspeed(bool requireAccuratePitot)
{
    UNUSED(requireAccuratePitot);
    return false;
}

bool isEstimatedWindSpeedValid(void)
{
    return false;
}

float getEstimatedWindSpeed(int axis)
{
    UNUSED(axis);
    return 0.0f;
}

bool isGPSHeadingValid(void)
{
    return false;
}

void resetHeadingHoldTarget(int16_t heading)
{
    UNUSED(heading);
}

timeMs_t millis(void)
{
    return 30000;
}

bool sensors(uint32_t mask)
{
    UNUSED(mask);
    return false;
}

bool feature(uint32_t mask)
{
    UNUSED(mask);
    return false;
}

void beeper(beeperMode_e mode)
{
    UNUSED(mode);
}

void accUpdate(void)
{
}

void accGetVibrationLevels(fpVector3_t *accVibeLevels)
{
    accVibeLevels->x = 0.0f;
    accVibeLevels->y = 0.0f;
    accVibeLevels->z = 0.0f;
}

uint32_t accGetClipCount(void)
{
    return 0;
}

void accGetMeasuredAcceleration(fpVector3_t *measuredAcc)
{
    measuredAcc->x = 0.0f;
    measuredAcc->y = 0.0f;
    measuredAcc->z = GRAVITY_CMSS;
}

void gyroGetMeasuredRotationRate(fpVector3_t *measuredRate)
{
    measuredRate->x = 0.0f;
    measuredRate->y = 0.0f;
    measuredRate->z = 0.0f;
}

bool gyroIsCalibrationComplete(void)
{
    return true;
}

} // extern "C"

class ImuMcCogWeightTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        armingFlags = 0;
        flightModeFlags = 0;
        stateFlags = 0;
        memset(&gpsSol, 0, sizeof(gpsSol));
        memset(&mag, 0, sizeof(mag));
        memset(&acc, 0, sizeof(acc));
        memset(&pidProfile_System, 0, sizeof(pidProfile_System));
        memset(&compassConfig_System, 0, sizeof(compassConfig_System));
        memset(&simulatorData, 0, sizeof(simulatorData));
        isMixerTransitionMixing = false;

        memset(imuConfigMutable(), 0, sizeof(imuConfig_t));
        imuConfigMutable()->dcm_kp_acc = 2000;
        imuConfigMutable()->dcm_ki_acc = 50;
        imuConfigMutable()->dcm_kp_mag = 2000;
        imuConfigMutable()->dcm_ki_mag = 50;
        imuConfigMutable()->small_angle = 25;
        imuConfigMutable()->acc_ignore_rate = 15;
        imuConfigMutable()->acc_ignore_slope = 5;
        imuConfigMutable()->gps_yaw_weight = 100;

        imuConfigure();
        imuInit();

        imuMeasuredAccelBFFiltered.x = 0.0f;
        imuMeasuredAccelBFFiltered.y = 0.0f;
        imuMeasuredAccelBFFiltered.z = GRAVITY_CMSS;
        imuMeasuredRotationBFFiltered.x = 0.0f;
        imuMeasuredRotationBFFiltered.y = 0.0f;
        imuMeasuredRotationBFFiltered.z = 0.0f;
    }

    static void expectQuaternionFiniteAndUnit(void)
    {
        EXPECT_TRUE(std::isfinite(orientation.q0));
        EXPECT_TRUE(std::isfinite(orientation.q1));
        EXPECT_TRUE(std::isfinite(orientation.q2));
        EXPECT_TRUE(std::isfinite(orientation.q3));
        const float norm = std::sqrt(orientation.q0 * orientation.q0 +
                                     orientation.q1 * orientation.q1 +
                                     orientation.q2 * orientation.q2 +
                                     orientation.q3 * orientation.q3);
        EXPECT_NEAR(1.0f, norm, 1e-4f);
    }
};

TEST_F(ImuMcCogWeightTest, AccIgnoreRateZeroReturnsNearnessWeightWithoutNaN)
{
    imuConfigMutable()->acc_ignore_rate = 0;

    // At 1G and stationary: previously scaleRangef(0, 0, 0, 1, 0) returned NaN
    const float stationaryWeight = imuCalculateMcCogWeight();
    EXPECT_TRUE(std::isfinite(stationaryWeight));
    EXPECT_NEAR(1.0f, stationaryWeight, 1e-5f);

    // Rate-based ignore is disabled when acc_ignore_rate == 0, even at high rotation rate
    imuMeasuredRotationBFFiltered.z = DEGREES_TO_RADIANS(120.0f);
    const float highRateWeight = imuCalculateMcCogWeight();
    EXPECT_TRUE(std::isfinite(highRateWeight));
    EXPECT_NEAR(1.0f, highRateWeight, 1e-5f);

    // Accel-nearness weighting still applies when acceleration deviates from 1G
    imuMeasuredAccelBFFiltered.z = 1.2f * GRAVITY_CMSS;
    const float offGravityWeight = imuCalculateMcCogWeight();
    EXPECT_TRUE(std::isfinite(offGravityWeight));
    EXPECT_NEAR(std::exp(-0.5f), offGravityWeight, 1e-3f);
}

TEST_F(ImuMcCogWeightTest, AccIgnoreRateNonZeroScalesLinearlyAcrossSlope)
{
    imuConfigMutable()->acc_ignore_rate = 15; // rateSlopeMax = 15 * 4 = 60 deg/s

    // 0 deg/s -> full weight
    imuMeasuredRotationBFFiltered.z = 0.0f;
    EXPECT_NEAR(1.0f, imuCalculateMcCogWeight(), 1e-5f);

    // 30 deg/s (mid-slope) -> 0.5 weight
    imuMeasuredRotationBFFiltered.z = DEGREES_TO_RADIANS(30.0f);
    EXPECT_NEAR(0.5f, imuCalculateMcCogWeight(), 1e-4f);

    // 60 deg/s (at max slope) -> 0.0 weight
    imuMeasuredRotationBFFiltered.z = DEGREES_TO_RADIANS(60.0f);
    EXPECT_NEAR(0.0f, imuCalculateMcCogWeight(), 1e-5f);

    // 90 deg/s (above max slope) -> clamped to 0.0 weight
    imuMeasuredRotationBFFiltered.z = DEGREES_TO_RADIANS(90.0f);
    EXPECT_NEAR(0.0f, imuCalculateMcCogWeight(), 1e-5f);
}

TEST_F(ImuMcCogWeightTest, MahonyUpdateWithVcogAndAccIgnoreRateZeroDoesNotFreezeQuaternion)
{
    ENABLE_STATE(MULTIROTOR);
    imuConfigMutable()->acc_ignore_rate = 0;
    gpsSol.groundSpeed = 600;

    const fpVector3_t zeroGyro = { .v = { 0.0f, 0.0f, 0.0f } };
    const fpVector3_t acc1G = { .v = { 0.0f, 0.0f, GRAVITY_CMSS } };
    const fpVector3_t vCOG = { .v = { 1.0f, 0.0f, 0.0f } };

    imuMahonyAHRSupdate(0.001f, &zeroGyro, &acc1G, NULL, &vCOG, NULL, 1.0f, 1.0f);
    expectQuaternionFiniteAndUnit();

    // Verify vGyroDriftEstimate was not poisoned with NaN by integrating pure gyro yaw
    const fpVector3_t yawGyro = { .v = { 0.0f, 0.0f, 1.0f } };
    for (int i = 0; i < 100; i++) {
        imuMahonyAHRSupdate(0.001f, &yawGyro, NULL, NULL, NULL, NULL, 1.0f, 1.0f);
    }

    expectQuaternionFiniteAndUnit();
    EXPECT_GT(std::fabs(orientation.q3), 0.04f);
}

TEST_F(ImuMcCogWeightTest, MahonyUpdateWithStationaryVcogAccAndAccIgnoreRateZeroDoesNotFreezeQuaternion)
{
    ENABLE_STATE(MULTIROTOR);
    imuConfigMutable()->acc_ignore_rate = 0;

    // Stationary multicopter with GPS fix >= 6 sats passes vCOG == NULL, vCOGAcc != NULL
    const fpVector3_t zeroGyro = { .v = { 0.0f, 0.0f, 0.0f } };
    const fpVector3_t acc1G = { .v = { 0.0f, 0.0f, GRAVITY_CMSS } };
    const fpVector3_t vCOGAcc = { .v = { 0.0f, 0.0f, 0.0f } };

    imuMahonyAHRSupdate(0.001f, &zeroGyro, &acc1G, NULL, NULL, &vCOGAcc, 1.0f, 1.0f);
    expectQuaternionFiniteAndUnit();

    // Subsequent gyro integration must still advance the quaternion (not frozen by NaN drift)
    const fpVector3_t yawGyro = { .v = { 0.0f, 0.0f, 1.0f } };
    for (int i = 0; i < 100; i++) {
        imuMahonyAHRSupdate(0.001f, &yawGyro, NULL, NULL, NULL, NULL, 1.0f, 1.0f);
    }

    expectQuaternionFiniteAndUnit();
    EXPECT_GT(std::fabs(orientation.q3), 0.04f);
}
