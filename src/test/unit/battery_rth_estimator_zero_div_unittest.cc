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
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#include "gtest/gtest.h"

extern "C" {
    #include <math.h>
    #include <stdbool.h>
    #include <stdint.h>
    #include <string.h>

    #include "build/debug.h"
    #include "common/maths.h"
    #include "common/time.h"
    #include "config/feature.h"
    #include "fc/config.h"
    #include "fc/runtime_config.h"
    #include "flight/imu.h"
    #include "flight/mixer.h"
    #include "flight/rth_estimator.h"
    #include "io/beeper.h"
    #include "navigation/navigation.h"
    #include "rx/rx.h"
    #include "sensors/battery.h"

    void pgResetFn_batteryProfiles(batteryProfile_t *instance);
    extern const batteryMetersConfig_t pgResetTemplate_batteryMetersConfig;
}

typedef int navigationFSMStateFlags_t;

typedef struct navigationPosControl_s {
    int navState;
} navigationPosControl_t;

static uint32_t g_features = FEATURE_VBAT;
static timeUs_t g_timeUs = 0;
static uint16_t g_fakeVbat = 0;
static uint16_t g_fakeAmperage = 0;
static int g_throttleIdleValue = 1150;
static float g_finalRthAltitude = 5000.0f;
static float g_actualPosZ = 5000.0f;
static float g_flightTime = 60.0f;

extern "C" {
    uint32_t stateFlags = 0;
    uint32_t armingFlags = 0;
    int16_t rcCommand[4] = {};
    attitudeEulerAngles_t attitude = {};
    navigationPosControl_t posControl = {};
    simulatorData_t simulatorData = {};
    int32_t debug[DEBUG32_VALUE_COUNT] = {};
    uint8_t debugMode = 0;
    uint32_t GPS_distanceToHome = 1000;
    int16_t GPS_directionToHome = 0;
    systemConfig_t systemConfig_System = {};
    systemConfig_t systemConfig_Copy = {};
    navConfig_t navConfig_System = {};
    navConfig_t navConfig_Copy = {};

    uint16_t adcGetChannel(uint8_t) { return 0; }
    void mixerUpdateThrottleRateLimit(void) {}
    uint16_t fakeBattSensorGetVBat(void) { return g_fakeVbat; }
    uint16_t fakeBattSensorGetAmerperage(void) { return g_fakeAmperage; }
    bool feature(uint32_t mask) { return (g_features & mask) != 0; }
    timeUs_t micros(void) { g_timeUs += 1000; return g_timeUs; }
    bool failsafeIsActive(void) { return false; }
    void beeper(beeperMode_e) {}
    bool setConfigProfile(uint8_t) { return true; }
    navigationFSMStateFlags_t navGetCurrentStateFlags(void) { return (navigationFSMStateFlags_t)0; }
    bool throttleStickIsLow(void) { return true; }
    bool ifMotorstopFeatureEnabled(void) { return false; }
    float getFlightTime(void) { return g_flightTime; }
    uint32_t getFlyingEnergy(void) { return 1000; }
    uint32_t getTotalTravelDistance(void) { return 100; }
    int getThrottleIdleValue(void) { return g_throttleIdleValue; }
    float getEstimatedActualPosition(int) { return g_actualPosZ; }
    float getFinalRTHAltitude(void) { return g_finalRthAltitude; }
    bool navigationPositionEstimateIsHealthy(void) { return true; }
    bool isImuHeadingValid(void) { return true; }
    float calculateAverageSpeed(void) { return 15.0f; }
    float getEstimatedHorizontalWindSpeed(uint16_t *) { return 0.0f; }
    float getEstimatedWindSpeed(int) { return 0.0f; }
    bool isEstimatedWindSpeedValid(void) { return true; }
}

namespace {

void disconnectAndSettle(void)
{
    g_fakeVbat = 0;
    g_fakeAmperage = 0;
    for (int i = 0; i < 10; i++) {
        batteryUpdate(10000000);
    }
}

void connectAndSettle(uint16_t vbatCv)
{
    g_fakeVbat = vbatCv;
    for (int i = 0; i < 10; i++) {
        batteryUpdate(10000000);
    }
}

class BatteryRthEstimatorZeroDivTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        g_features = FEATURE_VBAT;
        g_timeUs = 0;
        g_fakeVbat = 0;
        g_fakeAmperage = 0;
        g_throttleIdleValue = 1150;
        g_finalRthAltitude = 5000.0f;
        g_actualPosZ = 5000.0f;
        g_flightTime = 60.0f;
        stateFlags = 0;
        armingFlags = 0;
        GPS_distanceToHome = 1000;
        GPS_directionToHome = 0;
        memset(&attitude, 0, sizeof(attitude));
        memset(&systemConfig_System, 0, sizeof(systemConfig_System));
        memset(&navConfig_System, 0, sizeof(navConfig_System));

        pgResetFn_batteryProfiles(*batteryProfiles_array());
        *batteryMetersConfigMutable() = pgResetTemplate_batteryMetersConfig;
        currentBatteryProfile = batteryProfiles(0);

        batteryMetersConfigMutable()->voltage.type = VOLTAGE_SENSOR_FAKE;
        batteryMetersConfigMutable()->current.type = CURRENT_SENSOR_FAKE;
        batteryMetersConfigMutable()->voltageSource = BAT_VOLTAGE_RAW;
        batteryMetersConfigMutable()->capacity_unit = BAT_CAPACITY_UNIT_MWH;
        batteryMetersConfigMutable()->idle_power = 500;
        batteryMetersConfigMutable()->cruise_power = 5000;
        batteryMetersConfigMutable()->rth_energy_margin = 5;

        currentBatteryProfileMutable->cells = 0;
        currentBatteryProfileMutable->voltage.cellDetect = 425;
        currentBatteryProfileMutable->voltage.cellMax = 420;
        currentBatteryProfileMutable->voltage.cellWarning = 350;
        currentBatteryProfileMutable->voltage.cellMin = 330;
        currentBatteryProfileMutable->capacity.value = 50000;
        currentBatteryProfileMutable->capacity.warning = 10000;
        currentBatteryProfileMutable->capacity.critical = 5000;
        currentBatteryProfileMutable->nav.fw.min_throttle = 1150;
        currentBatteryProfileMutable->nav.fw.max_throttle = 1900;
        currentBatteryProfileMutable->nav.fw.cruise_throttle = 1500;
        currentBatteryProfileMutable->nav.fw.pitch_to_throttle = 10;

        navConfigMutable()->fw.cruise_speed = 1500;
        navConfigMutable()->fw.max_climb_angle = 20;
        navConfigMutable()->fw.max_dive_angle = 15;

        batteryInit();
        disconnectAndSettle();
    }
};

TEST_F(BatteryRthEstimatorZeroDivTest, BatteryUpdateGuardsZeroCellDetectAndZeroPercentageSpan)
{
    currentBatteryProfileMutable->cells = 0;
    currentBatteryProfileMutable->voltage.cellDetect = 0;

    connectAndSettle(1200);

    EXPECT_EQ(BATTERY_OK, getBatteryState());
    EXPECT_EQ(0, getBatteryCellCount());
    EXPECT_EQ(0, calculateBatteryPercentage());
}

TEST_F(BatteryRthEstimatorZeroDivTest, BatteryUpdateAutoDetectsCellsWhenCellDetectPositive)
{
    currentBatteryProfileMutable->cells = 0;
    currentBatteryProfileMutable->voltage.cellDetect = 425;

    connectAndSettle(1200);

    EXPECT_EQ(3, getBatteryCellCount());
    EXPECT_EQ(77, calculateBatteryPercentage());
}

TEST_F(BatteryRthEstimatorZeroDivTest, CalculateBatteryPercentageGuardsEqualAndInvertedVoltageThresholds)
{
    currentBatteryProfileMutable->cells = 3;
    currentBatteryProfileMutable->voltage.cellMax = 350;
    currentBatteryProfileMutable->voltage.cellWarning = 350;
    currentBatteryProfileMutable->voltage.cellMin = 350;

    connectAndSettle(1100);
    EXPECT_EQ(0, calculateBatteryPercentage());

    disconnectAndSettle();
    currentBatteryProfileMutable->voltage.cellMax = 330;
    currentBatteryProfileMutable->voltage.cellMin = 360;

    connectAndSettle(1100);
    EXPECT_EQ(0, calculateBatteryPercentage());
}

TEST_F(BatteryRthEstimatorZeroDivTest, RthEstimatorGuardsCruiseThrottleAtOrBelowIdle)
{
    g_features = FEATURE_VBAT | FEATURE_CURRENT_METER;
    currentBatteryProfileMutable->cells = 3;
    currentBatteryProfileMutable->voltage.cellMax = 420;
    currentBatteryProfileMutable->voltage.cellWarning = 350;
    currentBatteryProfileMutable->voltage.cellMin = 330;

    connectAndSettle(1260);
    g_fakeAmperage = 500;
    for (int i = 0; i < 5; i++) {
        currentMeterUpdate(1000000);
        powerMeterUpdate(1000000);
    }

    // Equal to throttle idle: previously divided by (cruise_throttle - idle) == 0.
    currentBatteryProfileMutable->nav.fw.cruise_throttle = g_throttleIdleValue;
    const float timeAtIdle = calculateRemainingFlightTimeBeforeRTH(false);
    EXPECT_TRUE(std::isfinite(timeAtIdle));
    EXPECT_GT(timeAtIdle, 0.0f);

    // Strictly below throttle idle: also guarded without division by negative/zero span.
    currentBatteryProfileMutable->nav.fw.cruise_throttle = g_throttleIdleValue - 100;
    const float timeBelowIdle = calculateRemainingFlightTimeBeforeRTH(false);
    EXPECT_TRUE(std::isfinite(timeBelowIdle));
    EXPECT_FLOAT_EQ(timeAtIdle, timeBelowIdle);

    // Normal cruise_throttle > idle remains finite and accounts for cruise power.
    currentBatteryProfileMutable->nav.fw.cruise_throttle = g_throttleIdleValue + 350;
    currentBatteryProfileMutable->nav.fw.min_throttle = g_throttleIdleValue + 100;
    const float timeNormal = calculateRemainingFlightTimeBeforeRTH(false);
    EXPECT_TRUE(std::isfinite(timeNormal));
    EXPECT_LT(timeNormal, timeAtIdle);
}

}  // namespace
