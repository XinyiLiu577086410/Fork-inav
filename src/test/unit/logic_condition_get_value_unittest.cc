/*
 * This file is part of INAV Project.
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this file,
 * You can obtain one at http://mozilla.org/MPL/2.0/.
 *
 * Alternatively, the contents of this file may be used under the terms
 * of the GNU General Public License Version 3, as described below:
 *
 * This file is free software: you may copy, redistribute and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or (at your
 * option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General
 * Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see http://www.gnu.org/licenses/.
 */

#include <cstdint>
#include <cstring>

extern "C" {
    #include "platform.h"

    #include "common/axis.h"
    #include "common/maths.h"

    #include "fc/cli.h"
    #include "fc/config.h"
    #include "fc/fc_core.h"
    #include "fc/rc_controls.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"

    #include "drivers/gimbal_common.h"
    #include "drivers/io_port_expander.h"
    #include "drivers/vtx_common.h"

    #include "flight/failsafe.h"
    #include "flight/imu.h"
    #include "flight/mixer_profile.h"
    #include "flight/pid.h"
    #include "flight/wind_estimator.h"

    #include "io/gps.h"
    #include "io/osd_common.h"
    #include "io/vtx.h"

    #include "navigation/navigation.h"

    #include "programming/global_variables.h"
    #include "programming/logic_condition.h"
    #include "programming/pid.h"

    #include "rx/rx.h"
    #include "rx/msp_override.h"

    #include "sensors/battery.h"
    #include "sensors/diagnostics.h"
    #include "sensors/pitotmeter.h"
    #include "sensors/rangefinder.h"

    // Minimal linker stand-ins for symbols referenced by unrelated branches of
    // programming/logic_condition.c.
    int16_t rcCommand[4];
    uint32_t armingFlags;
    uint32_t flightModeFlags;
    uint32_t stateFlags;
    int16_t axisPID[3];
    attitudeEulerAngles_t attitude;
    bool isMixerTransitionMixing;
    pidProfile_t pidProfile_Instance;
    pidProfile_t *pidProfile_ProfileCurrent = &pidProfile_Instance;
    navConfig_t navConfig_System;
    gpsSolutionData_t gpsSol;
    navSystemStatus_t NAV_Status;
    int currentMixerProfileIndex;
    bool cliMode;
    uint32_t GPS_distanceToHome;
    uint8_t posControl[4096];
    vtxSettingsConfig_t vtxSettingsConfig_System;
    rxLinkStatistics_t rxLinkStatistics;

    typedef uint32_t stubNavigationFSMStateFlags_t;

    void gvSet(uint8_t index, int32_t value) { (void)index; (void)value; }
    int32_t gvGet(uint8_t index) { (void)index; return 0; }
    bool IS_RC_MODE_ACTIVE(boxId_e boxId) { (void)boxId; return false; }
    int16_t rxGetChannelValue(unsigned channelNumber) { (void)channelNumber; return PWM_RANGE_MIDDLE; }
    timeMs_t millis(void) { return 0; }
    void updateHeadingHoldTarget(int16_t heading) { (void)heading; }
    uint8_t getConfigProfile(void) { return 0; }
    bool setConfigProfile(uint8_t profileIndex) { (void)profileIndex; return false; }
    void pidInit(void) {}
    bool pidInitFilters(void) { return false; }
    void schedulePidGainsUpdate(void) {}
    void navigationUsePIDs(void) {}
    stubNavigationFSMStateFlags_t navGetCurrentStateFlags(void) { return 0; }
    bool geoConvertGeodeticToLocal(fpVector3_t *pos, const gpsOrigin_t *origin, const gpsLocation_t *llh, geoAltitudeConversionMode_e altConv)
    {
        (void)pos; (void)origin; (void)llh; (void)altConv;
        return false;
    }
    uint32_t calculateDistanceToDestination(const fpVector3_t *destinationPos) { (void)destinationPos; return 0; }
    float getFlightTime(void) { return 0.0f; }
    uint32_t getTotalTravelDistance(void) { return 0; }
    uint16_t getRSSI(void) { return 0; }
    uint16_t getBatteryVoltage(void) { return 0; }
    uint16_t getBatteryAverageCellVoltage(void) { return 0; }
    uint8_t getBatteryCellCount(void) { return 0; }
    int16_t getAmperage(void) { return 0; }
    int32_t getMAhDrawn(void) { return 0; }
    hardwareSensorStatus_e getHwGPSStatus(void) { return HW_SENSOR_NONE; }
    float getEstimatedActualPosition(int axis) { (void)axis; return 0.0f; }
    float getEstimatedActualVelocity(int axis) { (void)axis; return 0.0f; }
    uint8_t getConfigBatteryProfile(void) { return 0; }
    uint16_t getFlownLoiterRadius(void) { return 0; }
    bool isEstimatedAglTrusted(void) { return false; }
    float getEstimatedAglPosition(void) { return 0.0f; }
    int32_t rangefinderGetLatestRawAltitude(void) { return 0; }
    int32_t programmingPidGetOutput(uint8_t i) { (void)i; return 0; }
    failsafePhase_e failsafePhase(void) { return FAILSAFE_IDLE; }
    vtxDevice_t *vtxCommonDevice(void) { return NULL; }
    bool vtxCommonGetDeviceCapability(vtxDevice_t *vtxDevice, vtxDeviceCapability_t *pDeviceCapability)
    {
        (void)vtxDevice; (void)pDeviceCapability;
        return false;
    }
    void vtxCommonSetPowerByIndex(vtxDevice_t *vtxDevice, uint8_t index) { (void)vtxDevice; (void)index; }
    void vtxCommonSetBandAndChannel(vtxDevice_t *vtxDevice, uint8_t band, uint8_t channel) { (void)vtxDevice; (void)band; (void)channel; }
    void setGimbalSensitivity(int16_t sensitivity) { (void)sensitivity; }
    void ioPortExpanderSet(uint8_t pin, uint8_t value) { (void)pin; (void)value; }
    void ioPortExpanderSync(void) {}
    bool navigationSetAltitudeTargetWithDatum(geoAltitudeDatumFlag_e datumFlag, int32_t targetAltitudeCm)
    {
        (void)datumFlag; (void)targetAltitudeCm;
        return false;
    }
    bool activateRTHMode(void) { return false; }
    bool activateForcedLanding(void) { return false; }
    bool navGetMissionWaypointByRelativeIndex(int16_t relativeIndex, navWaypoint_t *wpData) { (void)relativeIndex; (void)wpData; return false; }
    geoAltitudeConversionMode_e waypointMissionAltConvMode(geoAltitudeDatumFlag_e datumFlag) { (void)datumFlag; return GEO_ALT_ABSOLUTE; }
    bool navigationIsExecutingAnEmergencyLanding(void) { return false; }
    float getAirspeedEstimate(void) { return 0.0f; }
    bool isEstimatedWindSpeedValid(void) { return false; }
    float getEstimatedHorizontalWindSpeed(uint16_t *angle) { (void)angle; return 0.0f; }
    bool mspOverrideFlightAxisAngleActive(uint8_t axis, int *target) { (void)axis; (void)target; return false; }
    bool mspOverrideFlightAxisRateActive(uint8_t axis, int *target) { (void)axis; (void)target; return false; }

    void pgResetFn_logicConditions(logicCondition_t *instance);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

namespace {

class LogicConditionGetValueTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        cliMode = false;
        pgResetFn_logicConditions(logicConditionsMutable(0));
        logicConditionReset();
    }
};

TEST_F(LogicConditionGetValueTest, NegativeSentinelReturnsTrue)
{
    EXPECT_EQ(logicConditionGetValue(-1), 1);
}

TEST_F(LogicConditionGetValueTest, ValidBoundaryIndicesReturnStoredValues)
{
    logicCondition_t *first = logicConditionsMutable(0);
    first->enabled = 1;
    first->activatorId = -1;
    first->operation = LOGIC_CONDITION_ADD;
    first->operandA.type = LOGIC_CONDITION_OPERAND_TYPE_VALUE;
    first->operandA.value = 100;
    first->operandB.type = LOGIC_CONDITION_OPERAND_TYPE_VALUE;
    first->operandB.value = 23;

    logicCondition_t *last = logicConditionsMutable(MAX_LOGIC_CONDITIONS - 1);
    last->enabled = 1;
    last->activatorId = -1;
    last->operation = LOGIC_CONDITION_ADD;
    last->operandA.type = LOGIC_CONDITION_OPERAND_TYPE_VALUE;
    last->operandA.value = 400;
    last->operandB.type = LOGIC_CONDITION_OPERAND_TYPE_VALUE;
    last->operandB.value = 56;

    logicConditionProcess(0);
    logicConditionProcess(MAX_LOGIC_CONDITIONS - 1);

    EXPECT_EQ(logicConditionGetValue(0), 123);
    EXPECT_EQ(logicConditionGetValue(MAX_LOGIC_CONDITIONS - 1), 456);
}

TEST_F(LogicConditionGetValueTest, OutOfBoundsUpperIndicesReturnZero)
{
    // MAX_LOGIC_CONDITIONS (64) through INT8_MAX (127) must not read OOB
    EXPECT_EQ(logicConditionGetValue(MAX_LOGIC_CONDITIONS), 0);
    EXPECT_EQ(logicConditionGetValue(MAX_LOGIC_CONDITIONS + 1), 0);
    EXPECT_EQ(logicConditionGetValue(127), 0);

    for (int id = MAX_LOGIC_CONDITIONS; id <= 127; id++) {
        EXPECT_EQ(logicConditionGetValue(static_cast<int8_t>(id)), 0);
    }
}

TEST_F(LogicConditionGetValueTest, ProcessWithOutOfBoundsActivatorIdDoesNotActivateOrReadOob)
{
    logicCondition_t *lc = logicConditionsMutable(0);
    lc->enabled = 1;
    lc->activatorId = MAX_LOGIC_CONDITIONS;
    lc->operation = LOGIC_CONDITION_TRUE;

    logicConditionProcess(0);
    EXPECT_EQ(logicConditionGetValue(0), 0);

    lc->activatorId = 127;
    logicConditionProcess(0);
    EXPECT_EQ(logicConditionGetValue(0), 0);
}

} // namespace
