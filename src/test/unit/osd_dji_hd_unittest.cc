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

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

extern "C" {

#include "platform.h"

#include "common/streambuf.h"
#include "common/time.h"

#include "config/parameter_group.h"

#include "fc/config.h"
#include "fc/control_profile.h"
#include "fc/fc_msp.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "fc/settings.h"

#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"

#include "io/gps.h"
#include "io/osd.h"
#include "io/osd_common.h"
#include "io/osd_dji_hd.h"
#include "io/serial.h"

#include "msp/msp_serial.h"

#include "navigation/navigation.h"
#include "navigation/navigation_private.h"

#include "rx/rx.h"

#include "sensors/barometer.h"
#include "sensors/battery.h"
#include "sensors/boardalignment.h"
#include "sensors/gyro.h"
#include "sensors/pitotmeter.h"
#include "sensors/temperature.h"

void djiSerializeCraftNameOverride(sbuf_t *dst);

/* ---- Parameter Group storages referenced by osd_dji_hd.c ---- */
extern djiOsdConfig_t djiOsdConfig_System;
osdConfig_t osdConfig_System;
osdLayoutsConfig_t osdLayoutsConfig_System;
systemConfig_t systemConfig_System;
gyroConfig_t gyroConfig_System;
static pidProfile_t testPidProfile;
pidProfile_t *pidProfile_ProfileCurrent = &testPidProfile;
navConfig_t navConfig_System;
boardAlignment_t boardAlignment_System;

static controlConfig_t testControlProfile;
const controlConfig_t *currentControlProfile = &testControlProfile;

static batteryProfile_t testBatteryProfile;
const batteryProfile_t *currentBatteryProfile = &testBatteryProfile;

static pidBank_t testPidBank;
const pidBank_t *pidBank(void) { return &testPidBank; }
pidBank_t *pidBankMutable(void) { return &testPidBank; }

/* ---- Global state referenced by osd_dji_hd.c ---- */
uint32_t armingFlags = 0;
uint32_t flightModeFlags = 0;
uint32_t stateFlags = 0;
int16_t rcCommand[4] = { 0, 0, 0, 1500 };
timeDelta_t cycleTime = 1000;
uint16_t averageSystemLoadPercent = 0;
gpsSolutionData_t gpsSol;
uint32_t GPS_distanceToHome = 0;
int16_t GPS_directionToHome = 0;
attitudeEulerAngles_t attitude;
navigationPosControl_t posControl;
navSystemStatus_t NAV_Status;
rxLinkStatistics_t rxLinkStatistics;

/* ---- Controllable test inputs ---- */
static uint32_t fakeMillis = 0;
static int16_t fakeThrottle = 1500;
static uint32_t fakeTravelDistanceCm = 0;

timeMs_t millis(void) { return fakeMillis; }
timeUs_t micros(void) { return static_cast<timeUs_t>(fakeMillis) * 1000U; }

/* ---- Stubs for symbols linked by osd_dji_hd.c ---- */
bool feature(uint32_t mask) { UNUSED(mask); return false; }
bool isModeActivationConditionPresent(boxId_e modeId) { UNUSED(modeId); return false; }
bool IS_RC_MODE_ACTIVE(boxId_e boxId) { UNUSED(boxId); return false; }
uint8_t getConfigProfile(void) { return 0; }
armingFlag_e isArmingDisabledReason(void) { return ARMED; }
flightModeForTelemetry_e getFlightModeForTelemetry(void) { return FLM_ACRO; }
uint16_t packSensorStatus(void) { return 0; }
void schedulePidGainsUpdate(void) {}

serialPortConfig_t *findSerialPortConfig(serialPortFunction_e function)
{
    UNUSED(function);
    return NULL;
}

serialPort_t *openSerialPort(serialPortIdentifier_e identifier, serialPortFunction_e function,
                             serialReceiveCallbackPtr rxCallback, void *rxCallbackData,
                             uint32_t baudRate, portMode_t mode, portOptions_t options)
{
    UNUSED(identifier);
    UNUSED(function);
    UNUSED(rxCallback);
    UNUSED(rxCallbackData);
    UNUSED(baudRate);
    UNUSED(mode);
    UNUSED(options);
    return NULL;
}

void serialWrite(serialPort_t *instance, uint8_t ch)
{
    UNUSED(instance);
    UNUSED(ch);
}

bool isSerialTransmitBufferEmpty(const serialPort_t *instance)
{
    UNUSED(instance);
    return true;
}

void resetMspPort(mspPort_t *mspPortToReset, serialPort_t *serialPort)
{
    UNUSED(mspPortToReset);
    UNUSED(serialPort);
}

void mspSerialProcessOnePort(mspPort_t * const mspPort, mspEvaluateNonMspData_e evaluateNonMspData,
                             mspProcessCommandFnPtr mspProcessCommandFn)
{
    UNUSED(mspPort);
    UNUSED(evaluateNonMspData);
    UNUSED(mspProcessCommandFn);
}

failsafePhase_e failsafePhase(void) { return FAILSAFE_IDLE; }
bool failsafeIsReceivingRxData(void) { return true; }
navArmingBlocker_e navigationIsBlockingArming(bool *usedBypass)
{
    UNUSED(usedBypass);
    return NAV_ARMING_BLOCKER_NONE;
}
bool navigationIsControllingThrottle(void) { return false; }
bool navigationIsExecutingAnEmergencyLanding(void) { return false; }
bool navigationRequiresAngleMode(void) { return false; }
navigationFSMStateFlags_t navGetCurrentStateFlags(void)
{
    return static_cast<navigationFSMStateFlags_t>(0);
}
float getEstimatedActualPosition(int axis) { UNUSED(axis); return 0.0f; }
float getEstimatedActualVelocity(int axis) { UNUSED(axis); return 0.0f; }
uint32_t getTotalTravelDistance(void) { return fakeTravelDistanceCm; }
int16_t osdGetSpeedFromSelectedSource(void) { return 0; }
const char *osdVtolTransitionMessage(void) { return NULL; }
bool osdVtolTransitionMessageShouldBlink(void) { return false; }

uint8_t getActiveAdjustmentFunctions(uint8_t *adjustmentFunctions)
{
    UNUSED(adjustmentFunctions);
    return 0;
}

int16_t rxGetChannelValue(unsigned channelNumber)
{
    if (channelNumber == THROTTLE) {
        return fakeThrottle;
    }
    return 1500;
}

uint16_t getRSSI(void) { return 0; }
uint16_t getBatteryVoltage(void) { return 0; }
uint8_t getBatteryCellCount(void) { return 0; }
batteryState_e getBatteryState(void) { return BATTERY_OK; }
int16_t getAmperage(void) { return 0; }
int32_t getMAhDrawn(void) { return 0; }
bool rtcGetDateTime(dateTime_t *dt) { memset(dt, 0, sizeof(*dt)); return false; }
bool getIMUTemperature(int16_t *temperature) { *temperature = 0; return false; }
bool getBaroTemperature(int16_t *temperature) { *temperature = 0; return false; }
float getAirspeedEstimate(void) { return 0.0f; }
bool settingsValidate(unsigned *invalidIndex) { UNUSED(invalidIndex); return true; }
const setting_t *settingGet(unsigned index) { UNUSED(index); return NULL; }
void settingGetName(const setting_t *val, char *buf) { UNUSED(val); buf[0] = '\0'; }

} /* extern "C" */

class OsdDjiHdCraftNameTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        memset(&djiOsdConfig_System, 0, sizeof(djiOsdConfig_System));
        memset(&osdConfig_System, 0, sizeof(osdConfig_System));
        memset(&osdLayoutsConfig_System, 0, sizeof(osdLayoutsConfig_System));
        memset(&systemConfig_System, 0, sizeof(systemConfig_System));
        memset(&gpsSol, 0, sizeof(gpsSol));
        memset(&posControl, 0, sizeof(posControl));
        memset(&NAV_Status, 0, sizeof(NAV_Status));

        djiOsdConfig_System.use_name_for_messages = true;
        djiOsdConfig_System.useAdjustments = false;
        djiOsdConfig_System.craftNameAlternatingDuration = 30; /* 3000 ms */
        djiOsdConfig_System.messageSpeedSource = OSD_SPEED_SOURCE_GROUND;
        osdConfig_System.units = OSD_UNIT_METRIC;

        armingFlags = ARMED;
        flightModeFlags = 0;
        stateFlags = 0;
        fakeMillis = 0;
        fakeThrottle = 1500;
        fakeTravelDistanceCm = 0;
    }

    std::string serializeCraftNameOverride()
    {
        uint8_t buf[64];
        memset(buf, 0, sizeof(buf));
        sbuf_t dst;
        sbufInit(&dst, buf, buf + sizeof(buf));

        djiSerializeCraftNameOverride(&dst);

        const size_t len = static_cast<size_t>(sbufPtr(&dst) - buf);
        return std::string(reinterpret_cast<const char *>(buf), len);
    }
};

TEST_F(OsdDjiHdCraftNameTest, EmptyActiveElementsWritesNothingWithoutModZero)
{
    /* All 5 optional elements hidden (activeElementsCount == 0).
     * Also enable OSD_MESSAGES while ARMED with no active messages, matching
     * default layout 0 when only OSD_THROTTLE_POS is hidden. */
    osdLayoutsConfig_System.item_pos[0][OSD_MESSAGES] = OSD_POS(1, 1) | OSD_VISIBLE_FLAG;

    const uint32_t timestamps[] = { 0U, 1500U, 3000U, 9000U, 0x7FFFFFFFU };
    for (uint32_t ts : timestamps) {
        fakeMillis = ts;
        EXPECT_EQ(serializeCraftNameOverride(), "");
    }
}

TEST_F(OsdDjiHdCraftNameTest, SingleActiveElementSelectsOnlyElement)
{
    osdLayoutsConfig_System.item_pos[0][OSD_THROTTLE_POS] = OSD_POS(1, 1) | OSD_VISIBLE_FLAG;
    fakeThrottle = 1500; /* 50% throttle */

    const uint32_t timestamps[] = { 0U, 2999U, 3000U, 6000U, 9000U };
    for (uint32_t ts : timestamps) {
        fakeMillis = ts;
        EXPECT_EQ(serializeCraftNameOverride(), " 50%THR");
    }
}

TEST_F(OsdDjiHdCraftNameTest, MultipleActiveElementsAlternateByDuration)
{
    osdLayoutsConfig_System.item_pos[0][OSD_THROTTLE_POS] = OSD_POS(1, 1) | OSD_VISIBLE_FLAG;
    osdLayoutsConfig_System.item_pos[0][OSD_3D_SPEED] = OSD_POS(1, 2) | OSD_VISIBLE_FLAG;
    osdLayoutsConfig_System.item_pos[0][OSD_TRIP_DIST] = OSD_POS(1, 3) | OSD_VISIBLE_FLAG;

    fakeThrottle = 1500;          /* 50% THR */
    gpsSol.groundSpeed = 1000;    /* 1000 cm/s = 36 KPH */
    fakeTravelDistanceCm = 50000; /* 50000 cm = 500 M */

    fakeMillis = 0;
    EXPECT_EQ(serializeCraftNameOverride(), " 50%THR");

    fakeMillis = 3000;
    EXPECT_EQ(serializeCraftNameOverride(), "GRD  36 KPH");

    fakeMillis = 6000;
    EXPECT_EQ(serializeCraftNameOverride(), "500M");

    fakeMillis = 9000;
    EXPECT_EQ(serializeCraftNameOverride(), " 50%THR");
}

TEST_F(OsdDjiHdCraftNameTest, AllFiveActiveElementsCycleInBounds)
{
    osdLayoutsConfig_System.item_pos[0][OSD_THROTTLE_POS] = OSD_POS(1, 1) | OSD_VISIBLE_FLAG;
    osdLayoutsConfig_System.item_pos[0][OSD_SCALED_THROTTLE_POS] = OSD_POS(1, 2) | OSD_VISIBLE_FLAG;
    osdLayoutsConfig_System.item_pos[0][OSD_3D_SPEED] = OSD_POS(1, 3) | OSD_VISIBLE_FLAG;
    osdLayoutsConfig_System.item_pos[0][OSD_EFFICIENCY_MAH_PER_KM] = OSD_POS(1, 4) | OSD_VISIBLE_FLAG;
    osdLayoutsConfig_System.item_pos[0][OSD_TRIP_DIST] = OSD_POS(1, 5) | OSD_VISIBLE_FLAG;

    fakeThrottle = 2000;          /* 100% THR */
    gpsSol.groundSpeed = 1000;    /* 36 KPH */
    fakeTravelDistanceCm = 12300; /* 123 M */

    fakeMillis = 0;
    EXPECT_EQ(serializeCraftNameOverride(), "100%THR");

    fakeMillis = 3000;
    EXPECT_EQ(serializeCraftNameOverride(), "100%THR");

    fakeMillis = 6000;
    EXPECT_EQ(serializeCraftNameOverride(), "GRD  36 KPH");

    fakeMillis = 9000;
    EXPECT_EQ(serializeCraftNameOverride(), "---mAhKM");

    fakeMillis = 12000;
    EXPECT_EQ(serializeCraftNameOverride(), "123M");

    fakeMillis = 15000;
    EXPECT_EQ(serializeCraftNameOverride(), "100%THR");
}
