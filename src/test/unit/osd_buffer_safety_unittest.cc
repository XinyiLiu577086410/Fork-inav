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

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include <string>
#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"

#include "build/debug.h"
#include "common/maths.h"
#include "common/time.h"
#include "common/utils.h"
#include "config/feature.h"
#include "config/parameter_group.h"
#include "drivers/display.h"
#include "drivers/osd.h"
#include "drivers/osd_symbols.h"
#include "drivers/serial.h"
#include "drivers/time.h"
#include "drivers/vtx_common.h"
#include "fc/config.h"
#include "fc/control_profile.h"
#include "fc/fc_core.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "fc/settings.h"
#include "fc/stats.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/servos.h"
#include "io/adsb.h"
#include "io/gimbal_serial.h"
#include "io/gps.h"
#include "io/gps_ublox.h"
#include "io/osd.h"
#include "io/osd_common.h"
#include "io/osd_dji_hd.h"
#include "io/osd_hud.h"
#include "io/serial.h"
#include "io/vtx.h"
#include "msp/msp_serial.h"
#include "navigation/navigation.h"
#include "navigation/navigation_private.h"
#include "programming/global_variables.h"
#include "programming/logic_condition.h"
#include "rx/rx.h"
#include "sensors/acceleration.h"
#include "sensors/barometer.h"
#include "sensors/battery.h"
#include "sensors/boardalignment.h"
#include "sensors/diagnostics.h"
#include "sensors/esc_sensor.h"
#include "sensors/gyro.h"
#include "sensors/pitotmeter.h"
#include "sensors/rangefinder.h"
#include "sensors/sensors.h"
#include "sensors/temperature.h"

// Accessors from osd_buffer_safety_osd_access.c and osd_buffer_safety_dji_access.c
void testOsdSetDisplayPort(displayPort_t *dp);
void testOsdSetStats(int32_t flightStartMAh, int32_t flightStartMWh, uint8_t minSats, uint8_t maxSats);
bool testOsdDrawSingleElement(uint8_t item);
void testOsdDisplayAdjustableDecimalValue(uint8_t elemPosX, uint8_t elemPosY, const char *str,
                                          uint8_t valueOffset, float value, uint8_t valueLength,
                                          uint8_t maxDecimals, adjustmentFunction_e adjFunc);
void testOsdShowStats(bool isSinglePageStatsCompatible, uint8_t page);
bool testDjiFormatMessages(char *buff, size_t buffSize);

// Non-static functions from io/osd.c
uint8_t drawStat_UsedEnergy(uint8_t col, uint8_t row, uint8_t statValX);
uint8_t drawStat_AverageEfficiency(uint8_t col, uint8_t row, uint8_t statValX, bool forceMetric);
textAttributes_t osdGetSystemMessage(char *buff, size_t buff_size, bool isCenteredText);
}

namespace {

struct CapturedWrite {
    uint8_t x;
    uint8_t y;
    std::string text;
};

static std::vector<CapturedWrite> capturedWrites;
static uint32_t fakeMillis = 0;
static uint32_t fakeFeatures = 0;
static int32_t fakeMAhDrawn = 0;
static int32_t fakeMWhDrawn = 0;
static int32_t fakeTotalDistance = 0;
static int32_t fakeBlackboxLogNumber = -1;
static escSensorData_t *fakeEscSensorData = nullptr;
static armingFlag_e fakeArmingDisabledReason = (armingFlag_e)0;
static bool fakeSettingsValidateResult = true;
static std::string fakeSettingName;
static const char *fakeVtolTransitionMessage = nullptr;
static uint32_t fakeScreenSize = 900 /* VIDEO_BUFFER_CHARS_HDZERO */;

static controlConfig_t testControlProfile;
static batteryProfile_t testBatteryProfile;
static displayPort_t testDisplayPort;

} // namespace

extern "C" {

// Global variables required by osd.c and osd_dji_hd.c
uint32_t armingFlags = 0;
uint32_t flightModeFlags = 0;
uint32_t stateFlags = 0;
int32_t debug[DEBUG32_VALUE_COUNT];
uint8_t debugMode = 0;
timeDelta_t cycleTime = 1000;
int16_t rcCommand[4] = {0};
int16_t servo[MAX_SUPPORTED_SERVOS] = {0};
attitudeEulerAngles_t attitude = {{0, 0, 0}};
fpVector3_t imuMeasuredAccelBF = {{0, 0, 0}};
gpsSolutionData_t gpsSol;
gpsLocation_t GPS_home;
uint32_t GPS_distanceToHome = 0;
int16_t GPS_directionToHome = 0;
navSystemStatus_t NAV_Status;
navigationPosControl_t posControl;
rxLinkStatistics_t rxLinkStatistics;
radar_pois_t radar_pois[RADAR_MAX_POIS];
uint16_t averageSystemLoadPercent = 0;
bool cmsInMenu = false;
uint64_t logicConditionsGlobalFlags = 0;
int logicConditionValuesByType[LOGIC_CONDITION_LAST];

const controlConfig_t *currentControlProfile = &testControlProfile;
const batteryProfile_t *currentBatteryProfile = &testBatteryProfile;

// Parameter group backing storage
boardAlignment_t boardAlignment_System;
batteryMetersConfig_t batteryMetersConfig_System;
gimbalConfig_t gimbalConfig_System;
gyroConfig_t gyroConfig_System;
navConfig_t navConfig_System;
static pidProfile_t testPidProfile;
pidProfile_t *pidProfile_ProfileCurrent = &testPidProfile;
rxConfig_t rxConfig_System;
servoParam_t servoParams_SystemArray[MAX_SUPPORTED_SERVOS];
statsConfig_t statsConfig_System;
systemConfig_t systemConfig_System;
tempSensorConfig_t tempSensorConfig_SystemArray[MAX_TEMP_SENSORS];

// Time & feature stubs
timeMs_t millis(void) { return fakeMillis; }
timeUs_t micros(void) { return fakeMillis * 1000; }
bool feature(uint32_t mask) { return (fakeFeatures & mask) != 0; }
bool sensors(uint32_t mask) { UNUSED(mask); return false; }

// Display stubs
int displayWrite(displayPort_t *instance, uint8_t x, uint8_t y, const char *s)
{
    UNUSED(instance);
    capturedWrites.push_back({x, y, s ? std::string(s) : std::string()});
    return 0;
}

int displayWriteWithAttr(displayPort_t *instance, uint8_t x, uint8_t y, const char *s, textAttributes_t attr)
{
    UNUSED(attr);
    return displayWrite(instance, x, y, s);
}

int displayWriteChar(displayPort_t *instance, uint8_t x, uint8_t y, uint16_t c)
{
    UNUSED(instance); UNUSED(x); UNUSED(y); UNUSED(c);
    return 0;
}

int displayWriteCharWithAttr(displayPort_t *instance, uint8_t x, uint8_t y, uint16_t c, textAttributes_t attr)
{
    UNUSED(instance); UNUSED(x); UNUSED(y); UNUSED(c); UNUSED(attr);
    return 0;
}

bool displayReadCharWithAttr(displayPort_t *instance, uint8_t x, uint8_t y, uint16_t *c, textAttributes_t *attr)
{
    UNUSED(instance); UNUSED(x); UNUSED(y); UNUSED(c); UNUSED(attr);
    return false;
}

void displayClearScreen(displayPort_t *instance) { UNUSED(instance); }
void displayDrawScreen(displayPort_t *instance) { UNUSED(instance); }
int displayScreenSize(const displayPort_t *instance) { UNUSED(instance); return (int)fakeScreenSize; }
void displayBeginTransaction(displayPort_t *instance, displayTransactionOption_e opts) { UNUSED(instance); UNUSED(opts); }
void displayCommitTransaction(displayPort_t *instance) { UNUSED(instance); }
void displayHeartbeat(displayPort_t *instance) { UNUSED(instance); }
void displayResync(displayPort_t *instance) { UNUSED(instance); }
bool displayIsGrabbed(const displayPort_t *instance) { UNUSED(instance); return false; }
bool displayIsReady(displayPort_t *instance) { UNUSED(instance); return true; }
bool displayIsTransferInProgress(const displayPort_t *instance) { UNUSED(instance); return false; }
bool displayGetFontMetadata(displayFontMetadata_t *metadata, const displayPort_t *instance) { UNUSED(metadata); UNUSED(instance); return false; }

// Controllable stubs for tested paths
escSensorData_t *escSensorGetData(void) { return fakeEscSensorData; }
int32_t getMAhDrawn(void) { return fakeMAhDrawn; }
int32_t getMWhDrawn(void) { return fakeMWhDrawn; }
uint32_t getTotalTravelDistance(void) { return (uint32_t)fakeTotalDistance; }
int32_t blackboxGetLogNumber(void) { return fakeBlackboxLogNumber; }
armingFlag_e isArmingDisabledReason(void) { return fakeArmingDisabledReason; }

bool settingsValidate(unsigned *invalidIndex)
{
    if (invalidIndex) {
        *invalidIndex = 0;
    }
    return fakeSettingsValidateResult;
}

const setting_t *settingGet(unsigned index)
{
    UNUSED(index);
    return nullptr;
}

void settingGetName(const setting_t *val, char *buf)
{
    UNUSED(val);
    strcpy(buf, fakeSettingName.c_str());
}


// Remaining minimal stubs required for linking osd.c & osd_dji_hd.c
void _logf(const char *fmt, ...) { UNUSED(fmt); }
bool IS_RC_MODE_ACTIVE(boxId_e boxId) { UNUSED(boxId); return false; }
bool isAdjustmentFunctionSelected(uint8_t adjustmentFunction) { UNUSED(adjustmentFunction); return false; }
uint8_t getActiveAdjustmentFunctions(uint8_t *adjustmentFunctions) { UNUSED(adjustmentFunctions); return 0; }
bool areMotorsStopped(void) { return true; }
const acc_extremes_t *accGetMeasuredExtremes(void) { static acc_extremes_t ext[XYZ_AXIS_COUNT]; return ext; }
float accGetMeasuredMaxG(void) { return 0.0f; }
void resetGForceStats(void) {}
bool batteryUsesCapacityThresholds(void) { return false; }
bool batteryWasFullWhenPluggedIn(void) { return true; }
uint8_t calculateBatteryPercentage(void) { return 100; }
uint32_t calculateDistanceToDestination(const fpVector3_t *destinationPos) { UNUSED(destinationPos); return 0; }
int32_t calculateBearingToDestination(const fpVector3_t *destinationPos) { UNUSED(destinationPos); return 0; }
bool canFwLandingBeCancelled(void) { return false; }
bool checkStickPosition(stickPositions_e stickPos) { UNUSED(stickPos); return false; }
bool cmsDisplayPortRegister(displayPort_t *pDisplay) { UNUSED(pDisplay); return true; }
uint32_t cmsGetOpenCountdownRemaining(void) { return 0; }
bool cmsIsMenuSwitchLatched(void) { return false; }
void customElementDrawElement(displayPort_t *osdDisplayPort, char *buff, uint8_t customElementIndex, uint8_t elemPosX, uint8_t elemPosY) { UNUSED(osdDisplayPort); UNUSED(buff); UNUSED(customElementIndex); UNUSED(elemPosX); UNUSED(elemPosY); }
uint8_t customElementLength(uint8_t customElementIndex) { UNUSED(customElementIndex); return 0; }
uint32_t distanceToFirstWP(void) { return 0; }
bool failsafeIsReceivingRxData(void) { return true; }
failsafePhase_e failsafePhase(void) { return FAILSAFE_IDLE; }
adsbVehicle_t *findVehicleForAlert(uint32_t alertDistanceCm, uint32_t warningDistanceCm, int32_t maxVerticalDistance) { UNUSED(alertDistanceCm); UNUSED(warningDistanceCm); UNUSED(maxVerticalDistance); return nullptr; }
adsbVehicle_t *findVehicleForWarning(uint32_t warningDistanceCm, int32_t maxVerticalDistance) { UNUSED(warningDistanceCm); UNUSED(maxVerticalDistance); return nullptr; }
const char *fixedWingLaunchStateMessage(void) { return nullptr; }
bool geoConvertGeodeticToLocal(fpVector3_t *pos, const gpsOrigin_t *origin, const gpsLocation_t *llh, geoAltitudeConversionMode_e altConv) { UNUSED(pos); UNUSED(origin); UNUSED(llh); UNUSED(altConv); return false; }
uint8_t getActiveVehiclesCount(void) { return 0; }
adsbVehicleStatus_t *getAdsbStatus(void) { return nullptr; }
float getAirspeedEstimate(void) { return 0.0f; }
int16_t getAmperage(void) { return 0; }
bool getBaroTemperature(int16_t *temperature) { UNUSED(temperature); return false; }
uint8_t getBatteryCellCount(void) { return 4; }
uint16_t getBatteryRawAverageCellVoltage(void) { return 400; }
uint16_t getBatteryRawVoltage(void) { return 1600; }
uint32_t getBatteryRemainingCapacity(void) { return 0; }
uint16_t getBatterySagCompensatedAverageCellVoltage(void) { return 400; }
uint16_t getBatterySagCompensatedVoltage(void) { return 1600; }
batteryState_e getBatteryState(void) { return BATTERY_OK; }
uint16_t getBatteryVoltage(void) { return 1600; }
uint8_t getConfigProfile(void) { return 0; }
int32_t getCruiseHeadingAdjustment(void) { return 0; }
disarmReason_e getDisarmReason(void) { return DISARM_NONE; }
float getEstimatedActualPosition(int axis) { UNUSED(axis); return 0.0f; }
float getEstimatedActualVelocity(int axis) { UNUSED(axis); return 0.0f; }
float getEstimatedHorizontalWindSpeed(uint16_t *angle) { UNUSED(angle); return 0.0f; }
float getEstimatedWindSpeed(int axis) { UNUSED(axis); return 0.0f; }
float getFixedWingLevelTrim(void) { return 0.0f; }
float getFlightTime(void) { return 0.0f; }
void resetFlightTime(void) {}
flightModeForTelemetry_e getFlightModeForTelemetry(void) { return (flightModeForTelemetry_e)0; }
hardwareSensorStatus_e getHwAccelerometerStatus(void) { return HW_SENSOR_OK; }
hardwareSensorStatus_e getHwBarometerStatus(void) { return HW_SENSOR_OK; }
hardwareSensorStatus_e getHwCompassStatus(void) { return HW_SENSOR_OK; }
hardwareSensorStatus_e getHwGPSStatus(void) { return HW_SENSOR_OK; }
hardwareSensorStatus_e getHwGyroStatus(void) { return HW_SENSOR_OK; }
hardwareSensorStatus_e getHwPitotmeterStatus(void) { return HW_SENSOR_OK; }
hardwareSensorStatus_e getHwRangefinderStatus(void) { return HW_SENSOR_OK; }
bool getIMUTemperature(int16_t *temperature) { UNUSED(temperature); return false; }
uint32_t getMinGroundSpeed(uint32_t minGroundSpeed) { return minGroundSpeed; }
const navigationPIDControllers_t *getNavigationPIDControllers(void) { return nullptr; }
int32_t getPower(void) { return 0; }
uint16_t getPowerSupplyImpedance(void) { return 0; }
uint16_t getRSSI(void) { return 0; }
bool getSensorTemperature(uint8_t index, int16_t *temperature) { UNUSED(index); UNUSED(temperature); return false; }
int16_t getThrottlePercent(bool useAutoThrottle) { UNUSED(useAutoThrottle); return 0; }
gimbalDevice_t *gimbalCommonDevice(void) { return nullptr; }
int16_t gimbalCommonGetPanPwm(const gimbalDevice_t *gimbalDevice) { UNUSED(gimbalDevice); return 1500; }
bool gimbalCommonIsReady(gimbalDevice_t *gimbalDevice) { UNUSED(gimbalDevice); return false; }
uint16_t gpsGetMonRfNoisePerMs(void) { return 0; }
const ubx_nav_sig_info *gpsGetUbloxSatelite(uint8_t index) { UNUSED(index); return nullptr; }
void gpsSetOsdMonRfWidgetEnabled(bool enabled) { UNUSED(enabled); }
int32_t gvGet(uint8_t index) { UNUSED(index); return 0; }
bool isAdjustingHeading(void) { return false; }
bool isAdjustingPosition(void) { return false; }
bool isAngleHoldLevel(void) { return false; }
bool isBlackboxDeviceFull(void) { return false; }
bool isBlackboxDeviceWorking(void) { return false; }
bool isEnvironmentOkForCalculatingADSBDistanceBearing(void) { return false; }
bool isEstimatedWindSpeedValid(void) { return false; }
bool isFixedWingAutoThrottleManuallyIncreased(void) { return false; }
bool isFixedWingLevelTrimActive(void) { return false; }
bool isFixedwingAutoSpeedActive(void) { return false; }
bool isFwAutoModeActive(boxId_e mode) { UNUSED(mode); return false; }
int isGCSValid(void) { return 0; }
bool isImuHeadingValid(void) { return false; }
bool isPowerSupplyImpedanceValid(void) { return false; }
bool isWaypointListValid(void) { return false; }
bool isWaypointMissionRTHActive(void) { return false; }
bool isWaypointNavTrackingActive(void) { return false; }
bool mspOverrideIsInFailsafe(void) { return false; }
int8_t navCheckActiveAngleHoldAxis(void) { return 0; }
navigationFSMStateFlags_t navGetCurrentStateFlags(void) { return (navigationFSMStateFlags_t)0; }
float navigationGetCrossTrackError(void) { return 0.0f; }
int32_t navigationGetHeadingError(void) { return 0; }
int32_t navigationGetHomeHeading(void) { return 0; }
navArmingBlocker_e navigationIsBlockingArming(bool *isNavBlocking) { UNUSED(isNavBlocking); return NAV_ARMING_BLOCKER_NONE; }
bool navigationIsControllingThrottle(void) { return false; }
bool navigationIsExecutingAnEmergencyLanding(void) { return false; }
bool navigationPositionEstimateIsHealthy(void) { return false; }
bool navigationRequiresAngleMode(void) { return false; }
void osdDrawArtificialHorizon(displayPort_t *display, displayCanvas_t *canvas, const osdDrawPoint_t *p, float rollAngle, float pitchAngle) { UNUSED(display); UNUSED(canvas); UNUSED(p); UNUSED(rollAngle); UNUSED(pitchAngle); }
void osdDrawDirArrow(displayPort_t *display, displayCanvas_t *canvas, const osdDrawPoint_t *p, float degrees) { UNUSED(display); UNUSED(canvas); UNUSED(p); UNUSED(degrees); }
void osdDrawHeadingGraph(displayPort_t *display, displayCanvas_t *canvas, const osdDrawPoint_t *p, int heading) { UNUSED(display); UNUSED(canvas); UNUSED(p); UNUSED(heading); }
void osdDrawSidebars(displayPort_t *display, displayCanvas_t *canvas) { UNUSED(display); UNUSED(canvas); }
void osdDrawVario(displayPort_t *display, displayCanvas_t *canvas, const osdDrawPoint_t *p, float zvel) { UNUSED(display); UNUSED(canvas); UNUSED(p); UNUSED(zvel); }
const char *osdGetMultiFunctionMessage(void) { return nullptr; }
void osdHudClear(void) {}
void osdHudDrawCrosshair(displayCanvas_t *canvas, uint8_t px, uint8_t py) { UNUSED(canvas); UNUSED(px); UNUSED(py); }
void osdHudDrawHoming(uint8_t px, uint8_t py) { UNUSED(px); UNUSED(py); }
void osdHudDrawPoi(uint32_t poiDistance, int16_t poiDirection, int32_t poiAltitude, uint8_t poiType, uint16_t poiSymbol, int16_t poiP1, int16_t poiP2) { UNUSED(poiDistance); UNUSED(poiDirection); UNUSED(poiAltitude); UNUSED(poiType); UNUSED(poiSymbol); UNUSED(poiP1); UNUSED(poiP2); }
void osdThrottleGauge(displayPort_t *display, displayCanvas_t *canvas, const osdDrawPoint_t *p, uint8_t thrPos) { UNUSED(display); UNUSED(canvas); UNUSED(p); UNUSED(thrPos); }
const char *osdVtolTransitionMessage(void) { return fakeVtolTransitionMessage; }
bool osdVtolTransitionMessageShouldBlink(void) { return false; }
int16_t osdGetSpeedFromSelectedSource(void) { return 0; }
const pidBank_t *pidBank(void) { static pidBank_t b; return &b; }
pidBank_t *pidBankMutable(void) { static pidBank_t b; return &b; }
pidType_e pidIndexGetType(pidIndex_e pidIndex) { UNUSED(pidIndex); return PID_TYPE_PID; }
void schedulePidGainsUpdate(void) {}
bool pitotIsHealthy(void) { return false; }
int32_t powerLimiterGetActiveCurrentLimit(void) { return 0; }
int32_t powerLimiterGetRemainingBurstTime(void) { return 0; }
bool powerLimiterIsLimiting(void) { return false; }
bool powerLimiterIsLimitingCurrent(void) { return false; }
int32_t rangefinderGetLatestRawAltitude(void) { return -1; }
bool rtcGetDateTime(dateTime_t *dt) { UNUSED(dt); return false; }
bool rtcGetDateTimeLocal(dateTime_t *dt) { UNUSED(dt); return false; }
int16_t rxGetChannelValue(unsigned channelNumber) { UNUSED(channelNumber); return 1500; }
vtxDevice_t *vtxCommonDevice(void) { return nullptr; }
bool vtxCommonGetOsdInfo(vtxDevice_t *vtxDevice, vtxDeviceOsdInfo_t *pOsdInfo) { UNUSED(vtxDevice); UNUSED(pOsdInfo); return false; }
geoAltitudeConversionMode_e waypointMissionAltConvMode(geoAltitudeDatumFlag_e datumFlag) { UNUSED(datumFlag); return GEO_ALT_RELATIVE; }
uint16_t packSensorStatus(void) { return 0; }
serialPortConfig_t *findSerialPortConfig(serialPortFunction_e function) { UNUSED(function); return nullptr; }
serialPort_t *openSerialPort(serialPortIdentifier_e identifier, serialPortFunction_e function, serialReceiveCallbackPtr rxCallback, void *rxCallbackData, uint32_t baudRate, portMode_t mode, portOptions_t options)
{
    UNUSED(identifier); UNUSED(function); UNUSED(rxCallback); UNUSED(rxCallbackData); UNUSED(baudRate); UNUSED(mode); UNUSED(options);
    return nullptr;
}
void mspSerialProcessOnePort(mspPort_t * const mspPort, mspEvaluateNonMspData_e evaluateNonMspData, mspProcessCommandFnPtr mspProcessCommandFn)
{
    UNUSED(mspPort); UNUSED(evaluateNonMspData); UNUSED(mspProcessCommandFn);
}
void resetMspPort(mspPort_t *mspPortToReset, serialPort_t *serialPort)
{
    UNUSED(mspPortToReset); UNUSED(serialPort);
}
escSensorData_t *getEscTelemetry(uint8_t esc) { UNUSED(esc); return nullptr; }
uint8_t getMotorCount(void) { return 4; }
bool isSerialTransmitBufferEmpty(const serialPort_t *instance) { UNUSED(instance); return true; }
void serialWrite(serialPort_t *instance, uint8_t ch) { UNUSED(instance); UNUSED(ch); }

} // extern "C"

class OsdBufferSafetyTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        capturedWrites.clear();
        fakeMillis = 0;
        fakeFeatures = 0;
        fakeMAhDrawn = 0;
        fakeMWhDrawn = 0;
        fakeTotalDistance = 0;
        fakeBlackboxLogNumber = -1;
        fakeEscSensorData = nullptr;
        fakeArmingDisabledReason = (armingFlag_e)0;
        fakeSettingsValidateResult = true;
        fakeSettingName.clear();
        fakeVtolTransitionMessage = nullptr;
        fakeScreenSize = 900 /* VIDEO_BUFFER_CHARS_HDZERO */;

        armingFlags = 0;
        flightModeFlags = 0;
        stateFlags = 0;

        memset(&testControlProfile, 0, sizeof(testControlProfile));
        memset(&testBatteryProfile, 0, sizeof(testBatteryProfile));
        memset(&testDisplayPort, 0, sizeof(testDisplayPort));
        testDisplayPort.rows = 18;
        testDisplayPort.cols = 50;
        testOsdSetDisplayPort(&testDisplayPort);
        testOsdSetStats(0, 0, 0, 0);

        memset(osdConfigMutable(), 0, sizeof(osdConfig_t));
        memset(osdLayoutsConfigMutable(), 0, sizeof(osdLayoutsConfig_t));
        memset(djiOsdConfigMutable(), 0, sizeof(djiOsdConfig_t));
        osdConfigMutable()->system_msg_display_time = 1000;
    }
};

TEST_F(OsdBufferSafetyTest, OsdTpaBreakpointDoesNotOverflowStackBuffer)
{
    osdLayoutsConfigMutable()->item_pos[0][OSD_TPA] = OSD_POS(1, 1) | OSD_VISIBLE_FLAG;
    testControlProfile.throttle.dynPID = 100;
    testControlProfile.throttle.tpa_breakpoint = 1500;

    EXPECT_TRUE(testOsdDrawSingleElement(OSD_TPA));

    bool sawBp = false;
    for (const auto &w : capturedWrites) {
        if (w.text == "1500") {
            sawBp = true;
        }
    }
    EXPECT_TRUE(sawBp);
}

TEST_F(OsdBufferSafetyTest, OsdEscTemperatureHandlesNullSensor)
{
    osdLayoutsConfigMutable()->item_pos[0][OSD_ESC_TEMPERATURE] = OSD_POS(2, 2) | OSD_VISIBLE_FLAG;
    fakeEscSensorData = nullptr;

    EXPECT_TRUE(testOsdDrawSingleElement(OSD_ESC_TEMPERATURE));
    EXPECT_FALSE(capturedWrites.empty());
}

TEST_F(OsdBufferSafetyTest, OsdAdjustableDecimalValueLength8DoesNotOverflow)
{
    testOsdDisplayAdjustableDecimalValue(0, 0, "VAL", 0, 1234.56f, 8, 2, ADJUSTMENT_NONE);
    ASSERT_GE(capturedWrites.size(), 2u);
    EXPECT_EQ(capturedWrites[0].text, "VAL");
    EXPECT_LE(capturedWrites[1].text.size(), 8u);
}

TEST_F(OsdBufferSafetyTest, DrawStatUsedEnergyHighMahDoesNotOverflow)
{
    osdConfigMutable()->stats_energy_unit = OSD_STATS_ENERGY_UNIT_MAH;
    testOsdSetStats(1000, 0, 0, 0);
    fakeMAhDrawn = 12345;

    uint8_t nextRow = drawStat_UsedEnergy(1, 5, 25);
    EXPECT_EQ(nextRow, 6);
    ASSERT_GE(capturedWrites.size(), 2u);
    const std::string &val = capturedWrites.back().text;
    EXPECT_EQ(val.substr(0, 13), ": 11345/12345");
}

TEST_F(OsdBufferSafetyTest, DrawStatAverageEfficiencyDjiCompatHdDoesNotOverflow)
{
    osdConfigMutable()->video_system = VIDEO_SYSTEM_DJICOMPAT_HD;
    osdConfigMutable()->units = OSD_UNIT_IMPERIAL;
    osdConfigMutable()->stats_energy_unit = OSD_STATS_ENERGY_UNIT_MAH;
    fakeScreenSize = 900 /* VIDEO_BUFFER_CHARS_HDZERO */;
    testOsdSetStats(0, 0, 0, 0);
    fakeMAhDrawn = 200;
    fakeTotalDistance = 100000; // 1000 m -> valid efficiency

    uint8_t nextRow = drawStat_AverageEfficiency(1, 5, 25, false);
    EXPECT_EQ(nextRow, 6);
    ASSERT_GE(capturedWrites.size(), 2u);
    EXPECT_EQ(capturedWrites.back().text.substr(0, 2), ": ");

    // Also test metric forced path in DJI-compat HD mode
    capturedWrites.clear();
    nextRow = drawStat_AverageEfficiency(1, 6, 25, true);
    EXPECT_EQ(nextRow, 7);
    ASSERT_GE(capturedWrites.size(), 2u);
    EXPECT_EQ(capturedWrites.back().text.substr(0, 2), ": ");
}

TEST_F(OsdBufferSafetyTest, OsdShowStatsBlackboxInvalidDoesNotConcatStaleSats)
{
    fakeFeatures = FEATURE_BLACKBOX;
    testOsdSetStats(0, 0, 12, 18);
    fakeBlackboxLogNumber = -1;

    testOsdShowStats(false, 1);

    bool sawLabel = false;
    bool sawInvalid = false;
    for (const auto &w : capturedWrites) {
        if (w.text == "BLACKBOX FILE") {
            sawLabel = true;
        }
        if (w.text == ": INVALID") {
            sawInvalid = true;
        }
        EXPECT_EQ(w.text.find("12/18"), std::string::npos);
    }
    EXPECT_TRUE(sawLabel);
    EXPECT_TRUE(sawInvalid);

    capturedWrites.clear();
    fakeBlackboxLogNumber = 42;
    testOsdShowStats(false, 1);

    bool sawLogNum = false;
    for (const auto &w : capturedWrites) {
        if (w.text == ": 00042 ") {
            sawLogNum = true;
        }
    }
    EXPECT_TRUE(sawLogNum);
}

TEST_F(OsdBufferSafetyTest, OsdGetSystemMessageHandlesNullArmingDisabledReason)
{
    armingFlags = ARMING_DISABLED_CMS_MENU;
    fakeArmingDisabledReason = ARMING_DISABLED_CMS_MENU;

    char msgBuf[29] = {};
    osdGetSystemMessage(msgBuf, sizeof(msgBuf) - 1, false);
    EXPECT_NE(strstr(msgBuf, "UNABLE TO ARM"), nullptr);
}

TEST_F(OsdBufferSafetyTest, DjiFormatMessagesTruncatesLongArmedMessage)
{
    armingFlags = ARMED;
    // 28-byte message (> DJI_CRAFT_NAME_LENGTH == 24)
    fakeVtolTransitionMessage = "1234567890123456789012345678";

    char djibuf[DJI_CRAFT_NAME_LENGTH];
    memset(djibuf, 'X', sizeof(djibuf));
    ASSERT_TRUE(testDjiFormatMessages(djibuf, sizeof(djibuf)));
    EXPECT_EQ(djibuf[DJI_CRAFT_NAME_LENGTH - 1], '\0');
    EXPECT_EQ(strlen(djibuf), (size_t)(DJI_CRAFT_NAME_LENGTH - 1));
    EXPECT_STREQ(djibuf, "12345678901234567890123");
}

TEST_F(OsdBufferSafetyTest, DjiFormatMessagesTruncatesLongInvalidSettingName)
{
    armingFlags = ARMING_DISABLED_INVALID_SETTING;
    fakeSettingsValidateResult = false;
    fakeSettingName = "very_long_setting_name_exceeding_24_chars";
    fakeMillis = 0; // selects setting name branch

    char djibuf[DJI_CRAFT_NAME_LENGTH];
    memset(djibuf, 'X', sizeof(djibuf));
    ASSERT_TRUE(testDjiFormatMessages(djibuf, sizeof(djibuf)));
    EXPECT_EQ(djibuf[DJI_CRAFT_NAME_LENGTH - 1], '\0');
    EXPECT_EQ(strlen(djibuf), (size_t)(DJI_CRAFT_NAME_LENGTH - 1));
    EXPECT_STREQ(djibuf, "VERY_LONG_SETTING_NAME_");
}

TEST_F(OsdBufferSafetyTest, DjiFormatMessagesHandlesNullArmingDisabledReason)
{
    armingFlags = ARMING_DISABLED_CMS_MENU;
    fakeArmingDisabledReason = ARMING_DISABLED_CMS_MENU;

    char djibuf[DJI_CRAFT_NAME_LENGTH];
    // Test both alternating phases (0 and 1)
    for (uint32_t t : {0u, 1000u}) {
        fakeMillis = t;
        memset(djibuf, 'X', sizeof(djibuf));
        ASSERT_TRUE(testDjiFormatMessages(djibuf, sizeof(djibuf)));
        EXPECT_STREQ(djibuf, "CANT ARM");
    }
}
