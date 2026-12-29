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

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "platform.h"

#include "blackbox/blackbox.h"

#include "build/debug.h"
#include "build/version.h"

#include "common/axis.h"
#include "common/bitarray.h"
#include "common/color.h"
#include "common/log.h"
#include "common/maths.h"
#include "common/streambuf.h"
#include "common/string_light.h"
#include "common/time.h"
#include "common/utils.h"

#include "config/config_eeprom.h"
#include "config/feature.h"
#include "config/parameter_group.h"
#include "config/parameter_group_ids.h"

#include "drivers/accgyro/accgyro.h"
#include "drivers/barometer/barometer_msp.h"
#include "drivers/compass/compass.h"
#include "drivers/compass/compass_msp.h"
#include "drivers/display.h"
#include "drivers/flash.h"
#include "drivers/osd.h"
#include "drivers/pitotmeter/pitotmeter_msp.h"
#include "drivers/serial.h"
#include "drivers/time.h"
#include "drivers/timer.h"
#include "drivers/vtx_common.h"

#include "fc/config.h"
#include "fc/control_profile.h"
#include "fc/fc_core.h"
#include "fc/fc_msp.h"
#include "fc/fc_msp_box.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "fc/settings.h"

#include "flight/ez_tune.h"
#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/mixer_profile.h"
#include "flight/pid.h"
#include "flight/servos.h"
#include "flight/wind_estimator.h"

#include "io/adsb.h"
#include "io/flashfs.h"
#include "io/gps.h"
#include "io/gps_private.h"
#include "io/gps_ublox.h"
#include "io/headtracker_msp.h"
#include "io/ledstrip.h"
#include "io/opflow.h"
#include "io/osd.h"
#include "io/osd/custom_elements.h"
#include "io/rangefinder.h"
#include "io/serial.h"
#include "io/vtx.h"

#include "msp/msp.h"
#include "msp/msp_protocol.h"
#include "msp/msp_serial.h"

#include "navigation/navigation.h"
#include "navigation/navigation_private.h"

#include "programming/global_variables.h"
#include "programming/logic_condition.h"
#include "programming/pid.h"

#include "rx/crsf.h"
#include "rx/msp.h"
#include "rx/msp_override.h"
#include "rx/rx.h"
#include "rx/sim.h"
#include "rx/srxl2.h"

#include "scheduler/scheduler.h"

#include "sensors/acceleration.h"
#include "sensors/barometer.h"
#include "sensors/battery.h"
#include "sensors/boardalignment.h"
#include "sensors/compass.h"
#include "sensors/diagnostics.h"
#include "sensors/gyro.h"
#include "sensors/opflow.h"
#include "sensors/pitotmeter.h"
#include "sensors/rangefinder.h"
#include "sensors/sensors.h"
#include "sensors/temperature.h"
}

#include "gtest/gtest.h"

extern "C" {

// Observable side-effect counters for the guarded commands
static int flashfsEraseCallCount = 0;
static int crsfBindCallCount = 0;
static int srxl2BindCallCount = 0;
static int updateModeActivationFlagsCallCount = 0;
static int mixerUpdateStateFlagsCallCount = 0;
static int servoComputeScalingFactorsCallCount = 0;
static int setWaypointCallCount = 0;
static bool fakeBlackboxMayEditConfig = true;

// ---- Parameter Group storage ----
accelerometerConfig_t accelerometerConfig_System;
adjustmentRange_t adjustmentRanges_SystemArray[MAX_ADJUSTMENT_RANGE_COUNT];
barometerConfig_t barometerConfig_System;
batteryMetersConfig_t batteryMetersConfig_System;
blackboxConfig_t blackboxConfig_System;
boardAlignment_t boardAlignment_System;
compassConfig_t compassConfig_System;
static ezTuneSettings_t fakeEzTune;
ezTuneSettings_t *ezTune_ProfileCurrent = &fakeEzTune;
failsafeConfig_t failsafeConfig_System;
navFwAutolandApproach_t fwAutolandApproachConfig_SystemArray[MAX_FW_LAND_APPOACH_SETTINGS];
gpsConfig_t gpsConfig_System;
gyroConfig_t gyroConfig_System;
ledStripConfig_t ledStripConfig_System;
logicCondition_t logicConditions_SystemArray[MAX_LOGIC_CONDITIONS];
mixerProfile_t mixerProfiles_SystemArray[MAX_MIXER_PROFILE_COUNT];
modeActivationCondition_t modeActivationConditions_SystemArray[MAX_MODE_ACTIVATION_CONDITION_COUNT];
motorConfig_t motorConfig_System;
navConfig_t navConfig_System;
opticalFlowConfig_t opticalFlowConfig_System;
osdConfig_t osdConfig_System;
osdCustomElement_t osdCustomElements_SystemArray[MAX_CUSTOM_ELEMENTS];
osdLayoutsConfig_t osdLayoutsConfig_System;
static pidProfile_t fakePidProfile;
pidProfile_t *pidProfile_ProfileCurrent = &fakePidProfile;
extern const pgRegistry_t pidProfile_Registry = {};
pitotmeterConfig_t pitotmeterConfig_System;
positionEstimationConfig_t positionEstimationConfig_System;
programmingPid_t programmingPids_SystemArray[MAX_PROGRAMMING_PID_COUNT];
rangefinderConfig_t rangefinderConfig_System;
rcControlsConfig_t rcControlsConfig_System;
reversibleMotorsConfig_t reversibleMotorsConfig_System;
rxConfig_t rxConfig_System;
navSafeHome_t safeHomeConfig_SystemArray[MAX_SAFE_HOMES];
serialConfig_t serialConfig_System;
servoConfig_t servoConfig_System;
servoParam_t servoParams_SystemArray[MAX_SUPPORTED_SERVOS];
systemConfig_t systemConfig_System;
tempSensorConfig_t tempSensorConfig_SystemArray[MAX_TEMP_SENSORS];
timeConfig_t timeConfig_System;
vtxSettingsConfig_t vtxSettingsConfig_System;

// ---- Global variables referenced by fc_msp.c ----
int16_t GPS_directionToHome = 0;
uint32_t GPS_distanceToHome = 0;
navSystemStatus_t NAV_Status;
acc_t acc;
uint32_t armingFlags = 0;
attitudeEulerAngles_t attitude;
uint16_t averageSystemLoadPercent = 0;
baro_t baro;
const char * const buildDate = "Jan 01 2026";
const char * const buildTime = "00:00:00";
const char * const shortGitRevision = "test";
const char * const targetName = "TEST";
static batteryProfile_t fakeBatteryProfile;
static controlConfig_t fakeControlProfile;
const batteryProfile_t *currentBatteryProfile = &fakeBatteryProfile;
const controlConfig_t *currentControlProfile = &fakeControlProfile;
timeDelta_t cycleTime = 0;
int32_t debug[DEBUG32_VALUE_COUNT];
gpsSolutionData_t gpsSol;
gpsSolutionData_t gpsSolDRV;
gpsReceiverData_t gpsState;
gpsStatistics_t gpsStats;
gyro_t gyro;
mag_t mag;
int16_t motor[MAX_SUPPORTED_MOTORS];
int16_t motor_disarmed[MAX_SUPPORTED_MOTORS];
uint16_t navDesiredHeading = 0;
opflow_t opflow;
navigationPosControl_t posControl;
radar_pois_t radar_pois[RADAR_MAX_POIS];
uint8_t requestedSensors[SENSOR_INDEX_COUNT];
rxLinkStatistics_t rxLinkStatistics;
rxRuntimeConfig_t rxRuntimeConfig;
int16_t servo[MAX_SUPPORTED_SERVOS];
simulatorData_t simulatorData;
uint32_t stateFlags = 0;
timerHardware_t timerHardware[1];
const int timerHardwareCount = 0;

// ---- Observable stubs for commands under test ----
bool blackboxMayEditConfig(void) { return fakeBlackboxMayEditConfig; }

void flashfsEraseCompletely(void)
{
    flashfsEraseCallCount++;
}

void crsfBind(void)
{
    crsfBindCallCount++;
}

void srxl2Bind(void)
{
    srxl2BindCallCount++;
}

static const box_t fakeArmBox = { "ARM", BOXARM, 0 };
const box_t *findBoxByPermanentId(uint8_t permanentId)
{
    if (permanentId == fakeArmBox.permanentId) {
        return &fakeArmBox;
    }
    return NULL;
}

const box_t *findBoxByActiveBoxId(uint8_t activeBoxId)
{
    UNUSED(activeBoxId);
    return NULL;
}

void updateUsedModeActivationConditionFlags(void)
{
    updateModeActivationFlagsCallCount++;
}

void mixerUpdateStateFlags(void)
{
    mixerUpdateStateFlagsCallCount++;
}

void servoComputeScalingFactors(uint8_t servoIndex)
{
    UNUSED(servoIndex);
    servoComputeScalingFactorsCallCount++;
}

void setWaypoint(uint8_t wpNumber, const navWaypoint_t *wpData)
{
    UNUSED(wpNumber);
    UNUSED(wpData);
    setWaypointCallCount++;
}

// ---- Remaining linker stubs for fc_msp.c ----
void _logf(logTopic_e topic, unsigned level, const char *fmt, ...) { UNUSED(topic); UNUSED(level); UNUSED(fmt); }
uint8_t accGetCalibrationAxisFlags(void) { return 0; }
void accStartCalibration(void) {}
bool activateForcedLanding(void) { return false; }
bool activateRTHMode(void) { return false; }
int32_t baroGetLatestAltitude(void) { return 0; }
void baroStartCalibration(void) {}
bool batteryUsesCapacityThresholds(void) { return false; }
bool batteryWasFullWhenPluggedIn(void) { return false; }
uint8_t calculateBatteryPercentage(void) { return 0; }
void disarm(disarmReason_e disarmReason) { UNUSED(disarmReason); }
bool displayReadCharWithAttr(displayPort_t *instance, uint8_t x, uint8_t y, uint16_t *c, textAttributes_t *attr) { UNUSED(instance); UNUSED(x); UNUSED(y); UNUSED(c); UNUSED(attr); return false; }
int displayWriteFontCharacter(displayPort_t *instance, uint16_t addr, const osdCharacter_t *chr) { UNUSED(instance); UNUSED(addr); UNUSED(chr); return 0; }
void ezTuneUpdate(void) {}
void fakeRangefindersSetData(int32_t data) { UNUSED(data); }
void fcReboot(bool bootLoader) { UNUSED(bootLoader); }
bool fcSetArmState(bool arm) { UNUSED(arm); return false; }
bool feature(uint32_t mask) { UNUSED(mask); return false; }
void featureClearAll(void) {}
uint32_t featureMask(void) { return 0; }
void featureSet(uint32_t mask) { UNUSED(mask); }
serialPortConfig_t *findSerialPortConfig(serialPortFunction_e function) { UNUSED(function); return NULL; }
serialPortUsage_t *findSerialPortUsageByIdentifier(serialPortIdentifier_e identifier) { UNUSED(identifier); return NULL; }
adsbVehicle_t *findVehicle(uint8_t index) { UNUSED(index); return NULL; }
adsbVehicle_t *findVehicleForAlert(uint32_t a, uint32_t w, int32_t v) { UNUSED(a); UNUSED(w); UNUSED(v); return NULL; }
adsbVehicle_t *findVehicleForWarning(uint32_t w, int32_t v) { UNUSED(w); UNUSED(v); return NULL; }
const flashGeometry_t *flashGetGeometry(void) { static flashGeometry_t g; return &g; }
bool flashIsReady(void) { return true; }
uint32_t flashfsGetOffset(void) { return 0; }
uint32_t flashfsGetSize(void) { return 0; }
int flashfsReadAbs(uint32_t offset, uint8_t *data, unsigned int len) { UNUSED(offset); UNUSED(data); UNUSED(len); return 0; }
bool geoConvertGeodeticToLocal(fpVector3_t *pos, const gpsOrigin_t *origin, const gpsLocation_t *llh, geoAltitudeConversionMode_e altConv) { UNUSED(pos); UNUSED(origin); UNUSED(llh); UNUSED(altConv); return false; }
bool geoConvertLocalToGeodetic(gpsLocation_t *llh, const gpsOrigin_t *origin, const fpVector3_t *pos) { UNUSED(llh); UNUSED(origin); UNUSED(pos); return false; }
adsbVehicleStatus_t *getAdsbStatus(void) { static adsbVehicleStatus_t s; return &s; }
float getAirspeedEstimate(void) { return 0.0f; }
int16_t getAmperage(void) { return 0; }
uint8_t getBatteryCellCount(void) { return 0; }
uint32_t getBatteryRemainingCapacity(void) { return 0; }
batteryState_e getBatteryState(void) { return BATTERY_OK; }
uint16_t getBatteryVoltage(void) { return 0; }
uint8_t getConfigBatteryProfile(void) { return 0; }
uint8_t getConfigMixerProfile(void) { return 0; }
uint8_t getConfigProfile(void) { return 0; }
unsigned getCurrentLayout(void) { return 0; }
float getEstimatedActualPosition(int axis) { UNUSED(axis); return 0.0f; }
float getEstimatedActualVelocity(int axis) { UNUSED(axis); return 0.0f; }
float getEstimatedHorizontalWindSpeed(uint16_t *angle) { UNUSED(angle); return 0.0f; }
float getFlightTime(void) { return 0.0f; }
int16_t getHeadingHoldTarget(void) { return 0; }
hardwareSensorStatus_e getHwAccelerometerStatus(void) { return HW_SENSOR_NONE; }
hardwareSensorStatus_e getHwBarometerStatus(void) { return HW_SENSOR_NONE; }
hardwareSensorStatus_e getHwCompassStatus(void) { return HW_SENSOR_NONE; }
hardwareSensorStatus_e getHwGPSStatus(void) { return HW_SENSOR_NONE; }
hardwareSensorStatus_e getHwGyroStatus(void) { return HW_SENSOR_NONE; }
hardwareSensorStatus_e getHwOpticalFlowStatus(void) { return HW_SENSOR_NONE; }
hardwareSensorStatus_e getHwPitotmeterStatus(void) { return HW_SENSOR_NONE; }
hardwareSensorStatus_e getHwRangefinderStatus(void) { return HW_SENSOR_NONE; }
int32_t getMAhDrawn(void) { return 0; }
int32_t getMWhDrawn(void) { return 0; }
uint16_t getMaxThrottle(void) { return 2000; }
int32_t getPower(void) { return 0; }
uint16_t getRSSI(void) { return 0; }
rssiSource_e getRSSISource(void) { return RSSI_SOURCE_NONE; }
bool getSensorTemperature(uint8_t sensorIndex, int16_t *temperature) { UNUSED(sensorIndex); UNUSED(temperature); return false; }
int16_t getThrottlePercent(bool useScaled) { UNUSED(useScaled); return 0; }
void getWaypoint(uint8_t wpNumber, navWaypoint_t *wpData) { UNUSED(wpNumber); UNUSED(wpData); }
int getWaypointCount(void) { return 0; }
void gpsProcessNewDriverData(void) {}
void gpsProcessNewSolutionData(bool updatePosEst) { UNUSED(updatePosEst); }
bool gpsUbloxSendCommand(uint8_t *rawCommand, uint16_t commandLen, uint16_t timeout) { UNUSED(rawCommand); UNUSED(commandLen); UNUSED(timeout); return false; }
int32_t gvGet(uint8_t index) { UNUSED(index); return 0; }
void gvSet(uint8_t index, int32_t value) { UNUSED(index); UNUSED(value); }
int16_t gyroRateDps(int axis) { UNUSED(axis); return 0; }
void initActiveBoxIds(void) {}
bool isEnvironmentOkForCalculatingADSBDistanceBearing(void) { return false; }
bool isEstimatedWindSpeedValid(void) { return false; }
int isGCSValid(void) { return 0; }
bool isGpsUblox(void) { return false; }
bool isHardwareHealthy(void) { return true; }
bool isMspConfigActive(bool isActive) { UNUSED(isActive); return false; }
bool isWaypointListValid(void) { return true; }
void loadCustomServoMixer(void) {}
bool loadNonVolatileWaypointList(bool clearIfLoaded) { UNUSED(clearIfLoaded); return false; }
int32_t logicConditionGetValue(int8_t conditionId) { UNUSED(conditionId); return 0; }
timeUs_t micros(void) { return 0; }
void mspGPSReceiveNewData(const uint8_t *bufferPtr, unsigned int dataSize) { UNUSED(bufferPtr); UNUSED(dataSize); }
void mspHeadTrackerReceiverNewData(uint8_t *data, unsigned int dataSize) { UNUSED(data); UNUSED(dataSize); }
void mspOpflowReceiveNewData(uint8_t *bufferPtr, unsigned int dataSize) { UNUSED(bufferPtr); UNUSED(dataSize); }
void mspOverrideSetFlightAxisAngleOverride(uint8_t m, int16_t r, int16_t p, int16_t y) { UNUSED(m); UNUSED(r); UNUSED(p); UNUSED(y); }
void mspOverrideSetFlightAxisRateOverride(uint8_t m, int16_t r, int16_t p, int16_t y) { UNUSED(m); UNUSED(r); UNUSED(p); UNUSED(y); }
void mspPitotmeterReceiveNewData(uint8_t *bufferPtr, unsigned int dataSize) { UNUSED(bufferPtr); UNUSED(dataSize); }
void mspRangefinderReceiveNewData(uint8_t *bufferPtr, unsigned int dataSize) { UNUSED(bufferPtr); UNUSED(dataSize); }
const navEstimatedPosVel_t *navGetCurrentActualPositionAndVelocity(void) { static navEstimatedPosVel_t p; return &p; }
navigationFSMStateFlags_t navGetCurrentStateFlags(void) { return static_cast<navigationFSMStateFlags_t>(0); }
bool navSetActiveWaypointIndex(uint8_t index) { UNUSED(index); return false; }
bool navSetCruiseHeading(int32_t headingCd) { UNUSED(headingCd); return false; }
uint32_t navigationGetLoiterRadiusOverride(void) { return 0; }
bool navigationIsControllingThrottle(void) { return false; }
bool navigationSetAltitudeTargetWithDatum(geoAltitudeDatumFlag_e datumFlag, int32_t targetAltitudeCm) { UNUSED(datumFlag); UNUSED(targetAltitudeCm); return false; }
void navigationSetLoiterRadiusOverride(uint32_t loiterRadiusCm) { UNUSED(loiterRadiusCm); }
void navigationUsePIDs(void) {}
void onNewGPSData(void) {}
void opflowStartCalibration(void) {}
void osdDrawCustomItem(uint8_t item) { UNUSED(item); }
void osdEraseCustomItem(uint8_t item) { UNUSED(item); }
int osdGetActiveLayout(bool *overridden) { UNUSED(overridden); return 0; }
displayPort_t *osdGetDisplayPort(void) { return NULL; }
void osdOverrideLayout(int layout, timeMs_t duration) { UNUSED(layout); UNUSED(duration); }
void osdStartFullRedraw(void) {}
void packBoxModeFlags(struct boxBitmask_s *mspBoxModeFlags) { UNUSED(mspBoxModeFlags); }
uint16_t packSensorStatus(void) { return 0; }
void pgResetCurrent(const pgRegistry_t *reg) { UNUSED(reg); }
static pidBank_t fakePidBank;
const pidBank_t *pidBank(void) { return &fakePidBank; }
pidBank_t *pidBankMutable(void) { return &fakePidBank; }
bool pidInitFilters(void) { return true; }
int32_t programmingPidGetOutput(uint8_t i) { UNUSED(i); return 0; }
void programmingPidInit(void) {}
int32_t rangefinderGetLatestAltitude(void) { return 0; }
void readEEPROM(void) {}
void reevaluateLedConfig(void) {}
void resetEEPROM(void) {}
void resetFwAutolandApproach(int8_t idx) { UNUSED(idx); }
void resumeRxSignal(void) {}
bool rtcGet(rtcTime_t *t) { UNUSED(t); return false; }
bool rtcGetDateTime(dateTime_t *dt) { UNUSED(dt); return false; }
bool rtcSet(rtcTime_t *t) { UNUSED(t); return false; }
uint16_t rtcTimeGetMillis(rtcTime_t *t) { UNUSED(t); return 0; }
int32_t rtcTimeGetSeconds(rtcTime_t *t) { UNUSED(t); return 0; }
rtcTime_t rtcTimeMake(int32_t secs, uint16_t millis) { UNUSED(secs); UNUSED(millis); return 0; }
int16_t rxGetChannelValue(unsigned channelNumber) { UNUSED(channelNumber); return PWM_RANGE_MIDDLE; }
void rxMspAuxOverlaySet(uint8_t channelIndex, uint16_t value) { UNUSED(channelIndex); UNUSED(value); }
void rxMspFrameReceive(uint16_t *frame, int channelCount) { UNUSED(frame); UNUSED(channelCount); }
void rxSimSetChannelValue(uint16_t *values, uint8_t count) { UNUSED(values); UNUSED(count); }
void rxSimSetFailsafe(const bool value) { UNUSED(value); }
void rxSimSetRssi(const uint16_t value) { UNUSED(value); }
void rxUpdateRSSISource(void) {}
bool saveNonVolatileWaypointList(void) { return false; }
void schedulePidGainsUpdate(void) {}
bool sensors(uint32_t mask) { UNUSED(mask); return false; }
void sensorsSet(uint32_t mask) { UNUSED(mask); }
serialPortConfig_t *serialFindPortConfiguration(serialPortIdentifier_e identifier) { UNUSED(identifier); return NULL; }
bool serialIsPortAvailable(serialPortIdentifier_e identifier) { UNUSED(identifier); return false; }
void serialPassthrough(serialPort_t *left, serialPort_t *right, serialConsumer *leftC, serialConsumer *rightC) { UNUSED(left); UNUSED(right); UNUSED(leftC); UNUSED(rightC); }
bool serializeBoxNamesReply(struct sbuf_s *dst) { UNUSED(dst); return true; }
void serializeBoxReply(struct sbuf_s *dst) { UNUSED(dst); }
void setConfigBatteryProfileAndWriteEEPROM(uint8_t profileIndex) { UNUSED(profileIndex); }
void setConfigMixerProfileAndWriteEEPROM(uint8_t profileIndex) { UNUSED(profileIndex); }
void setConfigProfileAndWriteEEPROM(uint8_t profileIndex) { UNUSED(profileIndex); }
void setDesiredPosition(const fpVector3_t *pos, int32_t yaw, navSetWaypointFlags_t useMask) { UNUSED(pos); UNUSED(yaw); UNUSED(useMask); }
bool setModeColor(ledModeIndex_e modeIndex, int modeColorIndex, int colorIndex) { UNUSED(modeIndex); UNUSED(modeColorIndex); UNUSED(colorIndex); return false; }
void setRSSIFromMSP(uint8_t newMspRssi) { UNUSED(newMspRssi); }
void setRSSIFromMSP_RC(uint8_t newMspRssi) { UNUSED(newMspRssi); }
void setTaskEnabled(cfTaskId_e taskId, bool newEnabledState) { UNUSED(taskId); UNUSED(newEnabledState); }
const setting_t *settingFind(const char *name) { UNUSED(name); return NULL; }
const setting_t *settingGet(unsigned index) { UNUSED(index); return NULL; }
unsigned settingGetIndex(const setting_t *val) { UNUSED(val); return 0; }
setting_max_t settingGetMax(const setting_t *val) { UNUSED(val); return 0; }
setting_min_t settingGetMin(const setting_t *val) { UNUSED(val); return 0; }
void settingGetName(const setting_t *val, char *buf) { UNUSED(val); if (buf) buf[0] = '\0'; }
pgn_t settingGetPgn(const setting_t *val) { UNUSED(val); return 0; }
void *settingGetValuePointer(const setting_t *val) { UNUSED(val); return NULL; }
size_t settingGetValueSize(const setting_t *val) { UNUSED(val); return 0; }
const char *settingLookupValueName(const setting_t *val, unsigned v) { UNUSED(val); UNUSED(v); return NULL; }
void settingSetString(const setting_t *val, const char *s, size_t size) { UNUSED(val); UNUSED(s); UNUSED(size); }
bool settingsGetParameterGroupIndexes(pgn_t pg, uint16_t *start, uint16_t *end) { UNUSED(pg); UNUSED(start); UNUSED(end); return false; }
void suspendRxSignal(void) {}
void updateHeadingHoldTarget(int16_t heading) { UNUSED(heading); }
vtxDevice_t *vtxCommonDevice(void) { return NULL; }
bool vtxCommonDeviceIsReady(vtxDevice_t *vtxDevice) { UNUSED(vtxDevice); return false; }
vtxDevType_e vtxCommonGetDeviceType(vtxDevice_t *vtxDevice) { UNUSED(vtxDevice); return VTXDEV_UNKNOWN; }
bool vtxCommonGetPitMode(vtxDevice_t *vtxDevice, uint8_t *pOnOff) { UNUSED(vtxDevice); UNUSED(pOnOff); return false; }
void vtxCommonSetPitMode(vtxDevice_t *vtxDevice, uint8_t onoff) { UNUSED(vtxDevice); UNUSED(onoff); }
geoAltitudeConversionMode_e waypointMissionAltConvMode(geoAltitudeDatumFlag_e datumFlag) { UNUSED(datumFlag); return GEO_ALT_RELATIVE; }
void writeEEPROM(void) {}

} // extern "C"

class FcMspArmedSettersTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        armingFlags = 0;
        stateFlags = 0;
        flashfsEraseCallCount = 0;
        crsfBindCallCount = 0;
        srxl2BindCallCount = 0;
        updateModeActivationFlagsCallCount = 0;
        mixerUpdateStateFlagsCallCount = 0;
        servoComputeScalingFactorsCallCount = 0;
        setWaypointCallCount = 0;
        fakeBlackboxMayEditConfig = true;

        memset(modeActivationConditions_SystemArray, 0, sizeof(modeActivationConditions_SystemArray));
        memset(mixerProfiles_SystemArray, 0, sizeof(mixerProfiles_SystemArray));
        memset(motor_disarmed, 0, sizeof(motor_disarmed));
        memset(servoParams_SystemArray, 0, sizeof(servoParams_SystemArray));
        memset(&rxConfig_System, 0, sizeof(rxConfig_System));
    }

    mspResult_e sendCommand(uint16_t cmdId, const uint8_t *payload, size_t payloadLen)
    {
        uint8_t cmdBuf[64];
        uint8_t replyBuf[64];
        memset(cmdBuf, 0, sizeof(cmdBuf));
        memset(replyBuf, 0, sizeof(replyBuf));
        if (payload && payloadLen > 0) {
            memcpy(cmdBuf, payload, payloadLen);
        }

        mspPacket_t cmd = {
            .buf = { .ptr = cmdBuf, .end = cmdBuf + payloadLen },
            .cmd = static_cast<int16_t>(cmdId),
            .flags = 0,
            .result = 0,
        };
        mspPacket_t reply = {
            .buf = { .ptr = replyBuf, .end = replyBuf + sizeof(replyBuf) },
            .cmd = 0,
            .flags = 0,
            .result = 0,
        };
        mspPostProcessFnPtr postProcessFn = NULL;
        return mspFcProcessCommand(&cmd, &reply, &postProcessFn);
    }
};

TEST_F(FcMspArmedSettersTest, DataflashEraseBlockedWhenArmedAllowedWhenDisarmed)
{
    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_DATAFLASH_ERASE, NULL, 0));
    EXPECT_EQ(0, flashfsEraseCallCount);

    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP_DATAFLASH_ERASE, NULL, 0));
    EXPECT_EQ(1, flashfsEraseCallCount);
}

TEST_F(FcMspArmedSettersTest, BetaflightBindCrsfAndSrxl2BlockedWhenArmedAllowedWhenDisarmed)
{
    rxConfigMutable()->receiverType = RX_TYPE_SERIAL;

    // CRSF bind
    rxConfigMutable()->serialrx_provider = SERIALRX_CRSF;
    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP2_BETAFLIGHT_BIND, NULL, 0));
    EXPECT_EQ(0, crsfBindCallCount);

    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP2_BETAFLIGHT_BIND, NULL, 0));
    EXPECT_EQ(1, crsfBindCallCount);

    // SRXL2 bind
    rxConfigMutable()->serialrx_provider = SERIALRX_SRXL2;
    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP2_BETAFLIGHT_BIND, NULL, 0));
    EXPECT_EQ(0, srxl2BindCallCount);

    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP2_BETAFLIGHT_BIND, NULL, 0));
    EXPECT_EQ(1, srxl2BindCallCount);
}

TEST_F(FcMspArmedSettersTest, SetModeRangeBlockedWhenArmedAllowedWhenDisarmed)
{
    modeActivationConditionsMutable(0)->modeId = BOXANGLE;
    modeActivationConditionsMutable(0)->auxChannelIndex = 2;
    modeActivationConditionsMutable(0)->range.startStep = 10;
    modeActivationConditionsMutable(0)->range.endStep = 20;

    // index=0, permanentId=0 (BOXARM), auxChannel=1, startStep=30, endStep=48
    const uint8_t payload[5] = { 0, 0, 1, 30, 48 };

    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SET_MODE_RANGE, payload, sizeof(payload)));
    EXPECT_EQ(BOXANGLE, modeActivationConditions(0)->modeId);
    EXPECT_EQ(2, modeActivationConditions(0)->auxChannelIndex);
    EXPECT_EQ(10, modeActivationConditions(0)->range.startStep);
    EXPECT_EQ(20, modeActivationConditions(0)->range.endStep);
    EXPECT_EQ(0, updateModeActivationFlagsCallCount);

    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP_SET_MODE_RANGE, payload, sizeof(payload)));
    EXPECT_EQ(BOXARM, modeActivationConditions(0)->modeId);
    EXPECT_EQ(1, modeActivationConditions(0)->auxChannelIndex);
    EXPECT_EQ(30, modeActivationConditions(0)->range.startStep);
    EXPECT_EQ(48, modeActivationConditions(0)->range.endStep);
    EXPECT_EQ(1, updateModeActivationFlagsCallCount);
}

TEST_F(FcMspArmedSettersTest, CommonSetMotorMixerBlockedWhenArmedAllowedWhenDisarmed)
{
    primaryMotorMixerMutable(0)->throttle = 1.0f;
    primaryMotorMixerMutable(0)->roll = -0.5f;
    primaryMotorMixerMutable(0)->pitch = 0.5f;
    primaryMotorMixerMutable(0)->yaw = -1.0f;

    // index=0, throttle=3000 (+1.0), roll=2500 (+0.5), pitch=1500 (-0.5), yaw=3000 (+1.0)
    uint8_t payload[9];
    sbuf_t sbuf = { .ptr = payload, .end = payload + sizeof(payload) };
    sbufWriteU8(&sbuf, 0);
    sbufWriteU16(&sbuf, 3000);
    sbufWriteU16(&sbuf, 2500);
    sbufWriteU16(&sbuf, 1500);
    sbufWriteU16(&sbuf, 3000);

    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP2_COMMON_SET_MOTOR_MIXER, payload, sizeof(payload)));
    EXPECT_FLOAT_EQ(1.0f, primaryMotorMixer(0)->throttle);
    EXPECT_FLOAT_EQ(-0.5f, primaryMotorMixer(0)->roll);
    EXPECT_FLOAT_EQ(0.5f, primaryMotorMixer(0)->pitch);
    EXPECT_FLOAT_EQ(-1.0f, primaryMotorMixer(0)->yaw);

    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP2_COMMON_SET_MOTOR_MIXER, payload, sizeof(payload)));
    EXPECT_FLOAT_EQ(1.0f, primaryMotorMixer(0)->throttle);
    EXPECT_FLOAT_EQ(0.5f, primaryMotorMixer(0)->roll);
    EXPECT_FLOAT_EQ(-0.5f, primaryMotorMixer(0)->pitch);
    EXPECT_FLOAT_EQ(1.0f, primaryMotorMixer(0)->yaw);
}

TEST_F(FcMspArmedSettersTest, SetMixerAndInavSetMixerBlockedWhenArmedAllowedWhenDisarmed)
{
    const uint8_t legacyPayload[1] = { 3 };

    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SET_MIXER, legacyPayload, sizeof(legacyPayload)));
    EXPECT_EQ(0, mixerUpdateStateFlagsCallCount);

    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP_SET_MIXER, legacyPayload, sizeof(legacyPayload)));
    EXPECT_EQ(1, mixerUpdateStateFlagsCallCount);

    // MSP2_INAV_SET_MIXER
    mixerConfigMutable()->motorDirectionInverted = 0;
    mixerConfigMutable()->motorstopOnLow = false;
    mixerConfigMutable()->platformType = PLATFORM_MULTIROTOR;
    mixerConfigMutable()->hasFlaps = false;
    mixerConfigMutable()->appliedMixerPreset = 1;

    uint8_t msp2Payload[9];
    sbuf_t sbuf = { .ptr = msp2Payload, .end = msp2Payload + sizeof(msp2Payload) };
    sbufWriteU8(&sbuf, 1);                  // motorDirectionInverted
    sbufWriteU8(&sbuf, 0);                  // unused
    sbufWriteU8(&sbuf, 1);                  // motorstopOnLow
    sbufWriteU8(&sbuf, PLATFORM_AIRPLANE);  // platformType
    sbufWriteU8(&sbuf, 1);                  // hasFlaps
    sbufWriteU16(&sbuf, 42);                // appliedMixerPreset
    sbufWriteU8(&sbuf, 8);                  // ignored
    sbufWriteU8(&sbuf, 8);                  // ignored

    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP2_INAV_SET_MIXER, msp2Payload, sizeof(msp2Payload)));
    EXPECT_EQ(0, mixerConfig()->motorDirectionInverted);
    EXPECT_FALSE(mixerConfig()->motorstopOnLow);
    EXPECT_EQ(PLATFORM_MULTIROTOR, mixerConfig()->platformType);
    EXPECT_FALSE(mixerConfig()->hasFlaps);
    EXPECT_EQ(1, mixerConfig()->appliedMixerPreset);
    EXPECT_EQ(1, mixerUpdateStateFlagsCallCount);

    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP2_INAV_SET_MIXER, msp2Payload, sizeof(msp2Payload)));
    EXPECT_EQ(1, mixerConfig()->motorDirectionInverted);
    EXPECT_TRUE(mixerConfig()->motorstopOnLow);
    EXPECT_EQ(PLATFORM_AIRPLANE, mixerConfig()->platformType);
    EXPECT_TRUE(mixerConfig()->hasFlaps);
    EXPECT_EQ(42, mixerConfig()->appliedMixerPreset);
    EXPECT_EQ(2, mixerUpdateStateFlagsCallCount);
}

TEST_F(FcMspArmedSettersTest, SetMotorBlockedWhenArmedAllowedWhenDisarmed)
{
    for (int i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        motor_disarmed[i] = 1000;
    }

    uint8_t payload[16];
    sbuf_t sbuf = { .ptr = payload, .end = payload + sizeof(payload) };
    for (int i = 0; i < 8; i++) {
        sbufWriteU16(&sbuf, static_cast<uint16_t>(1200 + i * 50));
    }

    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SET_MOTOR, payload, sizeof(payload)));
    for (int i = 0; i < 8 && i < MAX_SUPPORTED_MOTORS; i++) {
        EXPECT_EQ(1000, motor_disarmed[i]);
    }

    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP_SET_MOTOR, payload, sizeof(payload)));
    for (int i = 0; i < 8 && i < MAX_SUPPORTED_MOTORS; i++) {
        EXPECT_EQ(1200 + i * 50, motor_disarmed[i]);
    }
}

TEST_F(FcMspArmedSettersTest, SetServoConfigurationBlockedWhenArmedAllowedWhenDisarmed)
{
    servoParamsMutable(0)->min = 1000;
    servoParamsMutable(0)->max = 2000;
    servoParamsMutable(0)->middle = 1500;
    servoParamsMutable(0)->rate = 100;

    // MSP_SET_SERVO_CONFIGURATION: 1 + 14 bytes
    uint8_t legacyPayload[15];
    sbuf_t sbuf = { .ptr = legacyPayload, .end = legacyPayload + sizeof(legacyPayload) };
    sbufWriteU8(&sbuf, 0);     // servoIndex
    sbufWriteU16(&sbuf, 1100); // min
    sbufWriteU16(&sbuf, 1900); // max
    sbufWriteU16(&sbuf, 1520); // middle
    sbufWriteU8(&sbuf, 80);    // rate
    sbufWriteU8(&sbuf, 0);
    sbufWriteU8(&sbuf, 0);
    sbufWriteU8(&sbuf, 0);
    sbufWriteU32(&sbuf, 0);

    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SET_SERVO_CONFIGURATION, legacyPayload, sizeof(legacyPayload)));
    EXPECT_EQ(1000, servoParams(0)->min);
    EXPECT_EQ(2000, servoParams(0)->max);
    EXPECT_EQ(1500, servoParams(0)->middle);
    EXPECT_EQ(100, servoParams(0)->rate);
    EXPECT_EQ(0, servoComputeScalingFactorsCallCount);

    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP_SET_SERVO_CONFIGURATION, legacyPayload, sizeof(legacyPayload)));
    EXPECT_EQ(1100, servoParams(0)->min);
    EXPECT_EQ(1900, servoParams(0)->max);
    EXPECT_EQ(1520, servoParams(0)->middle);
    EXPECT_EQ(80, servoParams(0)->rate);
    EXPECT_EQ(1, servoComputeScalingFactorsCallCount);
}

TEST_F(FcMspArmedSettersTest, InavSetServoConfigBlockedWhenArmedAllowedWhenDisarmed)
{
    servoParamsMutable(1)->min = 1000;
    servoParamsMutable(1)->max = 2000;
    servoParamsMutable(1)->middle = 1500;
    servoParamsMutable(1)->rate = 100;

    // MSP2_INAV_SET_SERVO_CONFIG: 8 bytes
    uint8_t payload[8];
    sbuf_t sbuf = { .ptr = payload, .end = payload + sizeof(payload) };
    sbufWriteU8(&sbuf, 1);     // servoIndex
    sbufWriteU16(&sbuf, 1150); // min
    sbufWriteU16(&sbuf, 1850); // max
    sbufWriteU16(&sbuf, 1480); // middle
    sbufWriteU8(&sbuf, 90);    // rate

    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP2_INAV_SET_SERVO_CONFIG, payload, sizeof(payload)));
    EXPECT_EQ(1000, servoParams(1)->min);
    EXPECT_EQ(2000, servoParams(1)->max);
    EXPECT_EQ(1500, servoParams(1)->middle);
    EXPECT_EQ(100, servoParams(1)->rate);
    EXPECT_EQ(0, servoComputeScalingFactorsCallCount);

    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP2_INAV_SET_SERVO_CONFIG, payload, sizeof(payload)));
    EXPECT_EQ(1150, servoParams(1)->min);
    EXPECT_EQ(1850, servoParams(1)->max);
    EXPECT_EQ(1480, servoParams(1)->middle);
    EXPECT_EQ(90, servoParams(1)->rate);
    EXPECT_EQ(1, servoComputeScalingFactorsCallCount);
}

TEST_F(FcMspArmedSettersTest, InflightLegitimateSettersStillAllowedWhenArmed)
{
    // Verify MSP_SET_WP is NOT blocked while armed
    uint8_t wpPayload[21];
    sbuf_t sbuf = { .ptr = wpPayload, .end = wpPayload + sizeof(wpPayload) };
    sbufWriteU8(&sbuf, 1);                      // wp_no
    sbufWriteU8(&sbuf, NAV_WP_ACTION_WAYPOINT); // action
    sbufWriteU32(&sbuf, 370000000);             // lat
    sbufWriteU32(&sbuf, 1220000000);            // lon
    sbufWriteU32(&sbuf, 5000);                  // alt
    sbufWriteU16(&sbuf, 0);                     // p1
    sbufWriteU16(&sbuf, 0);                     // p2
    sbufWriteU16(&sbuf, 0);                     // p3
    sbufWriteU8(&sbuf, NAV_WP_FLAG_LAST);       // flag

    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP_SET_WP, wpPayload, sizeof(wpPayload)));
    EXPECT_EQ(1, setWaypointCallCount);
}
