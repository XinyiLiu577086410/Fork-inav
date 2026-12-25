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

// Regression tests for armed guards on MSP_SIMULATOR and MSP_SET_PASSTHROUGH:
// 1. mspProcessSimulatorCommand() must reject MSP_SIMULATOR during real armed
//    flight (not already in SIMULATOR_MODE_HITL / SIMULATOR_MODE_SITL) without
//    calling fcReboot() or mutating simulatorData.flags / sensor state.
// 2. Even while armed in an active HITL or SITL session, MSP_SIMULATOR must
//    continue accepting legitimate simulator stream frames, while still
//    refusing reboot payloads (non-zero flags without HITL_ENABLE/HITL_SITL_MODE).
// 3. mspFcSetPassthroughCommand() must reject all passthrough modes
//    (SERIAL_ID, SERIAL_FUNCTION_ID, ESC_4WAY, and legacy empty payload) while
//    armed, while preserving normal disarmed behavior.

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "gtest/gtest.h"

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

    #include "config/feature.h"
    #include "config/parameter_group.h"
    #include "config/parameter_group_ids.h"

    #include "drivers/barometer/barometer_msp.h"
    #include "drivers/compass/compass_msp.h"
    #include "drivers/display.h"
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
    #include "io/serial_4way.h"
    #include "io/vtx.h"

    #include "msp/msp.h"
    #include "msp/msp_protocol.h"
    #include "msp/msp_serial.h"

    #include "navigation/navigation.h"
#ifdef __cplusplus
    #define _Static_assert static_assert
#endif
    #include "navigation/navigation_private.h"
#ifdef __cplusplus
    #undef _Static_assert
#endif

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

// Observable stub state for verifying side effects
static int fcRebootCalls = 0;
static bool lastRebootBootloader = false;
static int disarmCalls = 0;
static int esc4wayInitCalls = 0;
static serialPort_t fakePassthroughPort = {};
static serialPortUsage_t fakePassthroughUsage = {};
static serialPortConfig_t fakePassthroughConfig = {};
static uint32_t fakeFeatures = 0;
static uint32_t fakeSensors = 0;

// Minimal PG storage and globals required to link the real fc/fc_msp.c
extern "C" {
    PG_REGISTER(accelerometerConfig_t, accelerometerConfig, PG_ACCELEROMETER_CONFIG, 0);
    PG_REGISTER_ARRAY(adjustmentRange_t, MAX_ADJUSTMENT_RANGE_COUNT, adjustmentRanges, PG_ADJUSTMENT_RANGE_CONFIG, 0);
    PG_REGISTER(barometerConfig_t, barometerConfig, PG_BAROMETER_CONFIG, 0);
    PG_REGISTER(batteryMetersConfig_t, batteryMetersConfig, PG_BATTERY_METERS_CONFIG, 0);
    PG_REGISTER(blackboxConfig_t, blackboxConfig, PG_BLACKBOX_CONFIG, 0);
    PG_REGISTER(boardAlignment_t, boardAlignment, PG_BOARD_ALIGNMENT, 0);
    PG_REGISTER(compassConfig_t, compassConfig, PG_COMPASS_CONFIG, 0);
    PG_REGISTER_PROFILE(ezTuneSettings_t, ezTune, PG_EZ_TUNE, 0);
    PG_REGISTER(failsafeConfig_t, failsafeConfig, PG_FAILSAFE_CONFIG, 0);
    PG_REGISTER_ARRAY(navFwAutolandApproach_t, MAX_FW_LAND_APPOACH_SETTINGS, fwAutolandApproachConfig, PG_FW_AUTOLAND_APPROACH_CONFIG, 0);
    PG_REGISTER(gpsConfig_t, gpsConfig, PG_GPS_CONFIG, 0);
    PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);
    PG_REGISTER(ledStripConfig_t, ledStripConfig, PG_LED_STRIP_CONFIG, 0);
    PG_REGISTER_ARRAY(logicCondition_t, MAX_LOGIC_CONDITIONS, logicConditions, PG_LOGIC_CONDITIONS, 0);
    PG_REGISTER_ARRAY(mixerProfile_t, MAX_MIXER_PROFILE_COUNT, mixerProfiles, PG_MIXER_PROFILE, 0);
    PG_REGISTER_ARRAY(modeActivationCondition_t, MAX_MODE_ACTIVATION_CONDITION_COUNT, modeActivationConditions, PG_MODE_ACTIVATION_PROFILE, 0);
    PG_REGISTER(motorConfig_t, motorConfig, PG_MOTOR_CONFIG, 0);
    PG_REGISTER(navConfig_t, navConfig, PG_NAV_CONFIG, 0);
    PG_REGISTER(opticalFlowConfig_t, opticalFlowConfig, PG_OPFLOW_CONFIG, 0);
    PG_REGISTER(osdConfig_t, osdConfig, PG_OSD_CONFIG, 0);
    PG_REGISTER_ARRAY(osdCustomElement_t, MAX_CUSTOM_ELEMENTS, osdCustomElements, PG_OSD_CUSTOM_ELEMENTS_CONFIG, 0);
    PG_REGISTER(osdLayoutsConfig_t, osdLayoutsConfig, PG_OSD_LAYOUTS_CONFIG, 0);
    PG_REGISTER_PROFILE(pidProfile_t, pidProfile, PG_PID_PROFILE, 0);
    PG_REGISTER(pitotmeterConfig_t, pitotmeterConfig, PG_PITOTMETER_CONFIG, 0);
    PG_REGISTER(positionEstimationConfig_t, positionEstimationConfig, PG_POSITION_ESTIMATION_CONFIG, 0);
    PG_REGISTER_ARRAY(programmingPid_t, MAX_PROGRAMMING_PID_COUNT, programmingPids, PG_PROGRAMMING_PID, 0);
    PG_REGISTER(rangefinderConfig_t, rangefinderConfig, PG_RANGEFINDER_CONFIG, 0);
    PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);
    PG_REGISTER(reversibleMotorsConfig_t, reversibleMotorsConfig, PG_REVERSIBLE_MOTORS_CONFIG, 0);
    PG_REGISTER(rxConfig_t, rxConfig, PG_RX_CONFIG, 0);
    PG_REGISTER_ARRAY(navSafeHome_t, MAX_SAFE_HOMES, safeHomeConfig, PG_SAFE_HOME_CONFIG, 0);
    PG_REGISTER(serialConfig_t, serialConfig, PG_SERIAL_CONFIG, 0);
    PG_REGISTER(servoConfig_t, servoConfig, PG_SERVO_CONFIG, 0);
    PG_REGISTER_ARRAY(servoParam_t, MAX_SUPPORTED_SERVOS, servoParams, PG_SERVO_PARAMS, 0);
    PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 0);
    PG_REGISTER_ARRAY(tempSensorConfig_t, MAX_TEMP_SENSORS, tempSensorConfig, PG_TEMP_SENSOR_CONFIG, 0);
    PG_REGISTER(timeConfig_t, timeConfig, PG_TIME_CONFIG, 0);
    PG_REGISTER(vtxSettingsConfig_t, vtxSettingsConfig, PG_VTX_SETTINGS_CONFIG, 0);

    const char *const targetName = "UNIT_TEST";
    const char *const shortGitRevision = "00000000";
    const char *const buildDate = "Jan 01 2026";
    const char *const buildTime = "00:00:00";

    uint32_t armingFlags = 0;
    uint32_t stateFlags = 0;
    int32_t debug[DEBUG32_VALUE_COUNT] = {};
    timeDelta_t cycleTime = 0;
    uint16_t averageSystemLoadPercent = 0;
    uint8_t requestedSensors[SENSOR_INDEX_COUNT] = {};
    simulatorData_t simulatorData = {};

    acc_t acc = {};
    gyro_t gyro = {};
    baro_t baro = {};
    mag_t mag = {};
    opflow_t opflow = {};
    attitudeEulerAngles_t attitude = {};
    gpsSolutionData_t gpsSol = {};
    gpsSolutionData_t gpsSolDRV = {};
    gpsReceiverData_t gpsState = {};
    gpsStatistics_t gpsStats = {};
    navSystemStatus_t NAV_Status = {};
    navigationPosControl_t posControl = {};
    radar_pois_t radar_pois[RADAR_MAX_POIS] = {};
    uint32_t GPS_distanceToHome = 0;
    int16_t GPS_directionToHome = 0;
    uint16_t navDesiredHeading = 0;

    int16_t motor[MAX_SUPPORTED_MOTORS] = {};
    int16_t motor_disarmed[MAX_SUPPORTED_MOTORS] = {};
    int16_t servo[MAX_SUPPORTED_SERVOS] = {};
    rxRuntimeConfig_t rxRuntimeConfig = {};
    rxLinkStatistics_t rxLinkStatistics = {};
    const batteryProfile_t *currentBatteryProfile = NULL;
    const controlConfig_t *currentControlProfile = NULL;
    timerHardware_t timerHardware[1] = {};
    const int timerHardwareCount = 0;

    void _logf(logTopic_e topic, unsigned level, const char *fmt, ...)
    {
        (void)topic;
        (void)level;
        (void)fmt;
    }

    void fcReboot(bool bootLoader)
    {
        fcRebootCalls++;
        lastRebootBootloader = bootLoader;
    }

    void disarm(disarmReason_e disarmReason)
    {
        (void)disarmReason;
        disarmCalls++;
        DISABLE_ARMING_FLAG(ARMED);
    }

    uint8_t esc4wayInit(void)
    {
        esc4wayInitCalls++;
        return 4;
    }

    void esc4wayProcess(struct serialPort_s *mspPort) { (void)mspPort; }

    serialPortConfig_t *findSerialPortConfig(serialPortFunction_e function)
    {
        (void)function;
        return &fakePassthroughConfig;
    }

    serialPortUsage_t *findSerialPortUsageByIdentifier(serialPortIdentifier_e identifier)
    {
        (void)identifier;
        return &fakePassthroughUsage;
    }

    void serialPassthrough(serialPort_t *left, serialPort_t *right, serialConsumer *leftC, serialConsumer *rightC)
    {
        (void)left; (void)right; (void)leftC; (void)rightC;
    }

    bool feature(uint32_t mask) { return (fakeFeatures & mask) != 0; }
    void featureSet(uint32_t mask) { fakeFeatures |= mask; }
    void featureClearAll(void) { fakeFeatures = 0; }
    uint32_t featureMask(void) { return fakeFeatures; }
    bool sensors(uint32_t mask) { return (fakeSensors & mask) != 0; }
    void sensorsSet(uint32_t mask) { fakeSensors |= mask; }

    uint8_t accGetCalibrationAxisFlags(void) { return 0; }
    void accStartCalibration(void) {}
    bool activateForcedLanding(void) { return false; }
    bool activateRTHMode(void) { return false; }
    int32_t baroGetLatestAltitude(void) { return 0; }
    void baroStartCalibration(void) {}
    bool batteryUsesCapacityThresholds(void) { return false; }
    bool batteryWasFullWhenPluggedIn(void) { return false; }
    bool blackboxMayEditConfig(void) { return false; }
    uint8_t calculateBatteryPercentage(void) { return 0; }
    void crsfBind(void) {}
    bool displayReadCharWithAttr(displayPort_t *instance, uint8_t x, uint8_t y, uint16_t *c, textAttributes_t *attr) { (void)instance; (void)x; (void)y; (void)c; (void)attr; return false; }
    int displayWriteFontCharacter(displayPort_t *instance, uint16_t addr, const osdCharacter_t *chr) { (void)instance; (void)addr; (void)chr; return 0; }
    void ezTuneUpdate(void) {}
    void fakeRangefindersSetData(int32_t data) { (void)data; }
    bool fcSetArmState(bool arm) { (void)arm; return false; }
    const box_t *findBoxByActiveBoxId(uint8_t activeBoxId) { (void)activeBoxId; return NULL; }
    const box_t *findBoxByPermanentId(uint8_t permanentId) { (void)permanentId; return NULL; }
    adsbVehicle_t *findVehicle(uint8_t index) { (void)index; return NULL; }
    adsbVehicle_t *findVehicleForAlert(uint32_t a, uint32_t w, int32_t v) { (void)a; (void)w; (void)v; return NULL; }
    adsbVehicle_t *findVehicleForWarning(uint32_t w, int32_t v) { (void)w; (void)v; return NULL; }
    bool geoConvertGeodeticToLocal(fpVector3_t *pos, const gpsOrigin_t *origin, const gpsLocation_t *llh, geoAltitudeConversionMode_e altConv) { (void)pos; (void)origin; (void)llh; (void)altConv; return false; }
    bool geoConvertLocalToGeodetic(gpsLocation_t *llh, const gpsOrigin_t *origin, const fpVector3_t *pos) { (void)llh; (void)origin; (void)pos; return false; }
    adsbVehicleStatus_t *getAdsbStatus(void) { return NULL; }
    float getAirspeedEstimate(void) { return 0.0f; }
    int16_t getAmperage(void) { return 0; }
    uint8_t getBatteryCellCount(void) { return 0; }
    uint32_t getBatteryRemainingCapacity(void) { return 0; }
    batteryState_e getBatteryState(void) { return BATTERY_NOT_PRESENT; }
    uint16_t getBatteryVoltage(void) { return 0; }
    uint8_t getConfigBatteryProfile(void) { return 0; }
    uint8_t getConfigMixerProfile(void) { return 0; }
    uint8_t getConfigProfile(void) { return 0; }
    unsigned getCurrentLayout(void) { return 0; }
    float getEstimatedActualPosition(int axis) { (void)axis; return 0.0f; }
    float getEstimatedActualVelocity(int axis) { (void)axis; return 0.0f; }
    float getEstimatedHorizontalWindSpeed(uint16_t *angle) { (void)angle; return 0.0f; }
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
    uint16_t getMaxThrottle(void) { return 2000; }
    int32_t getMWhDrawn(void) { return 0; }
    int32_t getPower(void) { return 0; }
    uint16_t getRSSI(void) { return 0; }
    rssiSource_e getRSSISource(void) { return RSSI_SOURCE_NONE; }
    bool getSensorTemperature(uint8_t sensorIndex, int16_t *temperature) { (void)sensorIndex; (void)temperature; return false; }
    int16_t getThrottlePercent(bool allowNegative) { (void)allowNegative; return 0; }
    void getWaypoint(uint8_t wpNumber, navWaypoint_t *wpData) { (void)wpNumber; (void)wpData; }
    int getWaypointCount(void) { return 0; }
    void gpsProcessNewDriverData(void) {}
    void gpsProcessNewSolutionData(bool updated) { (void)updated; }
    bool gpsUbloxSendCommand(uint8_t *rawCommand, uint16_t commandLen, uint16_t timeout) { (void)rawCommand; (void)commandLen; (void)timeout; return false; }
    int32_t gvGet(uint8_t index) { (void)index; return 0; }
    void gvSet(uint8_t index, int32_t value) { (void)index; (void)value; }
    int16_t gyroRateDps(int axis) { (void)axis; return 0; }
    void initActiveBoxIds(void) {}
    bool isEnvironmentOkForCalculatingADSBDistanceBearing(void) { return false; }
    bool isEstimatedWindSpeedValid(void) { return false; }
    int isGCSValid(void) { return 0; }
    bool isGpsUblox(void) { return false; }
    bool isHardwareHealthy(void) { return true; }
    bool isMspConfigActive(bool isActive) { (void)isActive; return false; }
    bool isWaypointListValid(void) { return false; }
    void loadCustomServoMixer(void) {}
    bool loadNonVolatileWaypointList(bool clearIfLoaded) { (void)clearIfLoaded; return false; }
    int32_t logicConditionGetValue(int8_t conditionId) { (void)conditionId; return 0; }
    timeUs_t micros(void) { return 0; }
    void mixerUpdateStateFlags(void) {}
    void mspGPSReceiveNewData(const uint8_t *bufferPtr, unsigned int dataSize) { (void)bufferPtr; (void)dataSize; }
    void mspHeadTrackerReceiverNewData(uint8_t *data, unsigned int dataSize) { (void)data; (void)dataSize; }
    void mspOpflowReceiveNewData(uint8_t *bufferPtr, unsigned int dataSize) { (void)bufferPtr; (void)dataSize; }
    void mspOverrideSetFlightAxisAngleOverride(uint8_t m, int16_t r, int16_t p, int16_t y) { (void)m; (void)r; (void)p; (void)y; }
    void mspOverrideSetFlightAxisRateOverride(uint8_t m, int16_t r, int16_t p, int16_t y) { (void)m; (void)r; (void)p; (void)y; }
    void mspPitotmeterReceiveNewData(uint8_t *bufferPtr, unsigned int dataSize) { (void)bufferPtr; (void)dataSize; }
    void mspRangefinderReceiveNewData(uint8_t *bufferPtr, unsigned int dataSize) { (void)bufferPtr; (void)dataSize; }
    const navEstimatedPosVel_t *navGetCurrentActualPositionAndVelocity(void) { static navEstimatedPosVel_t z = {}; return &z; }
    navigationFSMStateFlags_t navGetCurrentStateFlags(void) { return (navigationFSMStateFlags_t)0; }
    bool navSetActiveWaypointIndex(uint8_t index) { (void)index; return false; }
    bool navSetCruiseHeading(int32_t headingCd) { (void)headingCd; return false; }
    uint32_t navigationGetLoiterRadiusOverride(void) { return 0; }
    bool navigationIsControllingThrottle(void) { return false; }
    bool navigationSetAltitudeTargetWithDatum(geoAltitudeDatumFlag_e datumFlag, int32_t targetAltitudeCm) { (void)datumFlag; (void)targetAltitudeCm; return false; }
    void navigationSetLoiterRadiusOverride(uint32_t loiterRadiusCm) { (void)loiterRadiusCm; }
    void navigationUsePIDs(void) {}
    void onNewGPSData(void) {}
    void opflowStartCalibration(void) {}
    void osdDrawCustomItem(uint8_t item) { (void)item; }
    void osdEraseCustomItem(uint8_t item) { (void)item; }
    int osdGetActiveLayout(bool *overridden) { (void)overridden; return 0; }
    displayPort_t *osdGetDisplayPort(void) { return NULL; }
    void osdOverrideLayout(int layout, timeMs_t duration) { (void)layout; (void)duration; }
    void osdStartFullRedraw(void) {}
    void packBoxModeFlags(struct boxBitmask_s *mspBoxModeFlags) { (void)mspBoxModeFlags; }
    uint16_t packSensorStatus(void) { return 0; }
    void pgResetCurrent(const pgRegistry_t *reg) { (void)reg; }
    const pidBank_t *pidBank(void) { static pidBank_t b = {}; return &b; }
    pidBank_t *pidBankMutable(void) { static pidBank_t b = {}; return &b; }
    bool pidInitFilters(void) { return true; }
    int32_t programmingPidGetOutput(uint8_t i) { (void)i; return 0; }
    void programmingPidInit(void) {}
    int32_t rangefinderGetLatestAltitude(void) { return 0; }
    void readEEPROM(void) {}
    void reevaluateLedConfig(void) {}
    void resetEEPROM(void) {}
    void resetFwAutolandApproach(int8_t idx) { (void)idx; }
    void resumeRxSignal(void) {}
    bool rtcGet(rtcTime_t *t) { (void)t; return false; }
    bool rtcGetDateTime(dateTime_t *dt) { (void)dt; return false; }
    bool rtcSet(rtcTime_t *t) { (void)t; return false; }
    uint16_t rtcTimeGetMillis(rtcTime_t *t) { (void)t; return 0; }
    int32_t rtcTimeGetSeconds(rtcTime_t *t) { (void)t; return 0; }
    rtcTime_t rtcTimeMake(int32_t secs, uint16_t millis) { (void)secs; (void)millis; return 0; }
    int16_t rxGetChannelValue(unsigned channelNumber) { (void)channelNumber; return 1500; }
    void rxMspAuxOverlaySet(uint8_t channelIndex, uint16_t value) { (void)channelIndex; (void)value; }
    void rxMspFrameReceive(uint16_t *frame, int channelCount) { (void)frame; (void)channelCount; }
    void rxSimSetChannelValue(uint16_t *values, uint8_t count) { (void)values; (void)count; }
    void rxSimSetFailsafe(const bool value) { (void)value; }
    void rxSimSetRssi(const uint16_t value) { (void)value; }
    void rxUpdateRSSISource(void) {}
    bool saveNonVolatileWaypointList(void) { return false; }
    void schedulePidGainsUpdate(void) {}
    serialPortConfig_t *serialFindPortConfiguration(serialPortIdentifier_e identifier) { (void)identifier; return NULL; }
    bool serialIsPortAvailable(serialPortIdentifier_e identifier) { (void)identifier; return false; }
    bool serializeBoxNamesReply(struct sbuf_s *dst) { (void)dst; return true; }
    void serializeBoxReply(struct sbuf_s *dst) { (void)dst; }
    void servoComputeScalingFactors(uint8_t servoIndex) { (void)servoIndex; }
    void setConfigBatteryProfileAndWriteEEPROM(uint8_t profileIndex) { (void)profileIndex; }
    void setConfigMixerProfileAndWriteEEPROM(uint8_t profileIndex) { (void)profileIndex; }
    void setConfigProfileAndWriteEEPROM(uint8_t profileIndex) { (void)profileIndex; }
    void setDesiredPosition(const fpVector3_t *pos, int32_t yaw, navSetWaypointFlags_t useMask) { (void)pos; (void)yaw; (void)useMask; }
    bool setModeColor(ledModeIndex_e modeIndex, int modeColorIndex, int colorIndex) { (void)modeIndex; (void)modeColorIndex; (void)colorIndex; return false; }
    void setRSSIFromMSP(uint8_t newMspRssi) { (void)newMspRssi; }
    void setRSSIFromMSP_RC(uint8_t newMspRssi) { (void)newMspRssi; }
    void setTaskEnabled(cfTaskId_e taskId, bool newEnabledState) { (void)taskId; (void)newEnabledState; }
    void setWaypoint(uint8_t wpNumber, const navWaypoint_t *wpData) { (void)wpNumber; (void)wpData; }
    const setting_t *settingFind(const char *name) { (void)name; return NULL; }
    const setting_t *settingGet(unsigned index) { (void)index; return NULL; }
    unsigned settingGetIndex(const setting_t *val) { (void)val; return 0; }
    setting_max_t settingGetMax(const setting_t *val) { (void)val; return 0; }
    setting_min_t settingGetMin(const setting_t *val) { (void)val; return 0; }
    void settingGetName(const setting_t *val, char *buf) { (void)val; if (buf) buf[0] = '\0'; }
    pgn_t settingGetPgn(const setting_t *val) { (void)val; return 0; }
    void *settingGetValuePointer(const setting_t *val) { (void)val; return NULL; }
    size_t settingGetValueSize(const setting_t *val) { (void)val; return 0; }
    const char *settingLookupValueName(const setting_t *val, unsigned v) { (void)val; (void)v; return NULL; }
    void settingSetString(const setting_t *val, const char *s, size_t size) { (void)val; (void)s; (void)size; }
    bool settingsGetParameterGroupIndexes(pgn_t pg, uint16_t *start, uint16_t *end) { (void)pg; (void)start; (void)end; return false; }
    void srxl2Bind(void) {}
    void suspendRxSignal(void) {}
    void updateHeadingHoldTarget(int16_t heading) { (void)heading; }
    void updateUsedModeActivationConditionFlags(void) {}
    vtxDevice_t *vtxCommonDevice(void) { return NULL; }
    bool vtxCommonDeviceIsReady(vtxDevice_t *vtxDevice) { (void)vtxDevice; return false; }
    vtxDevType_e vtxCommonGetDeviceType(vtxDevice_t *vtxDevice) { (void)vtxDevice; return VTXDEV_UNKNOWN; }
    bool vtxCommonGetPitMode(vtxDevice_t *vtxDevice, uint8_t *pOnOff) { (void)vtxDevice; (void)pOnOff; return false; }
    void vtxCommonSetPitMode(vtxDevice_t *vtxDevice, uint8_t onoff) { (void)vtxDevice; (void)onoff; }
    geoAltitudeConversionMode_e waypointMissionAltConvMode(geoAltitudeDatumFlag_e datumFlag) { (void)datumFlag; return GEO_ALT_RELATIVE; }
    void writeEEPROM(void) {}
}

namespace {

class FcMspArmedGuardTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        armingFlags = 0;
        stateFlags = 0;
        fakeFeatures = 0;
        fakeSensors = 0;
        fcRebootCalls = 0;
        lastRebootBootloader = false;
        disarmCalls = 0;
        esc4wayInitCalls = 0;

        memset(&simulatorData, 0, sizeof(simulatorData));
        memset(&attitude, 0, sizeof(attitude));
        memset(&acc, 0, sizeof(acc));
        memset(&gyro, 0, sizeof(gyro));
        memset(&fakePassthroughPort, 0, sizeof(fakePassthroughPort));
        memset(&fakePassthroughUsage, 0, sizeof(fakePassthroughUsage));
        memset(&fakePassthroughConfig, 0, sizeof(fakePassthroughConfig));
        fakePassthroughUsage.serialPort = &fakePassthroughPort;
        fakePassthroughConfig.identifier = SERIAL_PORT_USART1;
    }

    mspResult_e sendCommand(uint16_t cmdId, const uint8_t *payload, size_t payloadLen,
                            uint8_t *replyBuf, size_t replyCap, size_t *replyLen,
                            mspPostProcessFnPtr *postProcessFn)
    {
        mspPacket_t cmd = {};
        cmd.cmd = cmdId;
        cmd.buf.ptr = const_cast<uint8_t *>(payload);
        cmd.buf.end = const_cast<uint8_t *>(payload) + payloadLen;

        mspPacket_t reply = {};
        reply.buf.ptr = replyBuf;
        reply.buf.end = replyBuf + replyCap;

        if (postProcessFn) {
            *postProcessFn = NULL;
        }

        const mspResult_e res = mspFcProcessCommand(&cmd, &reply, postProcessFn);
        if (replyLen) {
            *replyLen = static_cast<size_t>(reply.buf.ptr - replyBuf);
        }
        return res;
    }

    // Build a full SIMULATOR_MSP_VERSION_2 packet with HITL_ENABLE and distinct attitude/IMU values.
    size_t buildV2HitlSensorPacket(uint8_t *buf, uint8_t flags, int16_t roll, int16_t pitch, int16_t yaw)
    {
        sbuf_t s = {};
        sbufInit(&s, buf, buf + 128);
        sbufWriteU8(&s, SIMULATOR_MSP_VERSION_2);
        sbufWriteU8(&s, flags);
        // GPS block (24 bytes): fixType(1) + numSat(1) + lat(4) + lon(4) + alt(4) + speed(2) + course(2) + velNED(6)
        for (int i = 0; i < 24; i++) {
            sbufWriteU8(&s, 0);
        }
        // Attitude (6 bytes)
        sbufWriteU16(&s, static_cast<uint16_t>(roll));
        sbufWriteU16(&s, static_cast<uint16_t>(pitch));
        sbufWriteU16(&s, static_cast<uint16_t>(yaw));
        // Accel (6 bytes): 0, 0, 1000 (1G)
        sbufWriteU16(&s, 0);
        sbufWriteU16(&s, 0);
        sbufWriteU16(&s, 1000);
        // Gyro (6 bytes): 16, 32, 48
        sbufWriteU16(&s, 16);
        sbufWriteU16(&s, 32);
        sbufWriteU16(&s, 48);
        // Baro (4 bytes) + Mag (6 bytes) + Vbat (1 byte)
        sbufWriteU32(&s, 101325);
        sbufWriteU16(&s, 0);
        sbufWriteU16(&s, 0);
        sbufWriteU16(&s, 0);
        sbufWriteU8(&s, 160);
        return static_cast<size_t>(s.ptr - buf);
    }
};

TEST_F(FcMspArmedGuardTest, SimulatorRebootPayloadRejectedWhileArmedNonSim)
{
    ENABLE_ARMING_FLAG(ARMED);
    simulatorData.flags = HITL_RESET_FLAGS;

    uint8_t reply[64];
    size_t replyLen = 0;

    // 2-byte v2 reboot payload [0x02, 0x02]
    const uint8_t payloadV2[] = { SIMULATOR_MSP_VERSION_2, 0x02 };
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SIMULATOR, payloadV2, sizeof(payloadV2), reply, sizeof(reply), &replyLen, NULL));
    EXPECT_EQ(0, fcRebootCalls);
    EXPECT_EQ(0u, simulatorData.flags);

    // 3-byte v3 reboot payload [0x03, 0x02, 0x00]
    const uint8_t payloadV3[] = { SIMULATOR_MSP_VERSION_3, 0x02, 0x00 };
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SIMULATOR, payloadV3, sizeof(payloadV3), reply, sizeof(reply), &replyLen, NULL));
    EXPECT_EQ(0, fcRebootCalls);
    EXPECT_EQ(0u, simulatorData.flags);
}

TEST_F(FcMspArmedGuardTest, SimulatorHitlEnableRejectedWhileArmedNonSim)
{
    ENABLE_ARMING_FLAG(ARMED);
    attitude.values.roll = 123;
    attitude.values.pitch = -45;
    attitude.values.yaw = 900;

    uint8_t packet[128];
    const size_t packetLen = buildV2HitlSensorPacket(packet, HITL_ENABLE, 500, 600, 700);
    uint8_t reply[64];
    size_t replyLen = 0;

    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SIMULATOR, packet, packetLen, reply, sizeof(reply), &replyLen, NULL));
    EXPECT_FALSE(ARMING_FLAG(SIMULATOR_MODE_HITL));
    EXPECT_EQ(0u, simulatorData.flags);
    EXPECT_EQ(123, attitude.values.roll);
    EXPECT_EQ(-45, attitude.values.pitch);
    EXPECT_EQ(900, attitude.values.yaw);
    EXPECT_EQ(0, fcRebootCalls);
}

TEST_F(FcMspArmedGuardTest, SimulatorSitlModeFlagRejectedWhileArmedNonSim)
{
    ENABLE_ARMING_FLAG(ARMED);

    const uint8_t payload[] = {
        SIMULATOR_MSP_VERSION_3,
        static_cast<uint8_t>(HITL_SITL_MODE & 0xFF),
        static_cast<uint8_t>((HITL_SITL_MODE >> 8) & 0xFF)
    };
    uint8_t reply[64];
    size_t replyLen = 0;

    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SIMULATOR, payload, sizeof(payload), reply, sizeof(reply), &replyLen, NULL));
    EXPECT_EQ(0u, simulatorData.flags);
}

TEST_F(FcMspArmedGuardTest, SimulatorDataFramesAcceptedWhileArmedInActiveHitl)
{
    ENABLE_ARMING_FLAG(ARMED);
    ENABLE_ARMING_FLAG(SIMULATOR_MODE_HITL);

    uint8_t packet[128];
    const size_t packetLen = buildV2HitlSensorPacket(packet, HITL_ENABLE, 150, -250, 1800);
    uint8_t reply[64];
    size_t replyLen = 0;

    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP_SIMULATOR, packet, packetLen, reply, sizeof(reply), &replyLen, NULL));
    EXPECT_EQ(0, fcRebootCalls);
    EXPECT_TRUE(ARMING_FLAG(SIMULATOR_MODE_HITL));
    EXPECT_EQ(150, attitude.values.roll);
    EXPECT_EQ(-250, attitude.values.pitch);
    EXPECT_EQ(1800, attitude.values.yaw);
    EXPECT_FLOAT_EQ(1.0f, acc.accADCf[Z]);
    EXPECT_FLOAT_EQ(1.0f, gyro.gyroADCf[X]);
    EXPECT_GT(replyLen, 0u);
}

TEST_F(FcMspArmedGuardTest, SimulatorDataFramesAcceptedWhileArmedInActiveSitl)
{
    ENABLE_ARMING_FLAG(ARMED);
    ENABLE_ARMING_FLAG(SIMULATOR_MODE_SITL);

    const uint8_t payload[] = {
        SIMULATOR_MSP_VERSION_3,
        static_cast<uint8_t>(HITL_SITL_MODE & 0xFF),
        static_cast<uint8_t>((HITL_SITL_MODE >> 8) & 0xFF)
    };
    uint8_t reply[64];
    size_t replyLen = 0;

    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP_SIMULATOR, payload, sizeof(payload), reply, sizeof(reply), &replyLen, NULL));
    EXPECT_EQ(0, fcRebootCalls);
    EXPECT_EQ(HITL_SITL_MODE, simulatorData.flags);
    EXPECT_GT(replyLen, 0u);
}

TEST_F(FcMspArmedGuardTest, SimulatorRebootPayloadRejectedWhileArmedEvenInSimMode)
{
    uint8_t reply[64];
    size_t replyLen = 0;

    // Active HITL + ARMED
    ENABLE_ARMING_FLAG(ARMED);
    ENABLE_ARMING_FLAG(SIMULATOR_MODE_HITL);
    simulatorData.flags = HITL_ENABLE;

    const uint8_t payloadV2[] = { SIMULATOR_MSP_VERSION_2, 0x02 };
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SIMULATOR, payloadV2, sizeof(payloadV2), reply, sizeof(reply), &replyLen, NULL));
    EXPECT_EQ(0, fcRebootCalls);
    EXPECT_EQ(HITL_ENABLE, simulatorData.flags);

    // Active SITL + ARMED
    DISABLE_ARMING_FLAG(SIMULATOR_MODE_HITL);
    ENABLE_ARMING_FLAG(SIMULATOR_MODE_SITL);
    simulatorData.flags = HITL_SITL_MODE;

    const uint8_t payloadV3[] = { SIMULATOR_MSP_VERSION_3, 0x02, 0x00 };
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SIMULATOR, payloadV3, sizeof(payloadV3), reply, sizeof(reply), &replyLen, NULL));
    EXPECT_EQ(0, fcRebootCalls);
    EXPECT_EQ(HITL_SITL_MODE, simulatorData.flags);
}

TEST_F(FcMspArmedGuardTest, SimulatorDisarmedHitlEnableAndRebootStillWork)
{
    uint8_t packet[128];
    const size_t packetLen = buildV2HitlSensorPacket(packet, HITL_ENABLE, 42, -84, 360);
    uint8_t reply[64];
    size_t replyLen = 0;

    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP_SIMULATOR, packet, packetLen, reply, sizeof(reply), &replyLen, NULL));
    EXPECT_TRUE(ARMING_FLAG(SIMULATOR_MODE_HITL));
    EXPECT_EQ(42, attitude.values.roll);
    EXPECT_EQ(0, fcRebootCalls);

    const uint8_t rebootPayload[] = { SIMULATOR_MSP_VERSION_2, 0x02 };
    EXPECT_EQ(MSP_RESULT_NO_REPLY, sendCommand(MSP_SIMULATOR, rebootPayload, sizeof(rebootPayload), reply, sizeof(reply), &replyLen, NULL));
    EXPECT_EQ(1, fcRebootCalls);
    EXPECT_FALSE(lastRebootBootloader);
}

TEST_F(FcMspArmedGuardTest, SimulatorStopSignalRejectedInRealFlightButAllowedInHitl)
{
    uint8_t reply[64];
    size_t replyLen = 0;
    const uint8_t stopPayload[] = { SIMULATOR_MSP_VERSION_2, 0x00 };

    // Real armed flight: rejected, must NOT disarm
    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SIMULATOR, stopPayload, sizeof(stopPayload), reply, sizeof(reply), &replyLen, NULL));
    EXPECT_TRUE(ARMING_FLAG(ARMED));
    EXPECT_EQ(0, disarmCalls);

    // Active HITL armed flight: clean stop signal disables HITL and disarms
    ENABLE_ARMING_FLAG(SIMULATOR_MODE_HITL);
    simulatorData.flags = HITL_ENABLE;
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP_SIMULATOR, stopPayload, sizeof(stopPayload), reply, sizeof(reply), &replyLen, NULL));
    EXPECT_FALSE(ARMING_FLAG(SIMULATOR_MODE_HITL));
    EXPECT_FALSE(ARMING_FLAG(ARMED));
    EXPECT_EQ(1, disarmCalls);
    EXPECT_EQ(HITL_RESET_FLAGS, simulatorData.flags);
}

TEST_F(FcMspArmedGuardTest, PassthroughRejectedForAllModesWhileArmed)
{
    ENABLE_ARMING_FLAG(ARMED);

    uint8_t reply[16];
    size_t replyLen = 0;
    mspPostProcessFnPtr postFn = NULL;

    // MSP_PASSTHROUGH_SERIAL_ID (0xFD)
    const uint8_t serialIdPayload[] = { 0xFD, 0x01 };
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SET_PASSTHROUGH, serialIdPayload, sizeof(serialIdPayload), reply, sizeof(reply), &replyLen, &postFn));
    EXPECT_EQ(nullptr, postFn);
    EXPECT_EQ(0u, replyLen);

    // MSP_PASSTHROUGH_SERIAL_FUNCTION_ID (0xFE)
    const uint8_t serialFnPayload[] = { 0xFE, 0x00 };
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SET_PASSTHROUGH, serialFnPayload, sizeof(serialFnPayload), reply, sizeof(reply), &replyLen, &postFn));
    EXPECT_EQ(nullptr, postFn);
    EXPECT_EQ(0u, replyLen);

    // MSP_PASSTHROUGH_ESC_4WAY (0xFF)
    const uint8_t esc4wayPayload[] = { 0xFF };
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SET_PASSTHROUGH, esc4wayPayload, sizeof(esc4wayPayload), reply, sizeof(reply), &replyLen, &postFn));
    EXPECT_EQ(nullptr, postFn);
    EXPECT_EQ(0, esc4wayInitCalls);

    // Legacy empty payload (defaults to ESC_4WAY)
    EXPECT_EQ(MSP_RESULT_ERROR, sendCommand(MSP_SET_PASSTHROUGH, NULL, 0, reply, sizeof(reply), &replyLen, &postFn));
    EXPECT_EQ(nullptr, postFn);
    EXPECT_EQ(0, esc4wayInitCalls);
}

TEST_F(FcMspArmedGuardTest, PassthroughAcceptedForAllModesWhileDisarmed)
{
    uint8_t reply[16];
    size_t replyLen = 0;
    mspPostProcessFnPtr postFn = NULL;

    // MSP_PASSTHROUGH_SERIAL_ID (0xFD)
    const uint8_t serialIdPayload[] = { 0xFD, 0x01 };
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP_SET_PASSTHROUGH, serialIdPayload, sizeof(serialIdPayload), reply, sizeof(reply), &replyLen, &postFn));
    EXPECT_NE(nullptr, postFn);
    ASSERT_EQ(1u, replyLen);
    EXPECT_EQ(1u, reply[0]);

    // MSP_PASSTHROUGH_SERIAL_FUNCTION_ID (0xFE)
    const uint8_t serialFnPayload[] = { 0xFE, 0x00 };
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP_SET_PASSTHROUGH, serialFnPayload, sizeof(serialFnPayload), reply, sizeof(reply), &replyLen, &postFn));
    EXPECT_NE(nullptr, postFn);
    ASSERT_EQ(1u, replyLen);
    EXPECT_EQ(1u, reply[0]);

    // MSP_PASSTHROUGH_ESC_4WAY (0xFF)
    const uint8_t esc4wayPayload[] = { 0xFF };
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP_SET_PASSTHROUGH, esc4wayPayload, sizeof(esc4wayPayload), reply, sizeof(reply), &replyLen, &postFn));
    EXPECT_NE(nullptr, postFn);
    ASSERT_EQ(1u, replyLen);
    EXPECT_EQ(4u, reply[0]);
    EXPECT_EQ(1, esc4wayInitCalls);

    // Legacy empty payload (defaults to ESC_4WAY)
    EXPECT_EQ(MSP_RESULT_ACK, sendCommand(MSP_SET_PASSTHROUGH, NULL, 0, reply, sizeof(reply), &replyLen, &postFn));
    EXPECT_NE(nullptr, postFn);
    ASSERT_EQ(1u, replyLen);
    EXPECT_EQ(4u, reply[0]);
    EXPECT_EQ(2, esc4wayInitCalls);
}

} // namespace
