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
#include <math.h>

#include "platform.h"

#if defined(USE_POWER_LIMITS)

#include "flight/power_limits.h"

#include "build/debug.h"

#include "common/filter.h"
#include "common/maths.h"
#include "common/utils.h"

#include "config/parameter_group.h"
#include "config/parameter_group_ids.h"

#include "drivers/time.h"

#include "fc/settings.h"

#include "rx/rx.h"

#include "sensors/battery.h"

#define LIMITING_THR_FILTER_TCONST 50

PG_REGISTER_WITH_RESET_TEMPLATE(powerLimitsConfig_t, powerLimitsConfig, PG_POWER_LIMITS_CONFIG, 1);

PG_RESET_TEMPLATE(powerLimitsConfig_t, powerLimitsConfig,
    .piP = SETTING_LIMIT_PI_P_DEFAULT,
    .piI = SETTING_LIMIT_PI_I_DEFAULT,
    .attnFilterCutoff = SETTING_LIMIT_ATTN_FILTER_CUTOFF_DEFAULT,   // Hz
);

static timeUs_t lastCallTimestamp = 0;

static float burstCurrentReserve;               // cA.µs
static float burstCurrentReserveMax;            // cA.µs
static float burstCurrentReserveFalldown;       // cA.µs
static int32_t activeCurrentLimit;              // cA
static float currentThrAttnIntegrator = 0;
static pt1Filter_t currentThrAttnFilter;
static pt1Filter_t currentThrLimitingBaseFilter;
static bool wasLimitingCurrent = false;

#ifdef USE_ADC
static float burstPowerReserve;                 // cW.µs
static float burstPowerReserveMax;              // cW.µs
static float burstPowerReserveFalldown;         // cW.µs
static int32_t activePowerLimit;                // cW
static float powerThrAttnIntegrator = 0;
static pt1Filter_t powerThrAttnFilter;
static pt1Filter_t powerThrLimitingBaseFilter;
static bool wasLimitingPower = false;
#endif

void powerLimiterInit(void) {
    const float attnFilterCutoff = powerLimitsConfig()->attnFilterCutoff;

    lastCallTimestamp = 0;

    // Only enforce burst >= continuous if burst is enabled (non-zero)
    // A value of 0 means "disabled/unlimited", not "zero amps allowed"
    if (currentBatteryProfile->powerLimits.burstCurrent > 0 &&
        currentBatteryProfile->powerLimits.burstCurrent < currentBatteryProfile->powerLimits.continuousCurrent) {
        currentBatteryProfileMutable->powerLimits.burstCurrent = currentBatteryProfile->powerLimits.continuousCurrent;
    }

    const uint16_t currentBurstOverContinuous =
        (currentBatteryProfile->powerLimits.burstCurrent > currentBatteryProfile->powerLimits.continuousCurrent)
            ? (currentBatteryProfile->powerLimits.burstCurrent - currentBatteryProfile->powerLimits.continuousCurrent)
            : 0;
    burstCurrentReserve = burstCurrentReserveMax = (float)currentBurstOverContinuous * currentBatteryProfile->powerLimits.burstCurrentTime * 1e6f;
    burstCurrentReserveFalldown = (float)currentBurstOverContinuous * currentBatteryProfile->powerLimits.burstCurrentFalldownTime * 1e6f;
    activeCurrentLimit = (burstCurrentReserve > 0.0f
        ? currentBatteryProfile->powerLimits.burstCurrent
        : currentBatteryProfile->powerLimits.continuousCurrent) * 10;

    currentThrAttnIntegrator = 0;
    wasLimitingCurrent = false;
    pt1FilterReset(&currentThrAttnFilter, 0);
    pt1FilterSetCutoff(&currentThrAttnFilter, attnFilterCutoff);
    pt1FilterSetTimeConstant(&currentThrLimitingBaseFilter, LIMITING_THR_FILTER_TCONST);

#ifdef USE_ADC
    // Only enforce burst >= continuous if burst is enabled (non-zero)
    if (currentBatteryProfile->powerLimits.burstPower > 0 &&
        currentBatteryProfile->powerLimits.burstPower < currentBatteryProfile->powerLimits.continuousPower) {
        currentBatteryProfileMutable->powerLimits.burstPower = currentBatteryProfile->powerLimits.continuousPower;
    }

    const uint16_t powerBurstOverContinuous =
        (currentBatteryProfile->powerLimits.burstPower > currentBatteryProfile->powerLimits.continuousPower)
            ? (currentBatteryProfile->powerLimits.burstPower - currentBatteryProfile->powerLimits.continuousPower)
            : 0;
    burstPowerReserve = burstPowerReserveMax = (float)powerBurstOverContinuous * currentBatteryProfile->powerLimits.burstPowerTime * 1e6f;
    burstPowerReserveFalldown = (float)powerBurstOverContinuous * currentBatteryProfile->powerLimits.burstPowerFalldownTime * 1e6f;
    activePowerLimit = (burstPowerReserve > 0.0f
        ? currentBatteryProfile->powerLimits.burstPower
        : currentBatteryProfile->powerLimits.continuousPower) * 10;

    powerThrAttnIntegrator = 0;
    wasLimitingPower = false;
    pt1FilterReset(&powerThrAttnFilter, 0);
    pt1FilterSetCutoff(&powerThrAttnFilter, attnFilterCutoff);
    pt1FilterSetTimeConstant(&powerThrLimitingBaseFilter, LIMITING_THR_FILTER_TCONST);
#endif
}

static uint32_t calculateActiveLimit(int32_t value, uint32_t continuousLimit, uint32_t burstLimit, float *burstReserve, float burstReserveFalldown, float burstReserveMax, timeDelta_t timeDelta) {
    if (burstLimit <= continuousLimit || burstReserveMax <= 0.0f) {
        *burstReserve = 0.0f;
        return continuousLimit * 10;
    }

    int32_t continuousDiff = value - (int32_t)(continuousLimit * 10);
    float spentReserveChunk = (float)continuousDiff * timeDelta;
    *burstReserve = constrainf(*burstReserve - spentReserveChunk, 0.0f, burstReserveMax);

    if (burstReserveFalldown > 0.0f) {
        return scaleRangef(MIN(*burstReserve, burstReserveFalldown), 0.0f, burstReserveFalldown, continuousLimit, burstLimit) * 10;
    }

    return (*burstReserve > 0.0f ? burstLimit : continuousLimit) * 10;
}

void currentLimiterUpdate(timeDelta_t timeDelta) {
    activeCurrentLimit = calculateActiveLimit(getAmperage(),
                            currentBatteryProfile->powerLimits.continuousCurrent, currentBatteryProfile->powerLimits.burstCurrent,
                            &burstCurrentReserve, burstCurrentReserveFalldown, burstCurrentReserveMax,
                            timeDelta);
}

#ifdef USE_ADC
void powerLimiterUpdate(timeDelta_t timeDelta) {
    activePowerLimit = calculateActiveLimit(getPower(),
                            currentBatteryProfile->powerLimits.continuousPower, currentBatteryProfile->powerLimits.burstPower,
                            &burstPowerReserve, burstPowerReserveFalldown, burstPowerReserveMax,
                            timeDelta);
}
#endif

void powerLimiterApply(int16_t *throttleCommand) {

#ifdef USE_ADC
    if (!activeCurrentLimit && !activePowerLimit) {
        return;
    }
#else
    if (!activeCurrentLimit) {
        return;
    }
#endif

    timeUs_t currentTimeUs = micros();
    timeDelta_t callTimeDelta = cmpTimeUs(currentTimeUs, lastCallTimestamp);

    int16_t throttleBase;
    int16_t currentThrottleCommand;
#ifdef USE_ADC
    int16_t powerThrottleCommand;
#endif

    int16_t current = getAmperageSample();
#ifdef USE_ADC
    uint16_t voltage = getBatteryVoltageSample();
    int32_t power = (int32_t)voltage * current / 100;
#endif

    // Current limiting
    if (activeCurrentLimit) {
        int32_t overCurrent = current - activeCurrentLimit;

        if (lastCallTimestamp) {
            currentThrAttnIntegrator = constrainf(currentThrAttnIntegrator + (float)overCurrent * powerLimitsConfig()->piI * callTimeDelta * 2e-7f, 0, PWM_RANGE_MAX - PWM_RANGE_MIN);
        }

        float currentThrAttnProportional = (float)MAX(0, overCurrent) * powerLimitsConfig()->piP * 1e-3f;

        uint16_t currentThrAttn = lrintf(pt1FilterApply3(&currentThrAttnFilter, currentThrAttnProportional + currentThrAttnIntegrator, US2S(callTimeDelta)));
        throttleBase = wasLimitingCurrent ? lrintf(pt1FilterApply3(&currentThrLimitingBaseFilter, *throttleCommand, US2S(callTimeDelta))) : *throttleCommand;
        uint16_t currentThrAttned = MAX(PWM_RANGE_MIN, (int16_t)throttleBase - currentThrAttn);

        if (currentThrAttned < *throttleCommand) {
            if (!wasLimitingCurrent && getAmperage() >= activeCurrentLimit) {
                pt1FilterReset(&currentThrLimitingBaseFilter, *throttleCommand);
                wasLimitingCurrent = true;
            }

            currentThrottleCommand = currentThrAttned;
        } else {
            wasLimitingCurrent = false;
            pt1FilterReset(&currentThrAttnFilter, 0);

            currentThrottleCommand = *throttleCommand;
        }
    } else {
        wasLimitingCurrent = false;
        pt1FilterReset(&currentThrAttnFilter, 0);

        currentThrottleCommand = *throttleCommand;
    }

#ifdef USE_ADC
    // Power limiting
    if (activePowerLimit && voltage > 0) {
        int32_t overPower = power - activePowerLimit;

        if (lastCallTimestamp) {
            powerThrAttnIntegrator = constrainf(powerThrAttnIntegrator + (float)overPower * powerLimitsConfig()->piI * callTimeDelta / voltage * 2e-5f, 0, PWM_RANGE_MAX - PWM_RANGE_MIN);
        }

        float powerThrAttnProportional = (float)MAX(0, overPower) * powerLimitsConfig()->piP / voltage * 1e-1f;

        uint16_t powerThrAttn = lrintf(pt1FilterApply3(&powerThrAttnFilter, powerThrAttnProportional + powerThrAttnIntegrator, US2S(callTimeDelta)));
        throttleBase = wasLimitingPower ? lrintf(pt1FilterApply3(&powerThrLimitingBaseFilter, *throttleCommand, US2S(callTimeDelta))) : *throttleCommand;
        uint16_t powerThrAttned = MAX(PWM_RANGE_MIN, (int16_t)throttleBase - powerThrAttn);

        if (powerThrAttned < *throttleCommand) {
            if (!wasLimitingPower && getPower() >= activePowerLimit) {
                pt1FilterReset(&powerThrLimitingBaseFilter, *throttleCommand);
                wasLimitingPower = true;
            }

            powerThrottleCommand = powerThrAttned;
        } else {
            wasLimitingPower = false;
            pt1FilterReset(&powerThrAttnFilter, 0);

            powerThrottleCommand = *throttleCommand;
        }
    } else {
        wasLimitingPower = false;
        pt1FilterReset(&powerThrAttnFilter, 0);

        powerThrottleCommand = *throttleCommand;
    }

    *throttleCommand = MIN(currentThrottleCommand, powerThrottleCommand);
#else
    *throttleCommand = currentThrottleCommand;
#endif

    lastCallTimestamp = currentTimeUs;
}

bool powerLimiterIsLimiting(void) {
#ifdef USE_ADC
    return wasLimitingPower || wasLimitingCurrent;
#else
    return wasLimitingCurrent;
#endif
}

bool powerLimiterIsLimitingCurrent(void) {
    return wasLimitingCurrent;
}

#ifdef USE_ADC
bool powerLimiterIsLimitingPower(void) {
    return wasLimitingPower;
}
#endif

static float calculateRemainingBurstTime(uint16_t continuousLimit, uint16_t burstLimit, float burstReserve) {
    if (burstLimit <= continuousLimit) {
        return 0.0f;
    }

    const uint16_t burstOverContinuous = burstLimit - continuousLimit;
    return burstReserve / burstOverContinuous / 1e7f;
}

// returns seconds
float powerLimiterGetRemainingBurstTime(void) {
    float remainingCurrentBurstTime = calculateRemainingBurstTime(
        currentBatteryProfile->powerLimits.continuousCurrent,
        currentBatteryProfile->powerLimits.burstCurrent,
        burstCurrentReserve
    );

#ifdef USE_ADC
    float remainingPowerBurstTime = calculateRemainingBurstTime(
        currentBatteryProfile->powerLimits.continuousPower,
        currentBatteryProfile->powerLimits.burstPower,
        burstPowerReserve
    );

    if (!currentBatteryProfile->powerLimits.continuousCurrent) {
        return remainingPowerBurstTime;
    }

    if (!currentBatteryProfile->powerLimits.continuousPower) {
        return remainingCurrentBurstTime;
    }

    return MIN(remainingCurrentBurstTime, remainingPowerBurstTime);
#else
    return remainingCurrentBurstTime;
#endif
}

// returns cA
uint16_t powerLimiterGetActiveCurrentLimit(void) {
    return activeCurrentLimit;
}

#ifdef USE_ADC
// returns cW
uint16_t powerLimiterGetActivePowerLimit(void) {
    return activePowerLimit;
}
#endif

#endif
