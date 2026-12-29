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
    #include <stdbool.h>
    #include <stdint.h>
    #include <string.h>

    #include "common/maths.h"
    #include "common/time.h"
    #include "programming/logic_condition.h"
    #include "programming/pid.h"

    extern programmingPidState_t programmingPidState[MAX_PROGRAMMING_PID_COUNT];
    void pgResetFn_programmingPids(programmingPid_t *instance);
}

extern "C" {
    int logicConditionGetOperandValue(logicOperandType_e type, int operand)
    {
        (void)type;
        return operand;
    }

    void navPidInit(pidController_t *pid, float _kP, float _kI, float _kD, float _kFF, float _dCutHz, float _dT)
    {
        memset(pid, 0, sizeof(*pid));
        pid->param.kP = _kP;
        pid->param.kI = _kI;
        pid->param.kD = _kD;
        pid->param.kFF = _kFF;
        (void)_dCutHz;
        (void)_dT;
    }

    float navPidApply2(pidController_t *pid, const float setpoint, const float measurement, const float dt, const float outMin, const float outMax, const pidControllerFlags_e pidFlags)
    {
        (void)pid;
        (void)dt;
        (void)pidFlags;
        return constrainf(setpoint - measurement, outMin, outMax);
    }

    void navPidReset(pidController_t *pid)
    {
        pid->integrator = 0.0f;
    }
}

class ProgrammingPidBoundsTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        memset(programmingPidState, 0, sizeof(programmingPidState));
        pgResetFn_programmingPids(*programmingPids_array());
    }
};

TEST_F(ProgrammingPidBoundsTest, ReturnsExactOutputForAllValidIndices)
{
    for (uint8_t i = 0; i < MAX_PROGRAMMING_PID_COUNT; i++) {
        programmingPidState[i].output = (float)((i + 1) * 111);
    }

    for (uint8_t i = 0; i < MAX_PROGRAMMING_PID_COUNT; i++) {
        EXPECT_EQ((i + 1) * 111, programmingPidGetOutput(i));
    }
}

TEST_F(ProgrammingPidBoundsTest, ClampsOutOfBoundsIndexToLastValidSlotWithoutOobRead)
{
    for (uint8_t i = 0; i < MAX_PROGRAMMING_PID_COUNT; i++) {
        programmingPidState[i].output = (float)((i + 1) * 100);
    }

    const int32_t lastSlotOutput = MAX_PROGRAMMING_PID_COUNT * 100;

    EXPECT_EQ(lastSlotOutput, programmingPidGetOutput(MAX_PROGRAMMING_PID_COUNT));
    EXPECT_EQ(lastSlotOutput, programmingPidGetOutput(MAX_PROGRAMMING_PID_COUNT + 1));
    EXPECT_EQ(lastSlotOutput, programmingPidGetOutput(UINT8_MAX));
}

TEST_F(ProgrammingPidBoundsTest, UpdateTaskPopulatesOutputsAndBoundsClampWorks)
{
    for (uint8_t i = 0; i < MAX_PROGRAMMING_PID_COUNT; i++) {
        programmingPidsMutable(i)->enabled = 1;
        programmingPidsMutable(i)->setpoint.type = LOGIC_CONDITION_OPERAND_TYPE_VALUE;
        programmingPidsMutable(i)->setpoint.value = (i + 1) * 50;
        programmingPidsMutable(i)->measurement.type = LOGIC_CONDITION_OPERAND_TYPE_VALUE;
        programmingPidsMutable(i)->measurement.value = 10;
    }

    programmingPidUpdateTask(10000);

    for (uint8_t i = 0; i < MAX_PROGRAMMING_PID_COUNT; i++) {
        EXPECT_EQ((i + 1) * 50 - 10, programmingPidGetOutput(i));
    }
    EXPECT_EQ(MAX_PROGRAMMING_PID_COUNT * 50 - 10, programmingPidGetOutput(MAX_PROGRAMMING_PID_COUNT));
}
