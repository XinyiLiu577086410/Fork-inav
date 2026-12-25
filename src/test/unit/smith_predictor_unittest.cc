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
#include <limits>

#include "gtest/gtest.h"
#include "unittest_macros.h"

extern "C" {
#include "platform.h"
#include "flight/smith_predictor.h"
}

namespace {

constexpr uint32_t CANARY_WORD = 0xDEADBEEFU;
constexpr size_t CANARY_WORDS = 8;

struct GuardedSmithPredictor {
    uint32_t preCanary[CANARY_WORDS];
    smithPredictor_t predictor;
    uint32_t postCanary[CANARY_WORDS];
};

void initGuarded(GuardedSmithPredictor &guarded)
{
    memset(&guarded, 0xA5, sizeof(guarded));
    for (size_t i = 0; i < CANARY_WORDS; i++) {
        guarded.preCanary[i] = CANARY_WORD;
        guarded.postCanary[i] = CANARY_WORD;
    }
}

void expectCanariesIntact(const GuardedSmithPredictor &guarded)
{
    for (size_t i = 0; i < CANARY_WORDS; i++) {
        EXPECT_EQ(CANARY_WORD, guarded.preCanary[i]) << "preCanary corrupted at index " << i;
        EXPECT_EQ(CANARY_WORD, guarded.postCanary[i]) << "postCanary corrupted at index " << i;
    }
}

} // namespace

TEST(SmithPredictorTest, ClampsSamplesAndPreservesCanariesWhenDelayExceedsBuffer)
{
    GuardedSmithPredictor guarded;
    initGuarded(guarded);

    // delay = 8.0 ms, looptime = 100 us -> raw samples = 80 > MAX_SMITH_SAMPLES (64)
    smithPredictorInit(&guarded.predictor, 8.0f, 0.5f, 50, 100);

    EXPECT_TRUE(guarded.predictor.enabled);
    EXPECT_EQ(MAX_SMITH_SAMPLES, guarded.predictor.samples);
    EXPECT_EQ(0, guarded.predictor.idx);
    EXPECT_FLOAT_EQ(0.5f, guarded.predictor.smithPredictorStrength);

    const float initialAlpha = guarded.predictor.smithPredictorFilter.alpha;
    const float initialRc = guarded.predictor.smithPredictorFilter.RC;
    const float initialDt = guarded.predictor.smithPredictorFilter.dT;

    for (int i = 0; i < 300; i++) {
        const float out = applySmithPredictor(0, &guarded.predictor, static_cast<float>(i + 1));
        EXPECT_TRUE(std::isfinite(out));
        EXPECT_LE(guarded.predictor.idx, MAX_SMITH_SAMPLES);
    }

    EXPECT_FLOAT_EQ(0.5f, guarded.predictor.smithPredictorStrength);
    EXPECT_FLOAT_EQ(initialAlpha, guarded.predictor.smithPredictorFilter.alpha);
    EXPECT_FLOAT_EQ(initialRc, guarded.predictor.smithPredictorFilter.RC);
    EXPECT_FLOAT_EQ(initialDt, guarded.predictor.smithPredictorFilter.dT);
    expectCanariesIntact(guarded);
}

TEST(SmithPredictorTest, ExtremeSmallLooptimeClampsWithoutUint8Overflow)
{
    GuardedSmithPredictor guarded;
    initGuarded(guarded);

    // delay = 8.0 ms, looptime = 1 us -> raw samples = 8000 (> UINT8_MAX)
    smithPredictorInit(&guarded.predictor, 8.0f, 0.5f, 50, 1);

    EXPECT_TRUE(guarded.predictor.enabled);
    EXPECT_EQ(MAX_SMITH_SAMPLES, guarded.predictor.samples);
    EXPECT_EQ(0, guarded.predictor.idx);

    for (int i = 0; i < 200; i++) {
        const float out = applySmithPredictor(0, &guarded.predictor, 10.0f);
        EXPECT_TRUE(std::isfinite(out));
        EXPECT_LE(guarded.predictor.idx, MAX_SMITH_SAMPLES);
    }

    EXPECT_FLOAT_EQ(0.5f, guarded.predictor.smithPredictorStrength);
    expectCanariesIntact(guarded);
}

TEST(SmithPredictorTest, ZeroLooptimeDisablesPredictorSafely)
{
    GuardedSmithPredictor guarded;
    initGuarded(guarded);

    // looptime = 0 ("unlimited" in settings.yaml) must not divide by zero or corrupt memory
    smithPredictorInit(&guarded.predictor, 5.0f, 0.5f, 50, 0);

    EXPECT_FALSE(guarded.predictor.enabled);
    EXPECT_EQ(0, guarded.predictor.samples);
    EXPECT_EQ(0, guarded.predictor.idx);

    for (int i = 0; i < 100; i++) {
        const float input = 123.5f + static_cast<float>(i);
        EXPECT_FLOAT_EQ(input, applySmithPredictor(0, &guarded.predictor, input));
    }

    expectCanariesIntact(guarded);
}

TEST(SmithPredictorTest, InvalidOrSubSampleDelayDisablesPredictor)
{
    GuardedSmithPredictor guarded;
    const float invalidDelays[] = {
        0.0f,
        0.1f,
        -2.0f,
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(),
    };

    for (float delay : invalidDelays) {
        initGuarded(guarded);
        smithPredictorInit(&guarded.predictor, delay, 0.5f, 50, 500);
        EXPECT_FALSE(guarded.predictor.enabled);
        EXPECT_EQ(0, guarded.predictor.samples);
        EXPECT_FLOAT_EQ(42.0f, applySmithPredictor(0, &guarded.predictor, 42.0f));
        expectCanariesIntact(guarded);
    }

    // Sub-sample delay: 0.5 ms at 9000 us looptime -> < 1 sample
    initGuarded(guarded);
    smithPredictorInit(&guarded.predictor, 0.5f, 0.5f, 50, 9000);
    EXPECT_FALSE(guarded.predictor.enabled);
    EXPECT_EQ(0, guarded.predictor.samples);
    EXPECT_FLOAT_EQ(42.0f, applySmithPredictor(0, &guarded.predictor, 42.0f));
    expectCanariesIntact(guarded);
}

TEST(SmithPredictorTest, ExactMaxSamplesBoundaryWorksWithoutOob)
{
    GuardedSmithPredictor guarded;
    initGuarded(guarded);

    // delay = 8.0 ms, looptime = 125 us -> exact boundary samples = 64 (MAX_SMITH_SAMPLES)
    smithPredictorInit(&guarded.predictor, 8.0f, 0.5f, 50, 125);

    EXPECT_TRUE(guarded.predictor.enabled);
    EXPECT_EQ(MAX_SMITH_SAMPLES, guarded.predictor.samples);
    EXPECT_EQ(0, guarded.predictor.idx);

    // Impulse at tick 0; must emerge from ring buffer exactly 64 ticks later
    const float firstOut = applySmithPredictor(0, &guarded.predictor, 100.0f);
    EXPECT_FLOAT_EQ(150.0f, firstOut);

    for (int i = 1; i < MAX_SMITH_SAMPLES; i++) {
        EXPECT_FLOAT_EQ(0.0f, applySmithPredictor(0, &guarded.predictor, 0.0f));
        EXPECT_LE(guarded.predictor.idx, MAX_SMITH_SAMPLES);
    }

    // Tick 64 reads back data[0] == 100.0f through the PT1 filter -> negative prediction term
    const float delayedOut = applySmithPredictor(0, &guarded.predictor, 0.0f);
    EXPECT_LT(delayedOut, 0.0f);

    for (int i = MAX_SMITH_SAMPLES + 1; i < 200; i++) {
        EXPECT_TRUE(std::isfinite(applySmithPredictor(0, &guarded.predictor, 0.0f)));
        EXPECT_LE(guarded.predictor.idx, MAX_SMITH_SAMPLES);
    }

    EXPECT_FLOAT_EQ(0.5f, guarded.predictor.smithPredictorStrength);
    expectCanariesIntact(guarded);
}

TEST(SmithPredictorTest, NormalOperatingPointMatchesExpectedDelay)
{
    GuardedSmithPredictor guarded;
    initGuarded(guarded);

    // delay = 2.0 ms, looptime = 500 us -> samples = 4
    smithPredictorInit(&guarded.predictor, 2.0f, 0.5f, 50, 500);

    EXPECT_TRUE(guarded.predictor.enabled);
    EXPECT_EQ(4, guarded.predictor.samples);
    EXPECT_EQ(0, guarded.predictor.idx);

    EXPECT_FLOAT_EQ(150.0f, applySmithPredictor(0, &guarded.predictor, 100.0f));
    EXPECT_FLOAT_EQ(0.0f, applySmithPredictor(0, &guarded.predictor, 0.0f));
    EXPECT_FLOAT_EQ(0.0f, applySmithPredictor(0, &guarded.predictor, 0.0f));
    EXPECT_FLOAT_EQ(0.0f, applySmithPredictor(0, &guarded.predictor, 0.0f));

    // Tick 4 reads back the impulse from 4 samples ago
    const float tick4 = applySmithPredictor(0, &guarded.predictor, 0.0f);
    EXPECT_LT(tick4, 0.0f);

    expectCanariesIntact(guarded);
}

TEST(SmithPredictorTest, ApplyDefensivelyClampsCorruptedSamplesAndIdx)
{
    GuardedSmithPredictor guarded;
    initGuarded(guarded);

    smithPredictorInit(&guarded.predictor, 2.0f, 0.5f, 50, 500);

    // Simulate corrupted state exceeding buffer bounds
    guarded.predictor.samples = 250;
    guarded.predictor.idx = 200;

    for (int i = 0; i < 200; i++) {
        const float out = applySmithPredictor(0, &guarded.predictor, 1.0f);
        EXPECT_TRUE(std::isfinite(out));
        EXPECT_LE(guarded.predictor.idx, MAX_SMITH_SAMPLES);
    }

    EXPECT_FLOAT_EQ(0.5f, guarded.predictor.smithPredictorStrength);
    expectCanariesIntact(guarded);
}
