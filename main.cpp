#include "daisy_versio.h"
#include "daisysp.h"
#include <cmath>

using namespace daisy;
using namespace daisysp;

DaisyVersio hw;

constexpr int NUM_BANDS = 20;
constexpr float TWO_PI_F = 6.28318530718f;

struct BiquadBPF {
    float b0 = 0.f, b1 = 0.f, b2 = 0.f, a1 = 0.f, a2 = 0.f;
    float z1 = 0.f, z2 = 0.f;

    void SetParams(float freq, float q, float sr) {
        freq = fclamp(freq, 30.f, sr * 0.45f);
        q = fmaxf(q, 0.5f);
        float w0 = TWO_PI_F * freq / sr;
        float cosw0 = cosf(w0);
        float sinw0 = sinf(w0);
        float alpha = sinw0 / (2.0f * q);

        float a0 = 1.0f + alpha;
        b0 =  alpha / a0;
        b1 =  0.0f;
        b2 = -alpha / a0;
        a1 = (-2.0f * cosw0) / a0;
        a2 = (1.0f - alpha) / a0;
    }

    inline float Process(float x) {
        float out = b0 * x + z1;
        z1 = b1 * x - a1 * out + z2;
        z2 = b2 * x - a2 * out;
        return out;
    }
};

BiquadBPF filtersL[NUM_BANDS];
BiquadBPF filtersR[NUM_BANDS];
float smoothGainL[NUM_BANDS];
float smoothGainR[NUM_BANDS];

float wavePhase = 0.0f;
float sampleRate = 48000.0f;

// Tap Tempo & Clock Divider/Multiplier State
uint32_t lastTapTime = 0;
float tapFreq = 0.0f;
bool useTapTempo = false;
bool prevGate = false;
int lastDivStep = -1;
uint32_t stepFlashTimer = 0;

// 10 Division steps (CCW) + 1x Unison at 3 o'clock (index 10) + 4 Multiplication steps (CW)
constexpr int NUM_DIV_STEPS = 15;
const float clockRatios[NUM_DIV_STEPS] = {
    1.0f / 16.0f, // 0: Full CCW (4 bars)
    1.0f / 12.0f, // 1: /12
    1.0f / 8.0f,  // 2: /8 (2 bars)
    1.0f / 6.0f,  // 3: /6
    1.0f / 5.0f,  // 4: /5
    1.0f / 4.0f,  // 5: /4 (1 bar)
    1.0f / 3.0f,  // 6: /3
    1.0f / 2.0f,  // 7: /2 (half speed)
    1.0f / 1.5f,  // 8: /1.5
    1.0f / 1.25f, // 9: /1.25
    1.0f,         // 10: 1x Unison (~3 o'clock)
    1.25f,        // 11: x1.25
    1.5f,         // 12: x1.5
    1.75f,        // 13: x1.75
    2.0f          // 14: Full CW (2x speed)
};

int GetClockStepIndex(float knobVal) {
    if (knobVal <= 0.75f) {
        float norm = knobVal / 0.75f;
        int idx = (int)(norm * 10.49f);
        if (idx < 0) idx = 0;
        if (idx > 10) idx = 10;
        return idx;
    } else {
        float norm = (knobVal - 0.75f) / 0.25f;
        int idx = 10 + (int)(norm * 4.49f);
        if (idx < 10) idx = 10;
        if (idx > 14) idx = 14;
        return idx;
    }
}

void UpdateFilterBank(float baseFreq, float spreadOctaves, float q, float stereoSpread) {
    // Subtle opposite frequency detuning between L and R for huge stereo depth
    float detuneL = 1.0f + (stereoSpread * 0.12f);
    float detuneR = 1.0f / (1.0f + (stereoSpread * 0.12f));

    for (int i = 0; i < NUM_BANDS; i++) {
        float norm = (float)i / (float)(NUM_BANDS - 1);
        float freq = baseFreq * powf(2.0f, norm * spreadOctaves);
        filtersL[i].SetParams(freq * detuneL, q, sampleRate);
        filtersR[i].SetParams(freq * detuneR, q, sampleRate);
    }
}

void AudioCallback(AudioHandle::InputBuffer in,
                   AudioHandle::OutputBuffer out,
                   size_t size) {
    hw.ProcessAllControls();
    hw.tap.Debounce();

    uint32_t now = System::GetNow();

    // Detect clean rising edge on SMOOSH button or FLOW trigger jack
    bool currentGate = hw.Gate();
    bool trig = hw.tap.RisingEdge() || (currentGate && !prevGate);
    prevGate = currentGate;

    if (trig) {
        uint32_t diff = now - lastTapTime;
        if (diff > 100 && diff < 4000) {
            tapFreq = 1000.0f / (float)diff;
            useTapTempo = true;
        }
        lastTapTime = now;
    }

    // Knob Mappings
    float dryWet     = hw.GetKnobValue(DaisyVersio::KNOB_0); // BLEND: Dry/Wet
    float speedKnob  = hw.GetKnobValue(DaisyVersio::KNOB_1); // DOOM: Wave Speed / Clock Div-Mult
    float baseKnob   = hw.GetKnobValue(DaisyVersio::KNOB_2); // CENTER: Tone/Base Freq
    float resKnob    = hw.GetKnobValue(DaisyVersio::KNOB_3); // DRIVE: Resonance
    float rippleKnob = hw.GetKnobValue(DaisyVersio::KNOB_4); // MULT: Ripple Density
    float stereoKnob = hw.GetKnobValue(DaisyVersio::KNOB_5); // PHASE: Stereo Width & Detune
    float depthKnob  = hw.GetKnobValue(DaisyVersio::KNOB_6); // FOLD: Mod Depth

    int swWaveMode = (hw.sw + 0)->Read();
    int swSpread   = (hw.sw + 1)->Read();

    float waveRate = 0.0f;
    if (useTapTempo) {
        int stepIdx = GetClockStepIndex(speedKnob);
        if (stepIdx != lastDivStep) {
            lastDivStep = stepIdx;
            stepFlashTimer = now + 120;
        }
        waveRate = tapFreq * clockRatios[stepIdx];
    } else {
        waveRate = 0.05f + speedKnob * speedKnob * 8.0f;
    }

    float baseFreq = 55.0f * powf(2.0f, baseKnob * 3.0f);
    // Stronger Resonance range (Q = 1.5 to 40) without squashing dynamics
    float q        = 1.5f * powf(26.0f, resKnob);

    float octaves = 5.5f;
    if (swSpread == Switch3::POS_UP) octaves = 4.0f;
    else if (swSpread == Switch3::POS_DOWN) octaves = 7.0f;

    UpdateFilterBank(baseFreq, octaves, q, stereoKnob);

    float dt = (float)size / sampleRate;
    if (swWaveMode != Switch3::POS_DOWN) {
        wavePhase += TWO_PI_F * waveRate * dt;
        if (wavePhase >= TWO_PI_F) wavePhase -= TWO_PI_F;
    }

    float rippleDensity = 1.0f + rippleKnob * 6.0f;
    // Full 360-degree phase offset between L and R waves
    float stereoOffset  = stereoKnob * TWO_PI_F;

    for (int i = 0; i < NUM_BANDS; i++) {
        float pos = (float)i / (float)(NUM_BANDS - 1);
        float phaseL, phaseR;

        if (swWaveMode == Switch3::POS_DOWN) {
            float scanPos = speedKnob;
            phaseL = (pos - scanPos) * rippleDensity * TWO_PI_F;
            phaseR = phaseL + stereoOffset;
        } else if (swWaveMode == Switch3::POS_CENTER) {
            phaseL = pos * rippleDensity * TWO_PI_F - wavePhase;
            phaseR = pos * rippleDensity * TWO_PI_F + wavePhase + stereoOffset;
        } else {
            phaseL = pos * rippleDensity * TWO_PI_F - wavePhase;
            phaseR = phaseL + stereoOffset;
        }

        float waveL = 0.5f * (1.0f + sinf(phaseL));
        float waveR = 0.5f * (1.0f + sinf(phaseR));
        waveL = powf(waveL, 2.5f);
        waveR = powf(waveR, 2.5f);

        float targetL = (1.0f - depthKnob) + depthKnob * waveL;
        float targetR = (1.0f - depthKnob) + depthKnob * waveR;

        smoothGainL[i] += 0.15f * (targetL - smoothGainL[i]);
        smoothGainR[i] += 0.15f * (targetR - smoothGainR[i]);
    }

    // Update 4 RGB LEDs (even spacing across 20 bands: 0, 5, 10, 15)
    bool flashingStep = (now < stepFlashTimer);
    for (int led = 0; led < 4; led++) {
        if (flashingStep) {
            hw.leds[led].Set(0.9f, 0.5f, 0.0f);
        } else {
            int bandIdx = led * 5;
            float brightness = smoothGainL[bandIdx];
            hw.leds[led].Set(brightness * 0.2f, brightness * 0.8f, brightness);
        }
    }
    hw.UpdateLeds();

    // Adjusted makeup gain for 20 summed bands
    float makeupGain = 1.0f + resKnob * 1.9f;
    // Mid/Side width multiplier (1.0 = normal, up to 1.4 = extra wide)
    float sideBoost  = 1.0f + stereoKnob * 0.4f;

    const float* inBufL = *(in + 0);
    const float* inBufR = *(in + 1);
    float* outBufL = *(out + 0);
    float* outBufR = *(out + 1);

    for (size_t i = 0; i < size; i++) {
        float inL = inBufL[i];
        float inR = inBufR[i];
        float wetL = 0.0f;
        float wetR = 0.0f;

        for (int b = 0; b < NUM_BANDS; b++) {
            wetL += filtersL[b].Process(inL) * smoothGainL[b];
            wetR += filtersR[b].Process(inR) * smoothGainR[b];
        }

        wetL *= makeupGain;
        wetR *= makeupGain;

        // Mid/Side stereo widening
        float mid  = 0.5f * (wetL + wetR);
        float side = 0.5f * (wetL - wetR) * sideBoost;
        wetL = fclamp(mid + side, -1.0f, 1.0f);
        wetR = fclamp(mid - side, -1.0f, 1.0f);

        outBufL[i] = inL * (1.0f - dryWet) + wetL * dryWet;
        outBufR[i] = inR * (1.0f - dryWet) + wetR * dryWet;
    }
}

int main(void) {
    hw.Init();
    sampleRate = hw.AudioSampleRate();

    for (int i = 0; i < NUM_BANDS; i++) {
        smoothGainL[i] = 0.5f;
        smoothGainR[i] = 0.5f;
    }

    hw.StartAdc();
    hw.StartAudio(AudioCallback);

    while (1) {}
}
