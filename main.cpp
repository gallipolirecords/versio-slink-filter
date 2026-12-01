#include "daisy_versio.h"
#include "daisysp.h"
#include <cmath>

using namespace daisy;
using namespace daisysp;

DaisyVersio hw;

constexpr int NUM_BANDS = 16;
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

uint32_t lastTapTime = 0;
float tapFreq = 0.0f;
bool useTapTempo = false;

void UpdateFilterBank(float baseFreq, float spreadOctaves, float q) {
    for (int i = 0; i < NUM_BANDS; i++) {
        float norm = (float)i / (float)(NUM_BANDS - 1);
        float freq = baseFreq * powf(2.0f, norm * spreadOctaves);
        filtersL[i].SetParams(freq, q, sampleRate);
        filtersR[i].SetParams(freq, q, sampleRate);
    }
}

void AudioCallback(AudioHandle::InputBuffer in,
                   AudioHandle::OutputBuffer out,
                   size_t size) {
    hw.ProcessAllControls();
    hw.tap.Debounce();

    bool trig = hw.tap.RisingEdge() || hw.Gate();
    if (trig) {
        uint32_t now = System::GetNow();
        uint32_t diff = now - lastTapTime;
        if (diff > 100 && diff < 4000) {
            tapFreq = 1000.0f / (float)diff;
            useTapTempo = true;
        }
        lastTapTime = now;
    }

    float dryWet     = hw.GetKnobValue(DaisyVersio::KNOB_0);
    float speedKnob  = hw.GetKnobValue(DaisyVersio::KNOB_1);
    float baseKnob   = hw.GetKnobValue(DaisyVersio::KNOB_2);
    float resKnob    = hw.GetKnobValue(DaisyVersio::KNOB_3);
    float rippleKnob = hw.GetKnobValue(DaisyVersio::KNOB_4);
    float stereoKnob = hw.GetKnobValue(DaisyVersio::KNOB_5);
    float depthKnob  = hw.GetKnobValue(DaisyVersio::KNOB_6);

    int swWaveMode = (hw.sw + 0)->Read();
    int swSpread   = (hw.sw + 1)->Read();

    static float lastSpeedKnob = -1.0f;
    if (fabsf(speedKnob - lastSpeedKnob) > 0.03f) {
        useTapTempo = false;
        lastSpeedKnob = speedKnob;
    }

    float waveRate = useTapTempo ? tapFreq : (0.05f + speedKnob * speedKnob * 8.0f);
    float baseFreq = 55.0f * powf(2.0f, baseKnob * 3.0f);
    float q        = 2.0f + resKnob * 22.0f;
    float octaves  = (swSpread == 0) ? 4.0f : ((swSpread == 1) ? 5.5f : 7.0f);

    UpdateFilterBank(baseFreq, octaves, q);

    float dt = (float)size / sampleRate;
    if (swWaveMode != 2) {
        wavePhase += TWO_PI_F * waveRate * dt;
        if (wavePhase >= TWO_PI_F) wavePhase -= TWO_PI_F;
    }

    float rippleDensity = 1.0f + rippleKnob * 6.0f;
    float stereoOffset  = stereoKnob * 3.14159265f;

    for (int i = 0; i < NUM_BANDS; i++) {
        float pos = (float)i / (float)(NUM_BANDS - 1);
        float phaseL, phaseR;

        if (swWaveMode == 2) {
            float scanPos = speedKnob;
            phaseL = (pos - scanPos) * rippleDensity * TWO_PI_F;
            phaseR = phaseL + stereoOffset;
        } else if (swWaveMode == 1) {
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

    for (int led = 0; led < 4; led++) {
        int bandIdx = led * 4;
        float brightness = smoothGainL[bandIdx];
        hw.leds[led].Set(brightness * 0.2f, brightness * 0.8f, brightness);
    }
    hw.UpdateLeds();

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

        wetL *= 1.8f;
        wetR *= 1.8f;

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
