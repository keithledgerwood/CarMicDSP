// Mod_MicEQ.h — Module 5: FET Microphone Frequency Response Correction
//
// Corrects the FET mic's native response to match a broadcast voice target.
// 10-band parametric EQ with ±15dB range, calibrated via 'train eq'.
// 'train eq' runs mic correction then voice EQ calibration sequentially.
// Training uses FFT-based LTAS compared against an EBU R128-derived target.

#ifndef MOD_MICEQ_H
#define MOD_MICEQ_H

#include <AudioStream_F32.h>
#include <arm_math.h>
#include "Framework.h"

#define MICEQ_NUM_BANDS 10
#define MICEQ_FFT_SIZE  4096
#define MICEQ_FFT_BINS  (MICEQ_FFT_SIZE / 2 + 1)

class RecordTap_F32;
class Mod_VoiceEQ;

class Mod_MicEQ : public AudioStream_F32 {
public:
    Mod_MicEQ() : AudioStream_F32(1, inputQueueArray) {}

    void update(void) override;
    const ModuleInfo& getModuleInfo();

    bool  enabled = true;
    bool  calibrated = false;
    float corrections[MICEQ_NUM_BANDS];  // dB correction per band

    // Recording tap
    RecordTap_F32* recordTap = nullptr;
    RecordTap_F32** tapPtr() { return &recordTap; }

    // Cross-module: VoiceEQ for combined train eq
    Mod_VoiceEQ* voiceEQ = nullptr;
    void setVoiceEQ(Mod_VoiceEQ* veq) { voiceEQ = veq; }

    void startTraining();
    bool isTraining() const { return training; }
    void finishTraining();

    // Band definition (public for status display)
    struct BandDef {
        float freq;
        float Q;
        int   type;   // 0=lowShelf, 1=peaking, 2=highShelf
    };
    static const BandDef bandDefs[MICEQ_NUM_BANDS];

    // Biquad (public for static design functions)
    struct Biquad {
        float b0, b1, b2, a1, a2;
        float x1, x2, y1, y2;
    };

private:
    audio_block_f32_t* inputQueueArray[1];

    // EQ processing biquads
    Biquad eqBands[MICEQ_NUM_BANDS];
    bool biquadInit = false;

    // Training state — large buffers are in DMAMEM (see .cpp)
    bool     training = false;
    arm_rfft_fast_instance_f32 fftInst;
    bool     fftInitDone = false;
    int      fftInputPos = 0;
    uint32_t trainFrames = 0;

    // Broadcast voice target curve (normalized at 500Hz = 0dB)
    static const float targetCurve[];
    static const float targetFreqs[];
    static const int   targetPoints;

    static constexpr float MAX_CORRECTION_DB = 15.0f;
    static constexpr float TRAIN_ENERGY_THRESH = 0.003f;  // ~-50dBFS

    void computeEQCoeffs();
    void analyzeAndCalibrate();
    float processBiquad(Biquad& bq, float x);
};

#endif
