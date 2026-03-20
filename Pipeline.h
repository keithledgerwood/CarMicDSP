// Pipeline.h — Audio objects, connections, module registration
// THIS IS THE ONLY FILE YOU EDIT WHEN ADDING A MODULE
#ifndef PIPELINE_H
#define PIPELINE_H

#include <Audio.h>
#include <SD.h>
#include <OpenAudio_ArduinoLibrary.h>
#include "Console.h"
#include "ConfigStore.h"
#include "Mod_InputCond.h"
#include "Mod_AEC.h"
#include "Mod_BaselineNR.h"
#include "Mod_AdaptiveNR.h"
#include "Mod_MicEQ.h"
#include "Mod_RNNoise.h"
#include "Mod_VoiceGate.h"
#include "Mod_VoiceEQ.h"
#include "Mod_Dynamics.h"
#include "Mod_OutputStage.h"
#include "Mod_TestHarness.h"

// ============================================================================
// AUDIO OBJECTS
// ============================================================================
AudioInputI2S            i2sIn;
AudioPlaySdRaw           sdPlayer;
AudioMixer4              inputMixer;
AudioConvert_I16toF32    toFloat;
AudioConvert_I16toF32    toFloat_R;     // Right channel (CarPlay reference for AEC)
AudioConvert_F32toI16    toInt;

Mod_InputCond            inputCond;
Mod_AEC                  aec;
Mod_BaselineNR           baselineNR;
Mod_AdaptiveNR           adaptiveNR;
Mod_MicEQ                micEQ;
Mod_RNNoise              rnnoise;
Mod_VoiceGate            voiceGate;
Mod_VoiceEQ              voiceEQ;
Mod_Dynamics             dynamics;
Mod_OutputStage          outputStage;

AudioOutputI2S           i2sOut;
AudioControlSGTL5000     sgtl5000;
Mod_TestHarness          testHarness;

// ============================================================================
// AUDIO CONNECTIONS
// ============================================================================
// Mic path: left channel
AudioConnection          cx0(i2sIn,    0, inputMixer, 0);
AudioConnection          cx1(sdPlayer, 0, inputMixer, 1);
AudioConnection          cx3(inputMixer, 0, toFloat, 0);

// Reference path: right channel (CarPlay audio for AEC)
AudioConnection          cx_ref(i2sIn, 1, toFloat_R, 0);

// Pipeline: InputCond → AEC → BaselineNR → AdaptiveNR → MicEQ → RNNoise → VoiceGate → VoiceEQ → Dynamics → OutputStage
AudioConnection_F32      c1(toFloat,     0, inputCond,   0);
AudioConnection_F32      c2(inputCond,   0, aec,         0);  // AEC mic input
AudioConnection_F32      c2r(toFloat_R,  0, aec,         1);  // AEC reference input
AudioConnection_F32      c3(aec,         0, baselineNR,  0);
AudioConnection_F32      c4(baselineNR,  0, adaptiveNR,  0);
AudioConnection_F32      c5(adaptiveNR,  0, micEQ,       0);
AudioConnection_F32      c6(micEQ,       0, rnnoise,     0);
AudioConnection_F32      c7(rnnoise,     0, voiceGate,   0);
AudioConnection_F32      c8(voiceGate,   0, voiceEQ,     0);
AudioConnection_F32      c9(voiceEQ,     0, dynamics,    0);
AudioConnection_F32      c10(dynamics,   0, outputStage, 0);

AudioConnection_F32      c11(outputStage, 0, toInt, 0);
AudioConnection          c12(toInt,  0, i2sOut, 0);
AudioConnection          c12b(toInt, 0, i2sOut, 1);

// ============================================================================
// SD CARD
// ============================================================================
#define SDCARD_CS_PIN    10
#define SDCARD_MOSI_PIN  7
#define SDCARD_SCK_PIN   14

// ============================================================================
// PIPELINE SETUP
// ============================================================================
inline void pipelineSetup() {
    SPI.setMOSI(SDCARD_MOSI_PIN);
    SPI.setSCK(SDCARD_SCK_PIN);
    if (!SD.begin(SDCARD_CS_PIN)) {
        Serial.println(F("WARNING: SD card not found. Recording/playback disabled."));
    } else {
        Serial.println(F("SD card initialized."));
    }
    Serial.flush();

    inputMixer.gain(0, 1.0f);
    inputMixer.gain(1, 0.0f);
    inputMixer.gain(2, 0.0f);
    inputMixer.gain(3, 0.0f);

    inputCond.setSGTL5000(&sgtl5000);
    outputStage.setSGTL5000(&sgtl5000);

    testHarness.setMixer(&inputMixer);
    testHarness.setPlayer(&sdPlayer);
    testHarness.init();

    // Register recording tap slots — tag matches pipeline order
    testHarness.registerTapSlot("raw",      inputCond.rawTapPtr());
    testHarness.registerTapSlot("in",       inputCond.tapPtr());
    testHarness.registerTapSlot("aec",      aec.tapPtr());
    testHarness.registerTapSlot("ref",      aec.refTapPtr());
    testHarness.registerTapSlot("baseline", baselineNR.tapPtr());
    testHarness.registerTapSlot("adaptive", adaptiveNR.tapPtr());
    testHarness.registerTapSlot("mic",      micEQ.tapPtr());
    testHarness.registerTapSlot("rnnoise",  rnnoise.tapPtr());
    testHarness.registerTapSlot("gate",     voiceGate.tapPtr());
    testHarness.registerTapSlot("eq",       voiceEQ.tapPtr());
    testHarness.registerTapSlot("comp",     dynamics.tapPtr());
    testHarness.registerTapSlot("out",      outputStage.tapPtr());

    // Cross-wire RNNoise <-> TestHarness for training capture
    rnnoise.setTestHarness(&testHarness);
    testHarness.setRNNoise(&rnnoise);

    // AdaptiveNR uses RNNoise VAD for quiet-period detection
    adaptiveNR.setVadSource(&rnnoise.vadProb);

    // VoiceGate uses RNNoise VAD for speech detection
    voiceGate.setVadSource(&rnnoise.vadProb);

    // MicEQ drives VoiceEQ during combined 'train eq'
    micEQ.setVoiceEQ(&voiceEQ);
}

// ============================================================================
// MODULE REGISTRATION — #5: call getModuleInfo() once, register to both
// ============================================================================
static void registerModule(const ModuleInfo& info) {
    Console::registerModule(info);
    ConfigStore::registerModule(info);
}

inline void registerAllModules() {
    registerModule(inputCond.getModuleInfo());
    registerModule(aec.getModuleInfo());
    registerModule(baselineNR.getModuleInfo());
    registerModule(adaptiveNR.getModuleInfo());
    registerModule(micEQ.getModuleInfo());
    registerModule(rnnoise.getModuleInfo());
    registerModule(voiceGate.getModuleInfo());
    registerModule(voiceEQ.getModuleInfo());
    registerModule(dynamics.getModuleInfo());
    registerModule(outputStage.getModuleInfo());

    // TestHarness: Console only, no EEPROM
    Console::registerModule(testHarness.getModuleInfo());
}

#endif // PIPELINE_H
