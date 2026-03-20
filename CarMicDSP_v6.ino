// CarMicDSP_v6.ino — Car Microphone DSP Processor v6.2
// Teensy 4.0 + PJRC Audio Adapter Board (SGTL5000) @ 48kHz
//
// Pipeline: InputCond → AEC → BaselineNR → AdaptiveNR → MicEQ → RNNoise → VoiceGate → VoiceEQ → Dynamics → OutputStage
//
// ARDUINO IDE SETTINGS:
//   Board:    Teensy 4.0
//   USB Type: Serial  (or "MTP Disk Serial" if ENABLE_MTP is defined)
//   CPU:      600 MHz

#include <Audio.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <EEPROM.h>
#include <OpenAudio_ArduinoLibrary.h>

#include "Framework.h"

// MTP Disk — controlled by #define ENABLE_MTP in Framework.h
#if defined(ENABLE_MTP)
  #include <MTP_Teensy.h>
#endif

#include "Console.h"
#include "ConfigStore.h"
#include "Pipeline.h"

// ============================================================================
// EXTERNAL POLL FUNCTIONS
// ============================================================================
extern void baselineNR_poll();
extern void adaptiveNR_poll();
extern void micEQ_poll();
extern void aec_poll();

// ============================================================================
// TIMING
// ============================================================================
static uint32_t lastMeterTime = 0;
static const uint32_t METER_INTERVAL = 500;

// ============================================================================
// I2S CLOCK — set audio sample rate (Teensy 4.x)
// ============================================================================
static void setI2SFreq(int freq) {
    // Configure SAI clock PLL for desired sample rate
    // PLL range: 27*24MHz = 648MHz to 54*24MHz = 1296MHz
    int n1 = 4;  // SAI prescaler — must make (n1*n2) a multiple of 4
    int n2 = 1 + (24000000 * 27) / (freq * 256 * n1);
    double C = ((double)freq * 256 * n1 * n2) / 24000000;
    int c0 = C;
    int c2 = 10000;
    int c1 = C * c2 - (c0 * c2);
    set_audioClock(c0, c1, c2, true);
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
    Console::init();
    delay(1500);

    Serial.println();
    Serial.println(F("================================"));
    Serial.println(F("  CarMicDSP v" CARMICSSP_VERSION));
    Serial.println(F("  Teensy 4.0 + SGTL5000 @ 48kHz"));
    Serial.println(F("================================"));
    Serial.println();
    Serial.flush();

    AudioMemory(20);
    AudioMemory_F32(50);

    setI2SFreq(SAMPLE_RATE);

    sgtl5000.enable();
    sgtl5000.inputSelect(AUDIO_INPUT_LINEIN);
    sgtl5000.lineInLevel(5, 15);  // HW: L=ref(low), R=mic(sensitive) — swapped from I2S
    sgtl5000.lineOutLevel(29);
    sgtl5000.volume(0.5);
    sgtl5000.adcHighPassFilterDisable();
    sgtl5000.autoVolumeDisable();

    pipelineSetup();

    #if defined(ENABLE_MTP)
    MTP.begin();
    MTP.addFilesystem(SD, "CarMicDSP");
    Serial.println(F("MTP Disk enabled."));
    Serial.flush();
    #endif

    registerAllModules();

    ConfigStore::load();

    // Load AEC calibration from SD (must be after SD init and module registration)
    aec.loadCalibration();

    // Apply loaded hardware settings
    inputCond.setSGTL5000(&sgtl5000);
    inputCond.applyLineInLevels();
    outputStage.applyLevels();

    // Boot tips
    if (!baselineNR.profileValid) {
        Serial.println(F("TIP: Run 'train baseline' with engine running for noise removal."));
    }
    if (!micEQ.calibrated) {
        Serial.println(F("TIP: Run 'train eq' while talking for mic + voice calibration."));
    }
    Serial.println();
    Serial.println(F("Ready. Type 'help' for commands."));
    Serial.println();
    Serial.flush();
}

// ============================================================================
// LOOP
// ============================================================================
void loop() {
    Console::poll();
    ConfigStore::poll();

    baselineNR_poll();
    adaptiveNR_poll();
    micEQ_poll();
    aec_poll();

    testHarness.poll();

    #if defined(ENABLE_MTP)
    MTP.loop();
    #endif

    if (Console::isMeterEnabled()) {
        uint32_t now = millis();
        if (now - lastMeterTime >= METER_INTERVAL) {
            lastMeterTime = now;
            Console::printMeter(inputCond.peakLevel, outputStage.outputPeak);
        }
    }
}
