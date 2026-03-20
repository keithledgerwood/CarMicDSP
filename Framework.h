// Framework.h — Core structs, constants, module registry
#ifndef FRAMEWORK_H
#define FRAMEWORK_H

#include <Arduino.h>

// ============================================================================
// MTP — uncomment to enable SD card access from computer
// Requires MTP_Teensy library + Tools > USB Type > "MTP Disk Serial (Experimental)"
// NOTE: RNNoise is disabled when MTP is enabled (memory conflict)
// ============================================================================
// #define ENABLE_MTP

// ============================================================================
// VERSION
// ============================================================================
#define CARMICSSP_VERSION "6.2"
#define EEPROM_MAGIC      0xCAFE000E  // Bumped: AEC suppress setting saved
#define MAX_MODULES       12

// ============================================================================
// SAMPLE RATE — 48kHz for RNNoise native operation
// ============================================================================
#define SAMPLE_RATE       48000
#define SAMPLE_RATE_F     48000.0f

// ============================================================================
// FFT CONSTANTS (shared legacy — used by IdleNR if re-enabled)
// BaselineNR training uses its own BASELINE_TRAIN_FFT (1024-point)
// ============================================================================
#define FFT_SIZE    256
#define FFT_HOP     (FFT_SIZE / 2)   // 128 — 50% overlap
#define FFT_BINS    (FFT_SIZE / 2)   // 128 usable bins

// ============================================================================
// MODULE INTERFACE STRUCTS
// ============================================================================

// A single serial command owned by a module
struct ModuleCommand {
    const char* name;                      // e.g., "vol"
    const char* help;                      // e.g., "vol <0-31> — Set line-out level"
    void (*handler)(const char* args);     // Function pointer to handler
};

// A single EEPROM-persisted setting owned by a module
struct ModuleSetting {
    uint16_t    offset;       // Byte offset within EEPROM data region
    void*       valuePtr;     // Pointer to live value in RAM
    uint16_t    size;         // Size in bytes
    const void* defaultPtr;   // Pointer to default value
};

// Full module registration info
struct ModuleInfo {
    const char*          name;         // e.g., "BaselineNR"
    const char*          shortName;    // e.g., "nr" (for toggle command)
    bool*                enabledPtr;   // Pointer to the module's enabled flag
    const ModuleCommand* commands;
    uint8_t              numCommands;
    const ModuleSetting* settings;
    uint8_t              numSettings;
};

#endif // FRAMEWORK_H
