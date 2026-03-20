// Console.cpp — Serial command router
#include "Console.h"
#include "ConfigStore.h"
#include <string.h>

// ============================================================================
// STATE
// ============================================================================
static const ModuleInfo* modules[MAX_MODULES];
static uint8_t moduleCount = 0;
static char cmdBuf[128];
static uint8_t cmdPos = 0;
static bool meterEnabled = false;
static bool bypassed = false;
static bool savedStates[MAX_MODULES];

// ============================================================================
// PUBLIC API
// ============================================================================
void Console::init() {
    Serial.begin(115200);
    moduleCount = 0;
    cmdPos = 0;
    meterEnabled = false;
}

void Console::registerModule(const ModuleInfo& info) {
    if (moduleCount < MAX_MODULES) {
        modules[moduleCount++] = &info;
    }
}

void Console::setMeterEnabled(bool on) { meterEnabled = on; }
bool Console::isMeterEnabled() { return meterEnabled; }

void Console::printMeter(float inPeak, float outPeak) {
    if (!meterEnabled) return;
    float inDB  = (inPeak  > 1e-8f) ? 20.0f * log10f(inPeak)  : -80.0f;
    float outDB = (outPeak > 1e-8f) ? 20.0f * log10f(outPeak) : -80.0f;
    Serial.printf("[METER] In: %6.1f dB  Out: %6.1f dB\r\n", inDB, outDB);
}

// ============================================================================
// HELP
// ============================================================================
void Console::printHelp() {
    Serial.println(F("=== CarMicDSP v" CARMICSSP_VERSION " ==="));
    Serial.println(F("Built-in commands:"));
    Serial.println(F("  help              Show this help"));
    Serial.println(F("  status            Show all module states"));
    Serial.println(F("  bypass            Toggle all processing on/off (A/B compare)"));
    Serial.println(F("  save              Force EEPROM save"));
    Serial.println(F("  reset             Restore factory defaults"));
    Serial.println(F("  meter on/off      Toggle level meter"));
    Serial.println();
    Serial.flush();

    Serial.println(F("Module toggles:"));
    for (uint8_t m = 0; m < moduleCount; m++) {
        if (!modules[m]->shortName || modules[m]->shortName[0] == '\0') continue;
        Serial.printf("  %-18s Toggle %s [%s]\r\n",
            modules[m]->shortName, modules[m]->name,
            *(modules[m]->enabledPtr) ? "ON" : "OFF");
        Serial.flush();
    }
    Serial.println();
    Serial.flush();

    Serial.println(F("Module commands:"));
    for (uint8_t m = 0; m < moduleCount; m++) {
        for (uint8_t c = 0; c < modules[m]->numCommands; c++) {
            Serial.printf("  %s\r\n", modules[m]->commands[c].help);
        }
        Serial.flush();
    }
    Serial.println();
}

// ============================================================================
// STATUS
// ============================================================================
void Console::printStatus() {
    Serial.println(F("=== Status ==="));
    for (uint8_t m = 0; m < moduleCount; m++) {
        if (!modules[m]->shortName || modules[m]->shortName[0] == '\0') continue;
        Serial.printf("  %-16s [%s]\r\n",
            modules[m]->name,
            *(modules[m]->enabledPtr) ? "ON" : "OFF");
    }
    Serial.printf("  Meter            [%s]\r\n", meterEnabled ? "ON" : "OFF");
    if (bypassed) Serial.println(F("  *** BYPASS ACTIVE ***"));
    Serial.println();
    Serial.flush();
}

// ============================================================================
// COMMAND DISPATCH
// ============================================================================
static void processCommand(const char* line) {
    // Skip empty lines
    while (*line == ' ') line++;
    if (*line == '\0') return;

    // Extract first word
    char cmd[32];
    const char* rest = line;
    int i = 0;
    while (*rest && *rest != ' ' && i < 30) cmd[i++] = *rest++;
    cmd[i] = '\0';
    while (*rest == ' ') rest++;

    // --- Built-in commands ---
    if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        Console::printHelp();
        return;
    }
    if (strcmp(cmd, "status") == 0) {
        Console::printStatus();
        return;
    }
    if (strcmp(cmd, "save") == 0) {
        ConfigStore::save();
        Serial.println(F("Settings saved."));
        return;
    }
    if (strcmp(cmd, "reset") == 0) {
        ConfigStore::resetDefaults();
        Serial.println(F("Factory defaults restored. Rebooting..."));
        delay(500);
        SCB_AIRCR = 0x05FA0004;  // Teensy 4.0 software reset
        return;
    }
    if (strcmp(cmd, "meter") == 0) {
        if (strcmp(rest, "on") == 0) {
            meterEnabled = true;
            Serial.println(F("Meter ON"));
        } else if (strcmp(rest, "off") == 0) {
            meterEnabled = false;
            Serial.println(F("Meter OFF"));
        } else {
            meterEnabled = !meterEnabled;
            Serial.printf("Meter %s\r\n", meterEnabled ? "ON" : "OFF");
        }
        return;
    }
    if (strcmp(cmd, "bypass") == 0) {
        if (!bypassed) {
            // Save current states and disable all toggleable modules
            for (uint8_t m = 0; m < moduleCount; m++) {
                if (!modules[m]->shortName || modules[m]->shortName[0] == '\0') continue;
                savedStates[m] = *(modules[m]->enabledPtr);
                *(modules[m]->enabledPtr) = false;
            }
            bypassed = true;
            Serial.println(F("BYPASS ON — all processing disabled"));
        } else {
            // Restore saved states
            for (uint8_t m = 0; m < moduleCount; m++) {
                if (!modules[m]->shortName || modules[m]->shortName[0] == '\0') continue;
                *(modules[m]->enabledPtr) = savedStates[m];
            }
            bypassed = false;
            Serial.println(F("BYPASS OFF — processing restored"));
        }
        return;
    }

    // --- "train" meta-command routing ---
    if (strcmp(cmd, "train") == 0) {
        // Find the module that owns this train sub-command
        // Supports sub-args: "train rnnoise bg" matches command "train rnnoise"
        // and passes "bg" as args to the handler.
        for (uint8_t m = 0; m < moduleCount; m++) {
            for (uint8_t c = 0; c < modules[m]->numCommands; c++) {
                if (strncmp(modules[m]->commands[c].name, "train ", 6) == 0) {
                    const char* modTrainType = modules[m]->commands[c].name + 6;
                    int mtLen = strlen(modTrainType);
                    if (strncmp(rest, modTrainType, mtLen) == 0 &&
                        (rest[mtLen] == '\0' || rest[mtLen] == ' ')) {
                        const char* subArgs = rest + mtLen;
                        while (*subArgs == ' ') subArgs++;
                        modules[m]->commands[c].handler(subArgs);
                        return;
                    }
                }
            }
        }
        Serial.println(F("Unknown train target. Options: baseline, eq, rnnoise"));
        return;
    }

    // --- Module toggle (shortName matches command) ---
    for (uint8_t m = 0; m < moduleCount; m++) {
        if (strcmp(cmd, modules[m]->shortName) == 0) {
            // If there are args, check for module-specific sub-commands first
            if (*rest != '\0') {
                // Try matching "shortName subcommand" as a module command
                char fullCmd[192];
                snprintf(fullCmd, sizeof(fullCmd), "%s %s", cmd, rest);

                // Find where sub-args start (after first word of rest)
                const char* subRest = rest;
                while (*subRest && *subRest != ' ') subRest++;
                while (*subRest == ' ') subRest++;

                for (uint8_t c = 0; c < modules[m]->numCommands; c++) {
                    // Check if command name matches "shortName subCmd"
                    if (strcmp(modules[m]->commands[c].name, fullCmd) == 0 ||
                        strcmp(modules[m]->commands[c].name, rest) == 0) {
                        modules[m]->commands[c].handler(subRest);
                        return;
                    }
                }

                // If rest is a number or specific value, pass to first command handler
                if (modules[m]->numCommands > 0) {
                    modules[m]->commands[0].handler(rest);
                    return;
                }
            }

            // No args — toggle (only if module is toggleable)
            if (modules[m]->enabledPtr) {
                bool* en = modules[m]->enabledPtr;
                *en = !(*en);
                Serial.printf("%s %s\r\n", modules[m]->name, *en ? "ON" : "OFF");
                ConfigStore::markDirty();
            }
            return;
        }
    }

    // --- Direct module command match ---
    for (uint8_t m = 0; m < moduleCount; m++) {
        for (uint8_t c = 0; c < modules[m]->numCommands; c++) {
            // Check if the full line starts with the command name
            size_t clen = strlen(modules[m]->commands[c].name);
            if (strncmp(line, modules[m]->commands[c].name, clen) == 0 &&
                (line[clen] == '\0' || line[clen] == ' ')) {
                const char* args = line + clen;
                while (*args == ' ') args++;
                modules[m]->commands[c].handler(args);
                return;
            }
        }
    }

    Serial.printf("Unknown command: '%s'. Type 'help' for options.\r\n", cmd);
}

// ============================================================================
// POLL — call from loop()
// ============================================================================
void Console::poll() {
    while (Serial.available()) {
        char ch = Serial.read();
        if (ch == '\r' || ch == '\n') {
            if (cmdPos > 0) {
                cmdBuf[cmdPos] = '\0';
                processCommand(cmdBuf);
                cmdPos = 0;
            }
        } else if (cmdPos < sizeof(cmdBuf) - 1) {
            cmdBuf[cmdPos++] = ch;
        }
    }
}
