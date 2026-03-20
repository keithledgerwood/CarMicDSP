// Console.h — Serial command router
#ifndef CONSOLE_H
#define CONSOLE_H

#include "Framework.h"

namespace Console {
    void init();
    void registerModule(const ModuleInfo& info);
    void poll();       // Call from loop() — reads serial, dispatches commands
    void printHelp();
    void printStatus();

    // Meter (continuous level display)
    void setMeterEnabled(bool on);
    bool isMeterEnabled();
    void printMeter(float inPeak, float outPeak);  // Called from loop() if enabled
}

#endif // CONSOLE_H
