// ConfigStore.h — EEPROM configuration manager
#ifndef CONFIGSTORE_H
#define CONFIGSTORE_H

#include "Framework.h"

// EEPROM_MAGIC is defined in Framework.h

namespace ConfigStore {
    void registerModule(const ModuleInfo& info);
    void load();
    void save();
    void resetDefaults();
    void markDirty();     // Schedule auto-save in 5 seconds
    void poll();          // Call from loop() — handles auto-save timer
}

#endif
