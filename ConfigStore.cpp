// ConfigStore.cpp — EEPROM configuration manager
#include "ConfigStore.h"
#include <EEPROM.h>
#include <string.h>

// ============================================================================
// EEPROM LAYOUT
// ============================================================================
struct EEPROMHeader {
    uint32_t magic;
    uint16_t version;
    uint16_t dataSize;   // Stored data size — catches layout changes
    uint16_t checksum;
};
static const uint16_t HEADER_SIZE = sizeof(EEPROMHeader);
static const uint16_t DATA_START  = HEADER_SIZE;
static const uint16_t SCHEMA_VER  = 2;  // Schema version (layout changes require bump)

// ============================================================================
// STATE
// ============================================================================
static const ModuleInfo* cfgModules[MAX_MODULES];
static uint8_t cfgModuleCount = 0;
static bool dirty = false;
static uint32_t dirtyTime = 0;
static const uint32_t AUTO_SAVE_DELAY = 5000;

// ============================================================================
// CRC16 (CCITT)
// ============================================================================
static uint16_t crc16(const uint8_t* data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
        }
    }
    return crc;
}

// ============================================================================
// COMPUTE TOTAL DATA SIZE
// ============================================================================
static uint16_t totalDataSize() {
    uint16_t sz = 0;
    for (uint8_t m = 0; m < cfgModuleCount; m++) {
        sz += sizeof(bool);  // Enabled flag
        for (uint8_t s = 0; s < cfgModules[m]->numSettings; s++) {
            sz += cfgModules[m]->settings[s].size;
        }
    }
    return sz;
}

// ============================================================================
// PUBLIC API
// ============================================================================
void ConfigStore::registerModule(const ModuleInfo& info) {
    if (cfgModuleCount < MAX_MODULES) {
        cfgModules[cfgModuleCount++] = &info;
    }
}

void ConfigStore::load() {
    EEPROMHeader hdr;
    EEPROM.get(0, hdr);

    uint16_t dataSize = totalDataSize();

    // Validate magic, version, AND data size
    if (hdr.magic != EEPROM_MAGIC || hdr.version != SCHEMA_VER) {
        Serial.println(F("EEPROM: Version mismatch. Loading defaults."));
        resetDefaults();
        return;
    }
    if (hdr.dataSize != dataSize) {
        Serial.printf("EEPROM: Layout changed (stored %d, expected %d). Loading defaults.\r\n",
            hdr.dataSize, dataSize);
        resetDefaults();
        return;
    }

    // Check capacity
    if (DATA_START + dataSize > E2END + 1) {
        Serial.printf("EEPROM: Data exceeds capacity (%d > %d). Loading defaults.\r\n",
            DATA_START + dataSize, E2END + 1);
        resetDefaults();
        return;
    }

    // Read data
    uint8_t* buf = (uint8_t*)malloc(dataSize);
    if (!buf) {
        Serial.println(F("EEPROM: Alloc failed. Loading defaults."));
        resetDefaults();
        return;
    }
    for (uint16_t i = 0; i < dataSize; i++) {
        buf[i] = EEPROM.read(DATA_START + i);
    }

    uint16_t computed = crc16(buf, dataSize);
    if (computed != hdr.checksum) {
        Serial.println(F("EEPROM: Checksum mismatch. Loading defaults."));
        free(buf);
        resetDefaults();
        return;
    }

    // Unpack
    uint16_t pos = 0;
    for (uint8_t m = 0; m < cfgModuleCount; m++) {
        if (pos + sizeof(bool) <= dataSize) {
            if (cfgModules[m]->enabledPtr) {
                memcpy(cfgModules[m]->enabledPtr, buf + pos, sizeof(bool));
            }
            pos += sizeof(bool);
        }
        for (uint8_t s = 0; s < cfgModules[m]->numSettings; s++) {
            uint16_t sz = cfgModules[m]->settings[s].size;
            if (pos + sz <= dataSize) {
                memcpy(cfgModules[m]->settings[s].valuePtr, buf + pos, sz);
                pos += sz;
            }
        }
    }

    free(buf);
    Serial.printf("EEPROM: Settings loaded (%d bytes).\r\n", dataSize);
}

void ConfigStore::save() {
    uint16_t dataSize = totalDataSize();

    // Check capacity before writing
    if (DATA_START + dataSize > E2END + 1) {
        Serial.printf("EEPROM: Data too large (%d > %d). NOT saving.\r\n",
            DATA_START + dataSize, E2END + 1);
        return;
    }

    uint8_t* buf = (uint8_t*)malloc(dataSize);
    if (!buf) {
        Serial.println(F("EEPROM: Alloc failed on save."));
        return;
    }

    // Pack
    uint16_t pos = 0;
    for (uint8_t m = 0; m < cfgModuleCount; m++) {
        if (cfgModules[m]->enabledPtr) {
            memcpy(buf + pos, cfgModules[m]->enabledPtr, sizeof(bool));
        } else {
            bool dummy = true;
            memcpy(buf + pos, &dummy, sizeof(bool));
        }
        pos += sizeof(bool);
        for (uint8_t s = 0; s < cfgModules[m]->numSettings; s++) {
            uint16_t sz = cfgModules[m]->settings[s].size;
            memcpy(buf + pos, cfgModules[m]->settings[s].valuePtr, sz);
            pos += sz;
        }
    }

    // Write header with dataSize for layout validation
    EEPROMHeader hdr;
    hdr.magic    = EEPROM_MAGIC;
    hdr.version  = SCHEMA_VER;
    hdr.dataSize = dataSize;
    hdr.checksum = crc16(buf, dataSize);
    EEPROM.put(0, hdr);

    // Write data
    for (uint16_t i = 0; i < dataSize; i++) {
        EEPROM.update(DATA_START + i, buf[i]);
    }

    free(buf);
    dirty = false;
    Serial.printf("EEPROM: Saved (%d bytes).\r\n", dataSize);
}

void ConfigStore::resetDefaults() {
    for (uint8_t m = 0; m < cfgModuleCount; m++) {
        if (cfgModules[m]->enabledPtr) {
            *(cfgModules[m]->enabledPtr) = true;
        }
        for (uint8_t s = 0; s < cfgModules[m]->numSettings; s++) {
            memcpy(cfgModules[m]->settings[s].valuePtr,
                   cfgModules[m]->settings[s].defaultPtr,
                   cfgModules[m]->settings[s].size);
        }
    }
    save();
}

void ConfigStore::markDirty() {
    dirty = true;
    dirtyTime = millis();
}

void ConfigStore::poll() {
    if (dirty && (millis() - dirtyTime >= AUTO_SAVE_DELAY)) {
        save();
    }
}
