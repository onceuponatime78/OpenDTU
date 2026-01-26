// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Modbus TCP settings and server bootstrap
 */

#include "ModbusSettings.h"

#include "Configuration.h"
#include "MessageOutput.h"
#include "ModbusSunSpec.h"
#include "defaults.h"

#include <esp_log.h>
#include <Hoymiles.h>

// eModbus
#include <ModbusServerTCPasync.h>

static ModbusServerTCPasync ModbusTCPServer;
static SunSpecServer SunSpec;
#undef TAG
static const char* TAG = "modbus";

ModbusSettingsClass::ModbusSettingsClass() = default;

void ModbusSettingsClass::init()
{
    performConfig();
}

void ModbusSettingsClass::startTCP()
{
    const CONFIG_T& cfg = Configuration.get();

    if (ModbusTCPServer.isRunning()) {
        return;
    }

    // Build entries with phase and max power
    std::vector<SunSpecEntry> entries;
    for (uint8_t i = 0; i < Hoymiles.getNumInverters(); i++) {
        auto inv = Hoymiles.getInverterByPos(i);
        if (!inv) continue;

        SunSpecEntry entry;
        entry.inverter = inv;
        entry.phase = INVERTER_PHASE_DEFAULT;
        // Match config by serial
        if (auto cfgInv = Configuration.getInverterConfig(inv->serial())) {
            entry.phase = cfgInv->Phase ? cfgInv->Phase : INVERTER_PHASE_DEFAULT;
            // Sum configured channel max power as fallback
            for (uint8_t c = 0; c < INV_MAX_CHAN_COUNT; c++) {
                entry.maxPower += cfgInv->channel[c].MaxChannelPower;
            }
        }
        // Prefer DevInfo max power if available
        if (inv->DevInfo() && inv->DevInfo()->getMaxPower() > 0) {
            entry.maxPower = inv->DevInfo()->getMaxPower();
        }
        entries.push_back(entry);
    }

    SunSpec.registerUnits(ModbusTCPServer, entries, static_cast<uint8_t>(cfg.Modbus.UnitIdBase));

    // Start server; if it fails with requested client count, fall back to 1
    if (!ModbusTCPServer.start(cfg.Modbus.Port, cfg.Modbus.Clients, 20000)) {
        ESP_LOGE(TAG, "Failed to start Modbus server (clients=%" PRIu32 ")", cfg.Modbus.Clients);
        ModbusTCPServer.stop();
        if (ModbusTCPServer.start(cfg.Modbus.Port, 1, 20000)) {
            ESP_LOGW(TAG, "Modbus server started with fallback clients=1");
        } else {
            ESP_LOGE(TAG, "Modbus server failed to start even with clients=1");
        }
    }
}

void ModbusSettingsClass::stopTCP()
{
    if (ModbusTCPServer.isRunning()) {
        ModbusTCPServer.stop();
    }
    SunSpec.clear();
}

void ModbusSettingsClass::performConfig()
{
    stopTCP();

    const CONFIG_T& cfg = Configuration.get();
    if (cfg.Modbus.Enabled) {
        startTCP();
    }
}

ModbusSettingsClass ModbusSettings;
