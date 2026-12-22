// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2024 Bobby Noelte
 */
#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <mutex>
#include <string>

// OpenDTU
#include "Hoymiles.h"
#include "Configuration.h"
#include "Datastore.h"
#include "ModbusDtu.h"
#include "ModbusSettings.h"
#include "NetworkSettings.h"
#include "__compiled_constants.h"

// eModbus
#include "ModbusLogging.h"

namespace {

// SunSpec register map of the OpenDTU Total inverter (after model 1, 12 and 111/113)
constexpr uint16_t REG_MODEL_120 = 40232;
constexpr uint16_t REG_MODEL_123 = REG_MODEL_120 + 2 + 26;
constexpr uint16_t REG_END = REG_MODEL_123 + 2 + 24;

// Writable points of model 123, as offset to the model start
constexpr uint16_t IDX_WMAXLIMPCT = 5;
constexpr uint16_t IDX_WMAXLIMPCT_RVRTTMS = 7;
constexpr uint16_t IDX_WMAXLIM_ENA = 9;

struct AcValues {
    bool threePhase = false;
    float current[3] = { 0, 0, 0 };
    float voltage[3] = { NAN, NAN, NAN };
    float frequency = NAN;
    uint32_t ratedPower = 0;
};

struct LimitState {
    float percent = 100;
    uint16_t revertSeconds = 0;
    bool enabled = false;
    uint32_t lastWriteMillis = 0;
};

struct SentLimit {
    float percent;
    uint32_t millis;
};

std::mutex limitMutex;
LimitState limitState;

// Limits sent to the inverters. Only used by the control loop.
std::map<uint64_t, SentLimit> sentLimits;

LimitState getLimitState()
{
    std::lock_guard<std::mutex> lock(limitMutex);
    return limitState;
}

float average(const float sum, const uint8_t count)
{
    return count > 0 ? sum / count : NAN;
}

// Single phase inverters are combined on phase A, three phase inverters report their own phases.
AcValues collectAcValues()
{
    AcValues ac;
    float voltageSum[3] = { 0, 0, 0 };
    uint8_t voltageCount[3] = { 0, 0, 0 };
    float frequencySum = 0;
    uint8_t frequencyCount = 0;

    static const FieldId_t voltageFields[3] = { FLD_UAC_1N, FLD_UAC_2N, FLD_UAC_3N };
    static const FieldId_t currentFields[3] = { FLD_IAC_1, FLD_IAC_2, FLD_IAC_3 };

    for (uint8_t i = 0; i < Hoymiles.getNumInverters(); i++) {
        auto inv = Hoymiles.getInverterByPos(i);
        if (inv == nullptr || !inv->getEnablePolling()) {
            continue;
        }

        auto stats = inv->Statistics();
        const bool threePhase = stats->hasChannelFieldValue(TYPE_AC, CH0, FLD_UAC_1N);
        ac.threePhase |= threePhase;
        ac.ratedPower += inv->DevInfo()->getMaxPower();

        if (!inv->isReachable()) {
            continue;
        }

        if (threePhase) {
            for (uint8_t p = 0; p < 3; p++) {
                ac.current[p] += stats->getChannelFieldValue(TYPE_AC, CH0, currentFields[p]);
                voltageSum[p] += stats->getChannelFieldValue(TYPE_AC, CH0, voltageFields[p]);
                voltageCount[p]++;
            }
        } else {
            ac.current[0] += stats->getChannelFieldValue(TYPE_AC, CH0, FLD_IAC);
            voltageSum[0] += stats->getChannelFieldValue(TYPE_AC, CH0, FLD_UAC);
            voltageCount[0]++;
        }
        frequencySum += stats->getChannelFieldValue(TYPE_AC, CH0, FLD_F);
        frequencyCount++;
    }

    for (uint8_t p = 0; p < 3; p++) {
        ac.voltage[p] = average(voltageSum[p], voltageCount[p]);
    }
    ac.frequency = average(frequencySum, frequencyCount);

    return ac;
}

// Phase B and C do not exist in the single phase model
float phaseValue(const AcValues& ac, const float values[3], const uint8_t phase)
{
    return (phase == 0 || ac.threePhase) ? values[phase] : NAN;
}

} // namespace

// OpenDTU Total inverter
// - FC 0x10 requests (write multiple registers) to the power limit of model 123
ModbusMessage OpenDTUTotalWrite(ModbusMessage request) {
    uint16_t addr = 0;          // Start address
    uint16_t words = 0;         // # of words to write
    uint8_t bytes = 0;          // # of bytes to write
    ModbusMessage response;

    request.get(2, addr);
    request.get(4, words);
    request.get(6, bytes);

    if (!Configuration.get().Modbus.PowerLimitEnabled) {
        response.setError(request.getServerID(), request.getFunctionCode(), ILLEGAL_FUNCTION);
        return response;
    }
    if (words == 0 || bytes != words * 2 || request.size() != static_cast<size_t>(7 + bytes)) {
        response.setError(request.getServerID(), request.getFunctionCode(), ILLEGAL_DATA_VALUE);
        return response;
    }
    if (addr < REG_MODEL_123 + 2 || addr + words > REG_END) {
        LOG_W("Illegal data address 0x%04x:%d\n", (int)addr, (int)words);
        response.setError(request.getServerID(), request.getFunctionCode(), ILLEGAL_DATA_ADDRESS);
        return response;
    }

    LimitState limit = getLimitState();
    for (uint16_t i = 0; i < words; i++) {
        uint16_t val = 0;
        request.get(7 + 2 * i, val);

        switch (addr + i - REG_MODEL_123) {
            case IDX_WMAXLIMPCT:
                if (val > 1000) {
                    response.setError(request.getServerID(), request.getFunctionCode(), ILLEGAL_DATA_VALUE);
                    return response;
                }
                limit.percent = val / 10.0f;
                break;
            case IDX_WMAXLIMPCT_RVRTTMS:
                limit.revertSeconds = val;
                break;
            case IDX_WMAXLIM_ENA:
                limit.enabled = val == 1;
                break;
            default:
                // Other controls are not implemented
                break;
        }
    }
    limit.lastWriteMillis = millis();

    {
        std::lock_guard<std::mutex> lock(limitMutex);
        limitState = limit;
    }

    response.add(request.getServerID(), request.getFunctionCode(), addr, words);
    return response;
}

// Apply the power limit of model 123 to the inverters and drop it again once it is
// disabled or was not refreshed in time. Inverters never limited by Modbus are left alone.
void OpenDTUTotalControlLoop() {
    static const uint32_t RESEND_INTERVAL_MS = 60 * 1000;

    LimitState limit;
    {
        std::lock_guard<std::mutex> lock(limitMutex);
        if (!Configuration.get().Modbus.PowerLimitEnabled) {
            limitState.enabled = false;
        }
        if (limitState.enabled && limitState.revertSeconds > 0
                && millis() - limitState.lastWriteMillis > limitState.revertSeconds * 1000UL) {
            LOG_W("Power limit not refreshed for %d s - reverting\n", (int)limitState.revertSeconds);
            limitState.enabled = false;
        }
        limit = limitState;
    }

    if (!limit.enabled && sentLimits.empty()) {
        return;
    }

    const float target = limit.enabled ? limit.percent : 100;

    for (uint8_t i = 0; i < Hoymiles.getNumInverters(); i++) {
        auto inv = Hoymiles.getInverterByPos(i);
        if (inv == nullptr || !inv->getEnablePolling() || !inv->getEnableCommands() || !inv->isReachable()) {
            continue;
        }

        auto sent = sentLimits.find(inv->serial());
        if (sent == sentLimits.end() && !limit.enabled) {
            continue;
        }

        if (sent != sentLimits.end() && sent->second.percent == target) {
            if (fabsf(inv->SystemConfigPara()->getLimitPercent() - target) <= 0.5f) {
                // Inverter confirmed the limit
                if (!limit.enabled) {
                    sentLimits.erase(sent);
                }
                continue;
            }
            if (millis() - sent->second.millis < RESEND_INTERVAL_MS) {
                continue;
            }
        }

        inv->sendActivePowerControlRequest(target, PowerLimitControlType::RelativNonPersistent);
        sentLimits[inv->serial()] = { target, millis() };
    }
}

// OpenDTU Total inverter
// - FC 0x03 requests (read holding registers)
ModbusMessage OpenDTUTotal(ModbusMessage request) {
    uint16_t addr = 0;          // Start address
    uint16_t words = 0;         // # of words requested

    const CONFIG_T& config = Configuration.get();

    // read address from request
    request.get(2, addr);
    // read # of words from request
    request.get(4, words);

    if (words == 0 || words > 125) {
        // Not a valid read request
        ModbusMessage error;
        error.setError(request.getServerID(), request.getFunctionCode(), ILLEGAL_DATA_VALUE);
        return error;
    }

    uint16_t response_size = words * 2 + 6;
    ModbusDTUMessage response(response_size);     // The Modbus message we are going to give back

    LOG_D("Request FC03 0x%04x:%d - response with size %d\n", (int)addr, (int)words, (int)response_size);

    const AcValues ac = collectAcValues();
    const LimitState limit = getLimitState();
    // Without power limit control model 123 is not announced
    const uint16_t regEnd = config.Modbus.PowerLimitEnabled ? REG_END : REG_MODEL_123;

    if (addr >= 40000) {
        // SunSpec - OpenDTU Total inverter

        // Set up response
        response.add(request.getServerID(), request.getFunctionCode(), (uint8_t)(words * 2));

        // Complete response
        for (uint16_t reg = addr; reg < (addr + words); reg++) {
            if (reg < 40070) {
                // Model 1 - SunSpec Common Registers
                uint8_t reg_idx = reg - 40000;

                switch (reg_idx) {
                    case 0 ... 1:
                        // SunS
                        response.addString("SunS", reg_idx - 0);
                        break;
                    case 2:
                        // Model ID
                        response.addUInt16(1);
                        break;
                    case 3:
                        // SunSpec model register count (length without header (4))
                        response.addUInt16(66);
                        break;
                    case 4 ... 19:
                        // Manufacturer - string
                        response.addString("OpenDTU", reg_idx - 4);
                        break;
                    case 20 ... 35:
                        // Model - string
                        response.addString("OpenDTU Total", reg_idx - 20);
                        break;
                    case 36 ... 43:
                        // Options - string
                        response.addString(config.Dev_PinMapping, reg_idx - 36);
                        break;
                    case 44 ... 51:
                        // Version - string
                        response.addString(__COMPILED_GIT_HASH__, reg_idx - 44);
                        break;
                    case 52 ... 67:
                        // Serial Number - string
                        response.addUInt64AsHexString(config.Dtu.Serial, reg_idx - 52);
                        break;
                    case 68:
                        // Device Address - uint16
                        response.addUInt16(request.getServerID());
                        break;
                    default:
                        // Pad
                        response.addUInt16(0x8000);
                        break;
                }
            } else if (reg < 40170) { // >= 40070
                // Model 12 - IPv4 Model
                uint8_t reg_idx = reg - 40070;

                switch (reg_idx) {
                    case 0:
                        // Model ID
                        response.addUInt16(12);
                        break;
                    case 1:
                        // SunSpec model register count (length without model header (2))
                        response.addUInt16(98);
                        break;
                    case 2 ... 4:
                        // Interface name
                        response.addString(NetworkSettings.macAddress(), reg_idx - 2);
                        break;
                    case 11 ... 18:
                        // IP - string
                        response.addIPAddressAsString(NetworkSettings.localIP(), reg_idx - 11);
                        break;
                    case 19 ... 26:
                        // Netmask - string
                        response.addIPAddressAsString(NetworkSettings.subnetMask(), reg_idx - 19);
                        break;
                    case 27 ... 34:
                        // Gateway - string
                        response.addIPAddressAsString(NetworkSettings.gatewayIP(), reg_idx - 27);
                        break;
                    case 35 ... 42:
                        // DNS1 - string
                        response.addIPAddressAsString(NetworkSettings.dnsIP(0), reg_idx - 35);
                        break;
                    case 43 ... 50:
                        // DNS2 - string
                        response.addIPAddressAsString(NetworkSettings.dnsIP(1), reg_idx - 43);
                        break;
                    case 51 ... 62:
                        // NTP1 - string
                        response.addUInt16(0);
                        break;
                    case 63 ... 74:
                        // NTP2 - string
                        response.addUInt16(0);
                        break;
                    case 75 ... 86:
                        // Domain name - string
                        response.addUInt16(0);
                        break;
                    case 87 ... 98:
                        // Host name - string
                        response.addString(NetworkSettings.getHostname(), reg_idx - 87);
                        break;
                    default:
                        // Points set to NaN
                        response.addUInt16(0x8000);
                        break;
                }
            } else if (reg < REG_MODEL_120) { // >= 40170
                // Model 111/113 - Inverter (Single/Three Phase) FLOAT Model
                // The Inverter Manager acts as a virtual inverter that combines the individual
                // measured values of the inverters, if useful.
                uint8_t reg_idx = reg - 40170;

                switch (reg_idx) {
                    case 0:
                        // Model ID
                        response.addUInt16(ac.threePhase ? 113 : 111);
                        break;
                    case 1:
                        // SunSpec model register count (length without model header (2))
                        response.addUInt16(60);
                        break;
                    case 2 ... 3:
                        // AC Total Current (A)
                        response.addFloat32(ac.current[0] + ac.current[1] + ac.current[2], reg_idx - 2);
                        break;
                    case 4 ... 9:
                        // AC Phase A/B/C Current (A)
                        response.addFloat32(phaseValue(ac, ac.current, (reg_idx - 4) / 2), reg_idx & 0x01);
                        break;
                    case 16 ... 21:
                        // AC Voltage Phase A/B/C to N (V)
                        response.addFloat32(phaseValue(ac, ac.voltage, (reg_idx - 16) / 2), reg_idx & 0x01);
                        break;
                    case 22 ... 23:
                        // AC Power (W)
                        response.addFloat32(Datastore.getTotalAcPowerEnabled(), reg_idx - 22);
                        break;
                    case 24 ... 25:
                        // AC Frequency (Hz)
                        response.addFloat32(ac.frequency, reg_idx - 24);
                        break;
                    case 32 ... 33:
                         // AC Energy (Wh)
                        response.addFloat32(Datastore.getTotalAcYieldTotalEnabled() * 1000, reg_idx - 32);
                        break;
                    case 38 ... 39:
                        // DC Power (W)
                        response.addFloat32(Datastore.getTotalDcPowerEnabled(), reg_idx - 38);
                        break;
                    case 48:
                        // Operating state - enum16: 2 = sleeping, 4 = MPPT, 5 = throttled
                        response.addUInt16(!Datastore.getIsAtLeastOneProducing() ? 2 : (limit.enabled ? 5 : 4));
                        break;
                    case 49:
                        // Vendor operating state - enum16, not implemented
                        response.addUInt16(0xFFFF);
                        break;
                    case 50 ... 61:
                        // bitfield32
                        response.addUInt16(0);
                        break;
                    default:
                        // float32 - Not a Number
                        response.addFloat32(NAN, reg_idx & 0x01);
                        break;
                }
            } else if (reg < REG_MODEL_123) {
                // Model 120 - Nameplate Ratings
                switch (reg - REG_MODEL_120) {
                    case 0:
                        // Model ID
                        response.addUInt16(120);
                        break;
                    case 1:
                        // SunSpec model register count (length without model header (2))
                        response.addUInt16(26);
                        break;
                    case 2:
                        // DER type - enum16: 4 = PV
                        response.addUInt16(4);
                        break;
                    case 3:
                        // Continuous power output capability (W)
                        response.addUInt16(std::min<uint32_t>(ac.ratedPower, 0xFFFE));
                        break;
                    case 4:
                        // Scale factor of power rating
                        response.addUInt16(0);
                        break;
                    case 5: case 12: case 19: case 21: case 23: case 25:
                        // uint16 - not implemented
                        response.addUInt16(0xFFFF);
                        break;
                    default:
                        // int16, sunssf, pad - not implemented
                        response.addUInt16(0x8000);
                        break;
                }
            } else if (reg < regEnd) {
                // Model 123 - Immediate Inverter Controls
                switch (reg - REG_MODEL_123) {
                    case 0:
                        // Model ID
                        response.addUInt16(123);
                        break;
                    case 1:
                        // SunSpec model register count (length without model header (2))
                        response.addUInt16(24);
                        break;
                    case 4:
                        // Conn - enum16: 1 = connected
                        response.addUInt16(1);
                        break;
                    case IDX_WMAXLIMPCT:
                        // Power limit in 0.1 % of rated power
                        response.addUInt16(static_cast<uint16_t>(lroundf(limit.percent * 10)));
                        break;
                    case IDX_WMAXLIMPCT_RVRTTMS:
                        // Timeout (s) after which the limit is dropped again
                        response.addUInt16(limit.revertSeconds);
                        break;
                    case IDX_WMAXLIM_ENA:
                        // Power limit enabled - enum16
                        response.addUInt16(limit.enabled ? 1 : 0);
                        break;
                    case 23:
                        // Scale factor of power limit
                        response.addUInt16(static_cast<uint16_t>(-1));
                        break;
                    case 10: case 15 ... 17: case 24 ... 25:
                        // int16, sunssf - not implemented
                        response.addUInt16(0x8000);
                        break;
                    default:
                        // uint16, enum16 - not implemented
                        response.addUInt16(0xFFFF);
                        break;
                }
            } else if (reg < regEnd + 2) {
                // Mark end of models
                response.addUInt16(reg == regEnd ? 0xFFFF : 0);
            } else {
                goto address_error;
            }
        }
    } else {
address_error:
        // No valid regs - send respective error response
        LOG_W("Illegal data address 0x%04x:%d\n", (int)addr, (int)words);
        response.setError(request.getServerID(), request.getFunctionCode(), ILLEGAL_DATA_ADDRESS);
    }

respond:
    HEXDUMP_D("Response FC03", response.data(), response.size());

    // Send response back
    return response;
}
