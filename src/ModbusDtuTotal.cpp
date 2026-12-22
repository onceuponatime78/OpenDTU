// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2024 Bobby Noelte
 */
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <vector>

// OpenDTU
#include "Hoymiles.h"
#include "Configuration.h"
#include "ModbusDtu.h"
#include "ModbusSettings.h"
#include "NetworkSettings.h"
#include "__compiled_constants.h"

// eModbus
#include "ModbusLogging.h"

#undef TAG
static const char* TAG = "modbus";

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
    float power = 0;
    float dcPower = 0;
    // Sum of the rated power, 0 as long as it is not known for all inverters
    uint32_t ratedPower = 0;
    // Energy in Wh, only valid if all inverters delivered their counter
    double energy = 0;
    bool energyValid = true;
};

// DC input of an inverter, reported as tracker in model 160
struct DcChannel {
    std::shared_ptr<InverterAbstract> inv;
    ChannelNum_t chan;
};

struct LimitState {
    float percent = 100;
    uint16_t revertSeconds = 0;
    bool enabled = false;
    uint32_t lastWriteMillis = 0;
    bool written = false;
};

struct SentLimit {
    float percent;
    uint32_t millis;
};

std::mutex limitMutex;
LimitState limitState;

std::atomic<uint32_t> lastRequestMillis { 0 };
std::atomic<bool> requested { false };

// Limits sent to the inverters. Only used by the control loop.
std::map<uint64_t, SentLimit> sentLimits;

// Inverters whose limit was checked after startup. Only used by the control loop.
std::set<uint64_t> checkedLimits;

LimitState getLimitState()
{
    std::lock_guard<std::mutex> lock(limitMutex);
    return limitState;
}

float average(const float sum, const uint8_t count)
{
    return count > 0 ? sum / count : NAN;
}

// Rated power of an inverter, the last known one as long as the inverter did not report it
uint16_t ratedPower(InverterAbstract& inv, const INVERTER_CONFIG_T& cfg)
{
    const uint16_t maxPower = inv.DevInfo()->getMaxPower();
    return maxPower > 0 ? maxPower : cfg.MaxPower;
}

// Three phase inverters report their own phases, single phase inverters are assigned to the
// configured phase. If all inverters feed the same phase the single phase model is used.
AcValues collectAcValues()
{
    AcValues ac;
    float voltageSum[3] = { 0, 0, 0 };
    uint8_t voltageCount[3] = { 0, 0, 0 };
    float frequencySum = 0;
    uint8_t frequencyCount = 0;
    uint8_t usedPhases = 0;
    bool ratedPowerValid = true;

    static const FieldId_t voltageFields[3] = { FLD_UAC_1N, FLD_UAC_2N, FLD_UAC_3N };
    static const FieldId_t currentFields[3] = { FLD_IAC_1, FLD_IAC_2, FLD_IAC_3 };

    for (uint8_t i = 0; i < Hoymiles.getNumInverters(); i++) {
        auto inv = Hoymiles.getInverterByPos(i);
        if (inv == nullptr) {
            continue;
        }
        // The configured state is used, the actual polling state changes at night
        const auto cfg = Configuration.getInverterConfig(inv->serial());
        if (cfg == nullptr || !cfg->Poll_Enable) {
            continue;
        }

        auto stats = inv->Statistics();
        const bool threePhase = stats->hasChannelFieldValue(TYPE_AC, CH0, FLD_UAC_1N);
        const uint8_t phase = constrain(cfg->Phase, 1, 3) - 1;
        usedPhases |= threePhase ? 0x07 : (1 << phase);

        const uint16_t rated = ratedPower(*inv, *cfg);
        ac.ratedPower += rated;
        ratedPowerValid &= rated > 0;

        const float yieldTotal = stats->getChannelFieldValue(TYPE_INV, CH0, FLD_YT);
        ac.energy += yieldTotal * 1000.0;
        ac.energyValid &= yieldTotal > 0;

        // The last values are kept while an inverter is not reachable
        if (!inv->isReachable() || stats->getLastUpdate() == 0) {
            continue;
        }

        ac.power += stats->getChannelFieldValue(TYPE_AC, CH0, FLD_PAC);
        for (const auto chan : stats->getChannelsByType(TYPE_DC)) {
            ac.dcPower += stats->getChannelFieldValue(TYPE_DC, chan, FLD_PDC);
        }

        if (threePhase) {
            for (uint8_t p = 0; p < 3; p++) {
                ac.current[p] += stats->getChannelFieldValue(TYPE_AC, CH0, currentFields[p]);
                voltageSum[p] += stats->getChannelFieldValue(TYPE_AC, CH0, voltageFields[p]);
                voltageCount[p]++;
            }
        } else {
            ac.current[phase] += stats->getChannelFieldValue(TYPE_AC, CH0, FLD_IAC);
            voltageSum[phase] += stats->getChannelFieldValue(TYPE_AC, CH0, FLD_UAC);
            voltageCount[phase]++;
        }
        frequencySum += stats->getChannelFieldValue(TYPE_AC, CH0, FLD_F);
        frequencyCount++;
    }

    if (!ratedPowerValid) {
        ac.ratedPower = 0;
    }

    // More than one phase in use
    ac.threePhase = (usedPhases & (usedPhases - 1)) != 0;
    if (!ac.threePhase) {
        // The single phase model has its values on phase A
        for (uint8_t p = 1; p < 3; p++) {
            ac.current[0] += ac.current[p];
            voltageSum[0] += voltageSum[p];
            voltageCount[0] += voltageCount[p];
        }
    }

    for (uint8_t p = 0; p < 3; p++) {
        ac.voltage[p] = average(voltageSum[p], voltageCount[p]);
    }
    if (ac.threePhase) {
        // Victron weights the power of all phases by voltage * current, a phase without
        // a voltage would invalidate the other phases
        for (auto& voltage : ac.voltage) {
            voltage = std::isnan(voltage) ? 0 : voltage;
        }
    }
    ac.frequency = average(frequencySum, frequencyCount);

    return ac;
}

std::vector<DcChannel> collectDcChannels()
{
    std::vector<DcChannel> channels;

    for (uint8_t i = 0; i < Hoymiles.getNumInverters(); i++) {
        auto inv = Hoymiles.getInverterByPos(i);
        if (inv == nullptr) {
            continue;
        }
        const auto cfg = Configuration.getInverterConfig(inv->serial());
        if (cfg == nullptr || !cfg->Poll_Enable) {
            continue;
        }
        for (const auto chan : inv->Statistics()->getChannelsByType(TYPE_DC)) {
            channels.push_back({ inv, chan });
        }
    }

    return channels;
}

// Name of the DC input or name of the inverter and number of the input
String dcChannelName(const DcChannel& channel)
{
    const auto cfg = Configuration.getInverterConfig(channel.inv->serial());
    if (cfg != nullptr && channel.chan < INV_MAX_CHAN_COUNT && cfg->channel[channel.chan].Name[0] != 0) {
        return cfg->channel[channel.chan].Name;
    }
    return String(channel.inv->name()) + " " + String(channel.chan + 1);
}

// Value of a DC input as unsigned fixed point number, 0 while the inverter is not reachable
uint16_t dcChannelValue(const DcChannel& channel, const FieldId_t field, const float scale)
{
    if (!channel.inv->isReachable()) {
        return 0;
    }
    const float value = channel.inv->Statistics()->getChannelFieldValue(TYPE_DC, channel.chan, field) * scale;
    return static_cast<uint16_t>(constrain(lroundf(value), 0L, 0xFFFEL));
}

// Start of model 160 behind the last fixed model
uint16_t regModel160()
{
    return Configuration.get().Modbus.PowerLimitEnabled ? REG_END : REG_MODEL_123;
}

// A limit sent before a restart is still set in the inverter. Take over the limit an inverter
// reports for the first time, so it is dropped again like any other limit set by Modbus.
void adoptInverterLimits()
{
    for (uint8_t i = 0; i < Hoymiles.getNumInverters(); i++) {
        auto inv = Hoymiles.getInverterByPos(i);
        if (inv == nullptr || !inv->getEnableCommands() || inv->SystemConfigPara()->getLastUpdate() == 0) {
            continue;
        }
        if (!checkedLimits.insert(inv->serial()).second) {
            continue;
        }

        const float percent = inv->SystemConfigPara()->getLimitPercent();
        if (percent < 99.5f && sentLimits.find(inv->serial()) == sentLimits.end()) {
            sentLimits[inv->serial()] = { percent, millis() };
        }
    }
}

// Remember the rated power of the inverters, they do not report it at night
void persistRatedPower()
{
    bool changed = false;

    for (uint8_t i = 0; i < Hoymiles.getNumInverters(); i++) {
        auto inv = Hoymiles.getInverterByPos(i);
        if (inv == nullptr) {
            continue;
        }
        const auto cfg = Configuration.getInverterConfig(inv->serial());
        const uint16_t maxPower = inv->DevInfo()->getMaxPower();
        if (cfg != nullptr && maxPower > 0 && cfg->MaxPower != maxPower) {
            cfg->MaxPower = maxPower;
            changed = true;
        }
    }

    if (changed) {
        Configuration.write();
    }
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
    limit.written = true;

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
    // Time for the Modbus client to set its limit again after a restart
    static const uint32_t STARTUP_GRACE_MS = 120 * 1000;

    const auto& modbus = Configuration.get().Modbus;
    const bool limitAllowed = modbus.TCPEnabled && modbus.PowerLimitEnabled;

    if (modbus.TCPEnabled) {
        persistRatedPower();
    }

    LimitState limit;
    {
        std::lock_guard<std::mutex> lock(limitMutex);
        if (!limitAllowed) {
            limitState.enabled = false;
        }
        if (limitState.enabled && limitState.revertSeconds > 0
                && millis() - limitState.lastWriteMillis > limitState.revertSeconds * 1000UL) {
            ESP_LOGW(TAG, "Power limit not refreshed for %d s, reverting", static_cast<int>(limitState.revertSeconds));
            limitState.enabled = false;
        }
        limit = limitState;
    }

    if (limitAllowed) {
        adoptInverterLimits();
    }

    if (!limit.enabled && sentLimits.empty()) {
        return;
    }
    if (!limit.written && millis() < STARTUP_GRACE_MS) {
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

        ESP_LOGI(TAG, "Set power limit of %s to %.1f %%", inv->name(), target);
        inv->sendActivePowerControlRequest(target, PowerLimitControlType::RelativNonPersistent);
        sentLimits[inv->serial()] = { target, millis() };
    }
}

OpenDTUTotalStatus_t OpenDTUTotalStatus() {
    const AcValues ac = collectAcValues();
    const LimitState limit = getLimitState();

    OpenDTUTotalStatus_t status;
    status.model = ac.threePhase ? 113 : 111;
    status.ratedPower = ac.ratedPower;
    status.energyValid = ac.energyValid;
    status.trackers = collectDcChannels().size();
    status.lastRequestSeconds = requested ? static_cast<int32_t>((millis() - lastRequestMillis) / 1000) : -1;
    status.limitEnabled = limit.enabled;
    status.limitPercent = limit.percent;
    status.limitRevertSeconds = limit.revertSeconds;
    status.limitLastWriteSeconds = limit.written ? static_cast<int32_t>((millis() - limit.lastWriteMillis) / 1000) : -1;
    return status;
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
    const uint16_t reg160 = regModel160();
    // The DC inputs are only needed for model 160 and the end marker behind it
    std::vector<DcChannel> dc;
    if (addr + words > reg160) {
        dc = collectDcChannels();
    }
    const uint32_t regEnd = reg160 + 2 + 8 + 20 * dc.size();

    lastRequestMillis = millis();
    requested = true;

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
                        response.addFloat32(ac.power, reg_idx - 22);
                        break;
                    case 24 ... 25:
                        // AC Frequency (Hz)
                        response.addFloat32(ac.frequency, reg_idx - 24);
                        break;
                    case 32 ... 33:
                         // AC Energy (Wh)
                        // Not a number until all inverters delivered their counter, the sum would jump otherwise
                        response.addFloat32(ac.energyValid ? static_cast<float>(ac.energy) : NAN, reg_idx - 32);
                        break;
                    case 38 ... 39:
                        // DC Power (W)
                        response.addFloat32(ac.dcPower, reg_idx - 38);
                        break;
                    case 48:
                        // Operating state - enum16: 2 = sleeping, 4 = MPPT, 5 = throttled
                        response.addUInt16(!(ac.power > 0) ? 2 : (limit.enabled ? 5 : 4));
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
            } else if (reg < reg160) {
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
            } else if (reg < regEnd) {
                // Model 160 - Multiple MPPT Inverter Extension Model, one tracker per DC input
                const uint16_t reg_idx = reg - reg160;

                if (reg_idx < 10) {
                    switch (reg_idx) {
                        case 0:
                            // Model ID
                            response.addUInt16(160);
                            break;
                        case 1:
                            // SunSpec model register count (length without model header (2))
                            response.addUInt16(8 + 20 * dc.size());
                            break;
                        case 2:
                            // Scale factor of current
                            response.addUInt16(static_cast<uint16_t>(-2));
                            break;
                        case 3 ... 4:
                            // Scale factor of voltage and power
                            response.addUInt16(static_cast<uint16_t>(-1));
                            break;
                        case 8:
                            // Number of trackers
                            response.addUInt16(dc.size());
                            break;
                        case 9:
                            // Timestamp period - not implemented
                            response.addUInt16(0xFFFF);
                            break;
                        default:
                            // Scale factor of energy, global events
                            response.addUInt16(0);
                            break;
                    }
                } else {
                    const DcChannel& channel = dc[(reg_idx - 10) / 20];
                    const uint8_t idx = (reg_idx - 10) % 20;

                    switch (idx) {
                        case 0:
                            // Tracker ID
                            response.addUInt16((reg_idx - 10) / 20 + 1);
                            break;
                        case 1 ... 8:
                            // Tracker name - string
                            response.addString(dcChannelName(channel), idx - 1);
                            break;
                        case 9:
                            // DC Current (A)
                            response.addUInt16(dcChannelValue(channel, FLD_IDC, 100));
                            break;
                        case 10:
                            // DC Voltage (V)
                            response.addUInt16(dcChannelValue(channel, FLD_UDC, 10));
                            break;
                        case 11:
                            // DC Power (W)
                            response.addUInt16(dcChannelValue(channel, FLD_PDC, 10));
                            break;
                        case 12 ... 13:
                            // DC Energy (Wh)
                            response.addUInt32(
                                static_cast<uint32_t>(channel.inv->Statistics()->getChannelFieldValue(TYPE_DC, channel.chan, FLD_YT) * 1000),
                                idx - 12);
                            break;
                        case 14 ... 15: case 17:
                            // Timestamp, operating state - not implemented
                            response.addUInt16(0xFFFF);
                            break;
                        case 16:
                            // Temperature - not implemented
                            response.addUInt16(0x8000);
                            break;
                        default:
                            // Tracker events
                            response.addUInt16(0);
                            break;
                    }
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
