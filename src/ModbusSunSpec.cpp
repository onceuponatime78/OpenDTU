// SPDX-License-Identifier: GPL-2.0-or-later
// SunSpec aggregate server (single virtual inverter)

#include "ModbusSunSpec.h"

#include "Configuration.h"
#include "NetworkSettings.h"
#include "__compiled_constants.h"
#include <Hoymiles.h>
#include <parser/StatisticsParser.h>
#include <esp_log.h>

#include <Arduino.h>
#include <cmath>
#include <cstring>
#include <vector>

#undef TAG
static const char* TAG = "sunspec";

static constexpr uint16_t SUNSPEC_START = 40000;
static constexpr uint16_t MODEL1_START = 2;
static constexpr uint16_t MODEL1_LEN = 66;
static constexpr uint16_t MODEL12_START = MODEL1_START + 2 + MODEL1_LEN; // 70
static constexpr uint16_t MODEL12_LEN = 98;
static constexpr uint16_t MODEL113_START = MODEL12_START + 2 + MODEL12_LEN; // 170
static constexpr uint16_t MODEL113_LEN = 60;
static constexpr uint16_t MODEL123_START = MODEL113_START + 2 + MODEL113_LEN; // 232
static constexpr uint16_t MODEL123_LEN = 24;
static constexpr uint16_t MODEL_END_START = MODEL123_START + 2 + MODEL123_LEN; // 258

static inline uint16_t encodeString16(char c0, char c1)
{
    return (static_cast<uint16_t>(static_cast<uint8_t>(c0)) << 8) | static_cast<uint8_t>(c1);
}

static inline void setFloat(std::vector<uint16_t>& buf, size_t reg, float v)
{
    union {
        float f;
        uint32_t u;
    } cv;
    cv.f = v;
    buf[reg] = static_cast<uint16_t>((cv.u >> 16) & 0xFFFF);
    buf[reg + 1] = static_cast<uint16_t>(cv.u & 0xFFFF);
}

static void fillHeader(std::vector<uint16_t>& buf)
{
    buf[0] = encodeString16('S', 'u');
    buf[1] = encodeString16('n', 'S');
}

static void fillModel1(std::vector<uint16_t>& buf, const CONFIG_T& config, uint8_t unitId)
{
    buf[MODEL1_START + 0] = 1;
    buf[MODEL1_START + 1] = MODEL1_LEN;

    const char* mfr = "OpenDTU";
    for (size_t i = 0; i < 16; i += 2) {
        char c0 = (i < strlen(mfr)) ? mfr[i] : 0;
        char c1 = (i + 1 < strlen(mfr)) ? mfr[i + 1] : 0;
        buf[MODEL1_START + 2 + i / 2] = encodeString16(c0, c1);
    }

    const char* md = "ModBus Generic";
    for (size_t i = 0; i < 16; i += 2) {
        char c0 = (i < strlen(md)) ? md[i] : 0;
        char c1 = (i + 1 < strlen(md)) ? md[i + 1] : 0;
        buf[MODEL1_START + 18 + i / 2] = encodeString16(c0, c1);
    }

    // Options left empty (offset 34 in SunSpec, here 34 regs from start=2 => index 36)
    for (size_t i = 0; i < 8; i += 2) {
        buf[MODEL1_START + 34 + i / 2] = encodeString16(0, 0);
    }

    // Firmware version: first 8 chars (e.g., v25.9.11), zero-padded, at offset 42
    char verBuf[9] = {0};
    strncpy(verBuf, __COMPILED_GIT_HASH__, sizeof(verBuf) - 1);
    char* dash = strchr(verBuf, '-');
    if (dash) *dash = '\0';
    for (size_t i = 0; i < 8; i += 2) {
        char c0 = verBuf[i];
        char c1 = verBuf[i + 1];
        buf[MODEL1_START + 42 + i / 2] = encodeString16(c0, c1);
    }

    // Serial: decimal, zero-padded, 16 digits at offset 50
    char serialStr[17] = { 0 };
    snprintf(serialStr, sizeof(serialStr), "%016" PRIu64, static_cast<uint64_t>(config.Dtu.Serial));
    for (size_t i = 0; i < 16; i += 2) {
        char c0 = serialStr[i];
        char c1 = serialStr[i + 1];
        buf[MODEL1_START + 50 + i / 2] = encodeString16(c0, c1);
    }

    // DA at offset 66 (just after L=66; many clients ignore it)
    buf[MODEL1_START + 66] = unitId;
}

static void fillModel12(std::vector<uint16_t>& buf)
{
    buf[MODEL12_START + 0] = 12;
    buf[MODEL12_START + 1] = MODEL12_LEN;

    String iface = NetworkSettings.macAddress();
    for (size_t i = 0; i < 6; i += 2) {
        char c0 = (i < iface.length()) ? iface[i] : 0;
        char c1 = (i + 1 < iface.length()) ? iface[i + 1] : 0;
        buf[MODEL12_START + 2 + i / 2] = encodeString16(c0, c1);
    }

    auto addIpString = [&](uint16_t base, IPAddress ip) {
        String s = ip.toString();
        for (size_t i = 0; i < 16; i += 2) {
            char c0 = (i < s.length()) ? s[i] : 0;
            char c1 = (i + 1 < s.length()) ? s[i + 1] : 0;
            buf[base + i / 2] = encodeString16(c0, c1);
        }
    };

    addIpString(MODEL12_START + 11, NetworkSettings.localIP());
    addIpString(MODEL12_START + 19, NetworkSettings.subnetMask());
    addIpString(MODEL12_START + 27, NetworkSettings.gatewayIP());
    addIpString(MODEL12_START + 35, NetworkSettings.dnsIP(0));
    addIpString(MODEL12_START + 43, NetworkSettings.dnsIP(1));

    String host = NetworkSettings.getHostname();
    for (size_t i = 0; i < 12; i += 2) {
        char c0 = (i < host.length()) ? host[i] : 0;
        char c1 = (i + 1 < host.length()) ? host[i + 1] : 0;
        buf[MODEL12_START + 87 + i / 2] = encodeString16(c0, c1);
    }
}

static void fillModel113Aggregate(std::vector<uint16_t>& buf, const std::vector<SunSpecEntry>& entries)
{
    buf[MODEL113_START + 0] = 113;
    buf[MODEL113_START + 1] = MODEL113_LEN;

    float pac = 0.0f;
    float pdc = 0.0f;
    float energyWh = 0.0f;
    float tempSum = 0.0f;
    uint8_t tempCount = 0;

    float vacL1 = 0.0f, vacL2 = 0.0f, vacL3 = 0.0f;
    float iacL1 = 0.0f, iacL2 = 0.0f, iacL3 = 0.0f;
    float eWhL1 = 0.0f, eWhL2 = 0.0f, eWhL3 = 0.0f;
    bool anyReachable = false;

    for (const auto& e : entries) {
        auto inv = e.inverter;
        if (!inv) continue;
        auto stats = inv->Statistics();
        bool reachable = inv->isReachable();
        if (reachable) anyReachable = true;

        float invPac = stats->getChannelFieldValue(TYPE_AC, CH0, FLD_PAC);
        pac += invPac;
        float invEnergyWh = stats->getChannelFieldValue(TYPE_INV, CH0, FLD_YT) * 1000.0f;
        energyWh += invEnergyWh;
        float invTemp = stats->getChannelFieldValue(TYPE_INV, CH0, FLD_T);
        if (!std::isnan(invTemp)) {
            tempSum += invTemp;
            tempCount++;
        }
        auto dcCh = stats->getChannelsByType(TYPE_DC);
        if (!dcCh.empty()) {
            pdc += stats->getChannelFieldValue(TYPE_DC, dcCh.front(), FLD_PDC);
        }
        float uac = stats->getChannelFieldValue(TYPE_AC, CH0, FLD_UAC);
        float iac = stats->getChannelFieldValue(TYPE_AC, CH0, FLD_IAC);

        if (e.phase == 4) {
            // 3-phase: split evenly across legs, approximate per-leg current/energy
            float splitPac = invPac / 3.0f;
            float vacSafe = (uac > 1.0f) ? uac : 230.0f;
            float iSplit = splitPac / vacSafe;
            float splitE = invEnergyWh / 3.0f;
            vacL1 += uac; vacL2 += uac; vacL3 += uac;
            iacL1 += iSplit; iacL2 += iSplit; iacL3 += iSplit;
            eWhL1 += splitE; eWhL2 += splitE; eWhL3 += splitE;
        } else {
            switch (e.phase) {
            case 2:
                vacL2 += uac; iacL2 += iac; eWhL2 += invEnergyWh; break;
            case 3:
                vacL3 += uac; iacL3 += iac; eWhL3 += invEnergyWh; break;
            default:
                vacL1 += uac; iacL1 += iac; eWhL1 += invEnergyWh; break;
            }
        }
    }

    setFloat(buf, MODEL113_START + 22, pac);
    setFloat(buf, MODEL113_START + 32, energyWh);
    setFloat(buf, MODEL113_START + 38, pdc);
    setFloat(buf, MODEL113_START + 2, iacL1);
    setFloat(buf, MODEL113_START + 4, iacL2);
    setFloat(buf, MODEL113_START + 6, iacL3);
    setFloat(buf, MODEL113_START + 16, vacL1);
    setFloat(buf, MODEL113_START + 18, vacL2);
    setFloat(buf, MODEL113_START + 20, vacL3);
    // Per-phase energy (Wh) mapped into available temp/PF slots for lack of dedicated fields
    // Keep temp at 42; place per-phase energy in unused PF/Q slots to avoid clobbering temp
    setFloat(buf, MODEL113_START + 44, eWhL1);
    setFloat(buf, MODEL113_START + 46, eWhL2);
    setFloat(buf, MODEL113_START + 48, eWhL3);
    buf[MODEL113_START + 48] = anyReachable ? 4 : 2;
    buf[MODEL113_START + 50] = anyReachable ? 0 : 1;
    buf[MODEL113_START + 51] = 0;
}

static void fillModel123(std::vector<uint16_t>& buf, const SunSpecLimitState& state)
{
    buf[MODEL123_START + 0] = 123;
    buf[MODEL123_START + 1] = MODEL123_LEN;

    int16_t sf = -2;
    int16_t pctScaled = static_cast<int16_t>(std::round(state.lastLimitPct * 100.0f));
    buf[MODEL123_START + 5] = static_cast<uint16_t>(pctScaled);
    buf[MODEL123_START + 7] = 0;
    buf[MODEL123_START + 9] = state.enabled ? 1 : 0;
    buf[MODEL123_START + 23] = static_cast<uint16_t>(sf);
}

static void fillEndModel(std::vector<uint16_t>& buf)
{
    buf[MODEL_END_START + 0] = 0xFFFF;
    buf[MODEL_END_START + 1] = 0;
}

static void applyLimitAggregate(const std::vector<SunSpecEntry>& entries, SunSpecLimitState& state, int16_t sf, uint16_t pctScaled)
{
    float pct = static_cast<float>(pctScaled) / 100.0f;
    pct = std::max(0.0f, std::min(100.0f, pct));
    state.lastLimitPct = pct;
    state.enabled = true;
    for (const auto& e : entries) {
        if (!e.inverter || !e.inverter->getEnableCommands()) continue;
        e.inverter->sendActivePowerControlRequest(pct, PowerLimitControlType::RelativNonPersistent);
    }
}

static ModbusMessage buildError(ModbusMessage request, Modbus::Error err)
{
    ModbusMessage response;
    response.setError(request.getServerID(), request.getFunctionCode(), err);
    return response;
}

static ModbusMessage handleAggregate(ModbusMessage request, SunSpecAggregateCtx& ctx)
{
    uint8_t fc = request.getFunctionCode();
    uint16_t addr = 0;
    uint16_t words = 0;

    if (fc == READ_HOLD_REGISTER || fc == WRITE_MULT_REGISTERS) {
        request.get(2, addr);
        if (addr < SUNSPEC_START) addr = static_cast<uint16_t>(addr + SUNSPEC_START);
    }

    if (fc == READ_HOLD_REGISTER) {
        request.get(4, words);
        uint16_t reg = addr - SUNSPEC_START;
        size_t maxReg = reg + words;
        std::vector<uint16_t> buf(std::max<size_t>(MODEL_END_START + 2, maxReg), 0);

        const CONFIG_T& config = Configuration.get();
        fillHeader(buf);
        fillModel1(buf, config, ctx.unitId);
        fillModel12(buf);
        fillModel113Aggregate(buf, ctx.entries);
        fillModel123(buf, ctx.limitState);
        fillEndModel(buf);

        ModbusMessage response(words * 2 + 6);
        response.add(request.getServerID(), request.getFunctionCode(), static_cast<uint8_t>(words * 2));
        for (uint16_t r = reg; r < reg + words; r++) response.add(buf[r]);
        return response;
    }

    if (fc == WRITE_MULT_REGISTERS) {
        request.get(4, words);
        uint8_t byteCount = 0; request.get(6, byteCount);
        if (byteCount != words * 2) return buildError(request, ILLEGAL_DATA_VALUE);
        uint16_t reg = addr - SUNSPEC_START;
        if (reg < MODEL123_START + 5 || reg > MODEL123_START + 9) return buildError(request, ILLEGAL_DATA_ADDRESS);

        std::vector<uint16_t> vals(words, 0);
        for (uint16_t i = 0; i < words; i++) request.get(7 + 2 * i, vals[i]);
        uint16_t pctScaled = 0;
        for (uint16_t i = 0; i < words; i++) {
            uint16_t targetReg = reg + i;
            if (targetReg == MODEL123_START + 5) pctScaled = vals[i];
        }
        applyLimitAggregate(ctx.entries, ctx.limitState, -2, pctScaled);

        ModbusMessage response;
        response.add(request.getServerID(), request.getFunctionCode());
        response.add(addr);
        response.add(words);
        return response;
    }

    return buildError(request, ILLEGAL_FUNCTION);
}

SunSpecServer::SunSpecServer() = default;

void SunSpecServer::clear()
{
    _aggregate.reset();
}

void SunSpecServer::registerUnits(ModbusServerTCPasync& server, const std::vector<SunSpecEntry>& entries, uint8_t aggregateUnitId)
{
    clear();
    _aggregate = std::make_unique<SunSpecAggregateCtx>();
    _aggregate->unitId = aggregateUnitId;
    _aggregate->entries = entries;

    server.registerWorker(aggregateUnitId, READ_HOLD_REGISTER, [this](ModbusMessage request) {
        return handleAggregate(request, *_aggregate);
    });
    server.registerWorker(aggregateUnitId, WRITE_MULT_REGISTERS, [this](ModbusMessage request) {
        return handleAggregate(request, *_aggregate);
    });
}
