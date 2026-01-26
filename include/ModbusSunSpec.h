// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include <memory>
#include <vector>
#include <cstdint>

#include <ModbusMessage.h>
#include <ModbusServerTCPasync.h>

class InverterAbstract;

struct SunSpecLimitState {
    float lastLimitPct = 100.0f; // percent
    bool enabled = false;
};

ModbusMessage SunSpecHandleRequest(ModbusMessage request, std::shared_ptr<InverterAbstract> inverter, SunSpecLimitState& limitState);

struct SunSpecEntry {
    std::shared_ptr<InverterAbstract> inverter;
    uint8_t phase = 1; // 1=L1, 2=L2, 3=L3
    float maxPower = 0.0f;
};

struct SunSpecAggregateCtx {
    uint8_t unitId;
    std::vector<SunSpecEntry> entries;
    SunSpecLimitState limitState;
};

struct SunSpecWorkerCtx {
    uint8_t unitId;
    std::shared_ptr<InverterAbstract> inverter;
    SunSpecLimitState limitState;
};

class SunSpecServer {
public:
    SunSpecServer();
    void clear();
    void registerUnits(ModbusServerTCPasync& server, const std::vector<SunSpecEntry>& entries, uint8_t aggregateUnitId);

private:
    std::unique_ptr<SunSpecAggregateCtx> _aggregate;
    std::vector<std::unique_ptr<SunSpecWorkerCtx>> _workers;
};
