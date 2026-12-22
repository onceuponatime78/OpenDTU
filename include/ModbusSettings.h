// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include <TaskSchedulerDeclarations.h>
#include <cstdint>
#include <vector>

class ModbusSettingsClass {
public:
    ModbusSettingsClass();
    void init(Scheduler& scheduler);

    void performConfig();

private:
    void startTCP();

    void stopTCP();

    Task _controlLoopTask;

    // Unit IDs the workers are registered for
    std::vector<uint8_t> _registeredIds;
};

extern ModbusSettingsClass ModbusSettings;
