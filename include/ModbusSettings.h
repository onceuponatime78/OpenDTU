// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include <TaskSchedulerDeclarations.h>

class ModbusSettingsClass {
public:
    ModbusSettingsClass();
    void init(Scheduler& scheduler);

    void performConfig();

private:
    void startTCP();

    void stopTCP();

    Task _controlLoopTask;
};

extern ModbusSettingsClass ModbusSettings;
