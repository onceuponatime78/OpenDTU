// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2024..2026 Bobby Noelte
 */
#include <algorithm>
#include <iterator>
#include "WebApi_modbus.h"
#include "NetworkSettings.h"
#include "ModbusDtu.h"
#include "ModbusSettings.h"
#include "Configuration.h"
#include "WebApi.h"
#include "WebApi_errors.h"
#include "helper.h"
#include <AsyncJson.h>

void WebApiModbusClass::init(AsyncWebServer& server, Scheduler& scheduler)
{
    using std::placeholders::_1;

    server.on("/api/modbus/status", HTTP_GET, static_cast<ArRequestHandlerFunction>(std::bind(&WebApiModbusClass::onModbusStatus, this, _1)));
    server.on("/api/modbus/config", HTTP_GET, static_cast<ArRequestHandlerFunction>(std::bind(&WebApiModbusClass::onModbusAdminGet, this, _1)));
    server.on("/api/modbus/config", HTTP_POST, static_cast<ArRequestHandlerFunction>(std::bind(&WebApiModbusClass::onModbusAdminPost, this, _1)));
}

void WebApiModbusClass::onModbusStatus(AsyncWebServerRequest* request)
{
    if (!WebApi.checkCredentialsReadonly(request)) {
        return;
    }

    AsyncJsonResponse* response = new AsyncJsonResponse();
    auto& root = response->getRoot();
    const CONFIG_T& config = Configuration.get();

    root["modbus_tcp_enabled"] = config.Modbus.TCPEnabled;
    root["modbus_hostname"] = NetworkSettings.getHostname();
    root["modbus_ip"] = NetworkSettings.localIP().toString();
    root["modbus_port"] = config.Modbus.Port;
    root["modbus_clients"] = config.Modbus.Clients;
    root["modbus_id_dtupro"] = config.Modbus.IDDTUPro;
    root["modbus_id_total"] = config.Modbus.IDTotal;
    root["modbus_id_meter"] = config.Modbus.IDMeter;
    root["modbus_active_clients"] = ModbusTCPServer.activeClients();

    const OpenDTUTotalStatus_t total = OpenDTUTotalStatus();
    root["total_model"] = total.model;
    root["total_rated_power"] = total.ratedPower;
    root["total_energy_valid"] = total.energyValid;
    root["total_trackers"] = total.trackers;
    root["total_last_request"] = total.lastRequestSeconds;
    root["limit_allowed"] = config.Modbus.PowerLimitEnabled;
    root["limit_enabled"] = total.limitEnabled;
    root["limit_percent"] = total.limitPercent;
    root["limit_timeout"] = total.limitRevertSeconds;
    root["limit_last_write"] = total.limitLastWriteSeconds;

    WebApi.sendJsonResponse(request, response, __FUNCTION__, __LINE__);
}

void WebApiModbusClass::onModbusAdminGet(AsyncWebServerRequest* request)
{
    if (!WebApi.checkCredentials(request)) {
        return;
    }

    AsyncJsonResponse* response = new AsyncJsonResponse();
    auto& root = response->getRoot();
    const CONFIG_T& config = Configuration.get();

    root["modbus_tcp_enabled"] = config.Modbus.TCPEnabled;
    root["modbus_clients"] = config.Modbus.Clients;
    root["modbus_id_dtupro"] = config.Modbus.IDDTUPro;
    root["modbus_id_total"] = config.Modbus.IDTotal;
    root["modbus_id_meter"] = config.Modbus.IDMeter;
    root["modbus_power_limit_enabled"] = config.Modbus.PowerLimitEnabled;

    WebApi.sendJsonResponse(request, response, __FUNCTION__, __LINE__);
}

void WebApiModbusClass::onModbusAdminPost(AsyncWebServerRequest* request)
{
    if (!WebApi.checkCredentials(request)) {
        return;
    }

    AsyncJsonResponse* response = new AsyncJsonResponse();
    JsonDocument root;
    if (!WebApi.parseRequestData(request, response, root)) {
        return;
    }

    auto& retMsg = response->getRoot();

    if (!root["modbus_tcp_enabled"].is<bool>() ||
        !root["modbus_clients"].is<uint8_t>() ||
        !root["modbus_id_dtupro"].is<uint8_t>() ||
        !root["modbus_id_total"].is<uint8_t>() ||
        !root["modbus_id_meter"].is<uint8_t>() ||
        !root["modbus_power_limit_enabled"].is<bool>()) {
        retMsg["message"] = "Values are missing!";
        retMsg["code"] = WebApiError::GenericValueMissing;
        WebApi.sendJsonResponse(request, response, __FUNCTION__, __LINE__);
        return;
    }

    const uint8_t clients = root["modbus_clients"].as<uint8_t>();
    if (clients < 1 || clients > 4) {
        retMsg["message"] = "Number of clients must be between 1 and 4!";
        retMsg["code"] = WebApiError::ModbusClients;
        retMsg["param"]["min"] = 1;
        retMsg["param"]["max"] = 4;
        WebApi.sendJsonResponse(request, response, __FUNCTION__, __LINE__);
        return;
    }

    const uint8_t ids[] = {
        root["modbus_id_dtupro"].as<uint8_t>(),
        root["modbus_id_total"].as<uint8_t>(),
        root["modbus_id_meter"].as<uint8_t>(),
    };
    const bool idsInRange = std::all_of(std::begin(ids), std::end(ids), [](const uint8_t id) { return id >= 1 && id <= 247; });
    if (!idsInRange || ids[0] == ids[1] || ids[0] == ids[2] || ids[1] == ids[2]) {
        retMsg["message"] = "IDs must be different numbers between 1 and 247!";
        retMsg["code"] = WebApiError::ModbusUnitId;
        retMsg["param"]["min"] = 1;
        retMsg["param"]["max"] = 247;
        WebApi.sendJsonResponse(request, response, __FUNCTION__, __LINE__);
        return;
    }

    auto guard = Configuration.getWriteGuard();
    auto& config = guard.getConfig();

    if (root["modbus_tcp_enabled"].as<bool>()) {
        config.Modbus.Clients = root["modbus_clients"].as<uint32_t>();
        config.Modbus.IDDTUPro = root["modbus_id_dtupro"].as<uint32_t>();
        config.Modbus.IDTotal = root["modbus_id_total"].as<uint32_t>();
        config.Modbus.IDMeter = root["modbus_id_meter"].as<uint32_t>();
        config.Modbus.PowerLimitEnabled = root["modbus_power_limit_enabled"].as<bool>();
    }
    config.Modbus.TCPEnabled = root["modbus_tcp_enabled"].as<bool>();

    WebApi.writeConfig(retMsg);

    WebApi.sendJsonResponse(request, response, __FUNCTION__, __LINE__);

    ModbusSettings.performConfig();
}
