// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Modbus API endpoints
 */

#include "WebApi_modbus.h"

#include "Configuration.h"
#include "ModbusSettings.h"
#include "NetworkSettings.h"
#include "WebApi.h"
#include "WebApi_errors.h"
#include "helper.h"
#include <AsyncJson.h>

void WebApiModbusClass::init(AsyncWebServer& server, Scheduler&)
{
    using std::placeholders::_1;

    server.on("/api/modbus/status", HTTP_GET, std::bind(&WebApiModbusClass::onModbusStatus, this, _1));
    server.on("/api/modbus/config", HTTP_GET, std::bind(&WebApiModbusClass::onModbusConfigGet, this, _1));
    server.on("/api/modbus/config", HTTP_POST, std::bind(&WebApiModbusClass::onModbusConfigPost, this, _1));
}

void WebApiModbusClass::onModbusStatus(AsyncWebServerRequest* request)
{
    if (!WebApi.checkCredentialsReadonly(request)) {
        return;
    }

    AsyncJsonResponse* response = new AsyncJsonResponse();
    auto& root = response->getRoot();
    const CONFIG_T& config = Configuration.get();

    root["modbus_tcp_enabled"] = config.Modbus.Enabled;
    root["modbus_hostname"] = NetworkSettings.getHostname();
    root["modbus_ip"] = NetworkSettings.localIP().toString();
    root["modbus_port"] = config.Modbus.Port;
    root["modbus_clients"] = config.Modbus.Clients;
    root["modbus_unitid_base"] = config.Modbus.UnitIdBase;

    WebApi.sendJsonResponse(request, response, __FUNCTION__, __LINE__);
}

void WebApiModbusClass::onModbusConfigGet(AsyncWebServerRequest* request)
{
    if (!WebApi.checkCredentials(request)) {
        return;
    }

    AsyncJsonResponse* response = new AsyncJsonResponse();
    auto& root = response->getRoot();
    const CONFIG_T& config = Configuration.get();

    root["modbus_tcp_enabled"] = config.Modbus.Enabled;
    root["modbus_port"] = config.Modbus.Port;
    root["modbus_clients"] = config.Modbus.Clients;
    root["modbus_unitid_base"] = config.Modbus.UnitIdBase;

    WebApi.sendJsonResponse(request, response, __FUNCTION__, __LINE__);
}

void WebApiModbusClass::onModbusConfigPost(AsyncWebServerRequest* request)
{
    if (!WebApi.checkCredentials(request)) {
        return;
    }

    AsyncJsonResponse* response = new AsyncJsonResponse();
    JsonDocument root;

    // Accept either form-data field "data" or raw JSON body (plain)
    String payload;
    if (request->hasParam("data", true)) {
        payload = request->getParam("data", true)->value();
    } else {
        payload = request->arg("plain");
    }

    if (payload.isEmpty()) {
        auto& retMsg = response->getRoot();
        retMsg["message"] = "No values found!";
        retMsg["code"] = WebApiError::GenericNoValueFound;
        WebApi.sendJsonResponse(request, response, __FUNCTION__, __LINE__);
        return;
    }

    DeserializationError error = deserializeJson(root, payload);
    if (error) {
        auto& retMsg = response->getRoot();
        retMsg["message"] = "Failed to parse data!";
        retMsg["code"] = WebApiError::GenericParseError;
        WebApi.sendJsonResponse(request, response, __FUNCTION__, __LINE__);
        return;
    }

    auto& retMsg = response->getRoot();

    if (!root["modbus_tcp_enabled"].is<bool>() || !root["modbus_port"].is<uint32_t>() || !root["modbus_clients"].is<uint32_t>() || !root["modbus_unitid_base"].is<uint32_t>()) {
        retMsg["message"] = "Values are missing!";
        retMsg["code"] = WebApiError::GenericValueMissing;
        WebApi.sendJsonResponse(request, response, __FUNCTION__, __LINE__);
        return;
    }

    if (root["modbus_clients"].as<uint32_t>() > MODBUS_MAX_CLIENTS) {
        retMsg["message"] = "Too many clients";
        retMsg["code"] = WebApiError::GenericValueMissing;
        WebApi.sendJsonResponse(request, response, __FUNCTION__, __LINE__);
        return;
    }

    auto guard = Configuration.getWriteGuard();
    CONFIG_T& config = guard.getConfig();

    config.Modbus.Enabled = root["modbus_tcp_enabled"].as<bool>();
    config.Modbus.Port = root["modbus_port"].as<uint32_t>();
    config.Modbus.Clients = root["modbus_clients"].as<uint32_t>();
    config.Modbus.UnitIdBase = root["modbus_unitid_base"].as<uint32_t>();

    WebApi.writeConfig(retMsg);
    WebApi.sendJsonResponse(request, response, __FUNCTION__, __LINE__);

    ModbusSettings.performConfig();
}
