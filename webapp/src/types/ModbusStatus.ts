export interface ModbusStatus {
    modbus_tcp_enabled: boolean;
    modbus_hostname: string;
    modbus_port: number;
    modbus_clients: number;
    modbus_ip: string;
    modbus_id_dtupro: number;
    modbus_id_total: number;
    modbus_id_meter: number;
    modbus_active_clients: number;
    total_model: number;
    total_rated_power: number;
    total_energy_valid: boolean;
    total_trackers: number;
    total_last_request: number;
    limit_allowed: boolean;
    limit_enabled: boolean;
    limit_percent: number;
    limit_timeout: number;
    limit_last_write: number;
}
