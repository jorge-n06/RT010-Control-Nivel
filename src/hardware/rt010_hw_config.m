function hw_cfg = rt010_hw_config()
% RT010_HW_CONFIG Configuracion de hardware y calibracion GUNT RT 010 (LabJack U12).
%   hw_cfg = rt010_hw_config()
%
%   Carga automaticamente config/rt010_hw_calibration.mat si el usuario ya
%   ejecuto run_rt010_calibracion.m; de lo contrario entrega los valores
%   nominales por defecto y marca is_calibrated = false.

hw_dir = fileparts(mfilename('fullpath'));
root_dir = fileparts(fileparts(hw_dir));

hw_cfg = struct();
hw_cfg.dll_dir = 'C:\Program Files (x86)\GUNT\RT0X0\data';
hw_cfg.bridge_exe = fullfile(hw_dir, 'u12_bridge', 'u12_bridge.exe');
hw_cfg.cal_file = fullfile(root_dir, 'config', 'rt010_hw_calibration.mat');
hw_cfg.is_calibrated = false;

% Mapeo nominal LabJack U12 <-> GUNT RT 010 (confirmar con run_rt010_calibracion)
hw_cfg.ai_level_ch = 0;            % Canal analogico de entrada del sensor de nivel (AI0)
hw_cfg.ai_gain = 0;                % Ganancia 0 = +/-10 V single-ended
hw_cfg.ao_pump_ch = 0;             % Canal de salida analogica bomba (AO0: 0-5 V <-> 0-100%)
hw_cfg.ao_valve_ch = 1;            % Canal de salida analogica valvula Z (AO1: 0-5 V <-> 0-100%)

% Calibracion lineal por defecto: y_cm = slope * V + offset
% (0-5 V <-> 0-30 cm por defecto; reemplazar ejecutando run_rt010_calibracion)
hw_cfg.level_v_to_cm_slope = 6.0;  % [cm/V]
hw_cfg.level_v_to_cm_offset = 0.0; % [cm]
hw_cfg.pump_start_pct = 35.0;      % Umbral experimental de arranque de bomba [%]
hw_cfg.valve_open_pct = 10.0;      % Umbral experimental de apertura de valvula [%]
hw_cfg.pump_v_per_pct = 0.05;      % Pendiente DAC nominal bomba [V/%]
hw_cfg.pump_offset_v = 0.0;        % Offset DAC nominal bomba [V]
hw_cfg.valve_v_per_pct = 0.05;     % Pendiente DAC nominal valvula [V/%]
hw_cfg.valve_offset_v = 0.0;       % Offset DAC nominal valvula [V]
hw_cfg.eq_points = [];             % Puntos de equilibrio medidos [h_cm, u_pct, z_pct, dydt]

% Seguridad y temporizacion
hw_cfg.ao_min_v = 0.0;             % Limite fisico inferior DAC [V]
hw_cfg.ao_max_v = 5.0;             % Limite fisico superior DAC [V]
hw_cfg.H_safe_max_cm = 24.0;       % Techo de proteccion por software contra desbordamiento [cm]
hw_cfg.watchdog_ms = 5000;         % Apagado automatico de bomba si cesa comunicacion [ms]
hw_cfg.Ts = 0.2;                   % Periodo de muestreo nominal [s]

if isfile(hw_cfg.cal_file)
    loaded = load(hw_cfg.cal_file, 'cal');
    if isfield(loaded, 'cal')
        c = loaded.cal;
        if isfield(c, 'ai_level_ch'),          hw_cfg.ai_level_ch = c.ai_level_ch; end
        if isfield(c, 'ao_pump_ch'),           hw_cfg.ao_pump_ch = c.ao_pump_ch; end
        if isfield(c, 'ao_valve_ch'),          hw_cfg.ao_valve_ch = c.ao_valve_ch; end
        if isfield(c, 'level_v_to_cm_slope'),  hw_cfg.level_v_to_cm_slope = c.level_v_to_cm_slope; end
        if isfield(c, 'level_v_to_cm_offset'), hw_cfg.level_v_to_cm_offset = c.level_v_to_cm_offset; end
        if isfield(c, 'pump_start_pct'),       hw_cfg.pump_start_pct = c.pump_start_pct; end
        if isfield(c, 'valve_open_pct'),       hw_cfg.valve_open_pct = c.valve_open_pct; end
        if isfield(c, 'pump_v_per_pct'),       hw_cfg.pump_v_per_pct = c.pump_v_per_pct; end
        if isfield(c, 'pump_offset_v'),        hw_cfg.pump_offset_v = c.pump_offset_v; end
        if isfield(c, 'valve_v_per_pct'),      hw_cfg.valve_v_per_pct = c.valve_v_per_pct; end
        if isfield(c, 'valve_offset_v'),       hw_cfg.valve_offset_v = c.valve_offset_v; end
        if isfield(c, 'eq_points'),            hw_cfg.eq_points = c.eq_points; end
        if isfield(c, 'calibration_date'),     hw_cfg.calibration_date = c.calibration_date; end
        hw_cfg.is_calibrated = true;
    end
end
end
