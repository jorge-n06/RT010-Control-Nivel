classdef GuntRT010Calibrator < handle
% GUNTRT010CALIBRATOR Calibrador interactivo en tiempo real para GUNT RT 010.
%   app = GuntRT010Calibrator('Visible', 'on')
%
%   Permite probar en vivo y calibrar directamente contra el equipo fisico
%   (o en simulador seguro):
%     1. Bomba (AO0): umbral de arranque (% y V) y caudal dY/dt vs %
%     2. Valvula proporcional (AO1): umbral de apertura y drenaje -dY/dt vs %
%     3. Sensor de nivel (AI0): ajuste lineal h_cm = m*V + b frente a regla
%     4. Equilibrio real (h, U, Z) comparado frente al modelo de Fase 1

    properties (SetAccess = private)
        fig
        is_running logical = false
        target_mode char = 'Simulador Planta Identificada'
        Ts double = 0.2
        cfg struct
        hw_cfg struct
        sim_plant struct
        sweep_mode char = 'none'
        u_cmd double = 0.0
        z_cmd double = 0.0
        y_last double = 6.0
        v_last double = 1.429
        dydt_last double = 0.0
    end

    properties (Access = private)
        % Hardware, temporizador y tiempo
        hw = []
        loop_timer = []
        t_start_tic
        t_offset double = 0.0
        step_count double = 0

        % Estado de simulador interno
        sim_h_cm double = 6.0
        sim_q_in double = 0.0
        sim_u_hist double = []

        % Ventanas deslizantes para dY/dt y promedio de AI0
        win_t double = []
        win_y double = []
        win_v double = []

        % Monitor continuo (ultimos 120 s)
        log_t double = []
        log_y double = []
        log_u double = []
        log_z double = []

        % Borrador de calibracion y tablas de puntos medidos
        cal_draft struct
        pump_pts double = zeros(0, 4)   % [u_pct, v_ao0, dydt, y_cm]
        valve_pts double = zeros(0, 5)  % [z_pct, v_ao1, neg_dydt, y_cm, c_est]
        ai0_pts double = zeros(0, 3)    % [v_mean, h_cm, v_std]
        eq_pts double = zeros(0, 6)     % [y_cm, z_pct, u_real, u_mod, du_pct, dydt]

        % Estado de barrido automatico no bloqueante
        sw struct = struct()

        % Controles UI izquierda
        dd_target
        btn_start
        btn_stop
        lbl_status

        sld_u
        edt_u
        lbl_u_v
        sld_z
        edt_z
        lbl_z_v

        lbl_cal_summary
        btn_save_cal
        btn_restore_csv

        % KPIs superiores
        lbl_kpi_y
        lbl_kpi_v
        lbl_kpi_dydt
        lbl_kpi_u
        lbl_kpi_z

        % Pestanas y graficas/tablas
        tab_grp
        ax_pump
        h_pump_pts
        h_pump_thr
        tbl_pump
        btn_pump_sweep

        ax_valve
        h_valve_pts
        h_valve_thr
        tbl_valve
        btn_valve_sweep

        edt_ruler_h
        ax_ai0
        h_ai0_pts
        h_ai0_fit
        tbl_ai0

        ax_live
        h_live_y
        h_live_u
        h_live_z
        tbl_eq
    end

    methods
        function obj = GuntRT010Calibrator(varargin)
            p = inputParser;
            addParameter(p, 'Visible', 'on', @(s) ischar(s) || isstring(s));
            parse(p, varargin{:});

            obj.cfg = proyecto_config();
            obj.hw_cfg = rt010_hw_config();
            obj.Ts = obj.hw_cfg.Ts;

            ident_path = fullfile(obj.cfg.paths.results, 'fase1_identificacion.mat');
            if isfile(ident_path)
                ld = load(ident_path, 'res');
                obj.sim_plant = ld.res.plant_identified;
            else
                obj.sim_plant = obj.cfg.plant;
            end

            obj.initDraftFromConfig();
            obj.buildUI(char(p.Results.Visible));
            obj.resetSimulationState();
            obj.refreshSummary();
            obj.refreshAllTabs(true);
        end

        function delete(obj)
            obj.close();
        end

        function close(obj)
            obj.stop();
            if ~isempty(obj.fig) && isvalid(obj.fig)
                delete(obj.fig);
            end
        end

        %% === API Publica Programatica ===
        function setTargetMode(obj, target_str)
            target_str = char(target_str);
            valid_items = obj.dd_target.Items;
            assert(ismember(target_str, valid_items), 'Destino invalido: %s', target_str);
            if obj.is_running
                obj.stop();
            end
            obj.dd_target.Value = target_str;
            obj.target_mode = target_str;
            if strcmp(target_str, 'Simulador Planta Identificada')
                obj.resetSimulationState();
            else
                obj.win_t = [];
                obj.win_y = [];
                obj.win_v = [];
                obj.dydt_last = 0.0;
                obj.setPump(0.0);
                obj.setValve(0.0);
                obj.updateKPIs();
            end
        end

        function setPump(obj, u_pct)
            val = min(max(round(double(u_pct), 1), 0.0), 100.0);
            obj.u_cmd = val;
            if ~isempty(obj.sld_u) && isvalid(obj.sld_u), obj.sld_u.Value = val; end
            if ~isempty(obj.edt_u) && isvalid(obj.edt_u), obj.edt_u.Value = val; end
            if ~isempty(obj.lbl_u_v) && isvalid(obj.lbl_u_v)
                v = (val / 100.0) * obj.hw_cfg.ao_max_v;
                obj.lbl_u_v.Text = sprintf('V_AO0 = %.2f V', v);
            end
            if obj.is_running && ~isempty(obj.hw) && obj.hw.is_open
                obj.hw.writeActuators(obj.u_cmd, obj.z_cmd);
            end
            obj.updateKPIs();
        end

        function setValve(obj, z_pct)
            val = min(max(round(double(z_pct), 1), 0.0), 100.0);
            obj.z_cmd = val;
            if ~isempty(obj.sld_z) && isvalid(obj.sld_z), obj.sld_z.Value = val; end
            if ~isempty(obj.edt_z) && isvalid(obj.edt_z), obj.edt_z.Value = val; end
            if ~isempty(obj.lbl_z_v) && isvalid(obj.lbl_z_v)
                v = (val / 100.0) * obj.hw_cfg.ao_max_v;
                obj.lbl_z_v.Text = sprintf('V_AO1 = %.2f V', v);
            end
            if obj.is_running && ~isempty(obj.hw) && obj.hw.is_open
                obj.hw.writeActuators(obj.u_cmd, obj.z_cmd);
            end
            obj.updateKPIs();
        end

        function setSimLevelCm(obj, y_cm)
            assert(strcmp(obj.target_mode, 'Simulador Planta Identificada'), ...
                'GuntRT010Calibrator:OnlySim', 'setSimLevelCm solo aplica al Simulador.');
            p = obj.sim_plant;
            y_clamped = min(max(double(y_cm), p.y0_cm), p.H_max_cm + p.y0_cm);
            obj.sim_h_cm = max(y_clamped - p.y0_cm, 0.0);
            obj.sim_q_in = p.k_in * (max(obj.u_cmd - p.u_dead, 0.0) ^ p.gamma_u);
            obj.sim_u_hist = obj.u_cmd * ones(max(1, ceil(p.tau_delay / obj.Ts) + 2), 1);

            obj.win_t = [];
            obj.win_y = [];
            obj.win_v = [];
            obj.dydt_last = 0.0;
            obj.v_last = (y_clamped - obj.hw_cfg.level_v_to_cm_offset) / obj.hw_cfg.level_v_to_cm_slope;
            obj.y_last = obj.cal_draft.level_v_to_cm_slope * obj.v_last + obj.cal_draft.level_v_to_cm_offset;
            obj.updateKPIs();
        end

        function start(obj)
            if obj.is_running
                return;
            end
            obj.target_mode = obj.dd_target.Value;

            if strcmp(obj.target_mode, 'Planta Real (GUNT RT 010)')
                if GuntRT010Hardware.isRT0X0Running()
                    obj.setStatusBadge('BLOQUEADO: RT0X0 ABIERTO', [0.82, 0.18, 0.18]);
                    if ~isempty(obj.fig) && isvalid(obj.fig) && strcmp(obj.fig.Visible, 'on')
                        uialert(obj.fig, ...
                            'Cierre la aplicacion RT0X0.exe antes de usar el calibrador fisico desde MATLAB.', ...
                            'Conflicto de Puerto USB (RT0X0.exe)');
                    end
                    error('GuntRT010Calibrator:RT0X0Conflict', 'Cierre RT0X0.exe antes de conectar en vivo.');
                end
                obj.hw = GuntRT010Hardware('DemoMode', false, 'ReadOnly', false, 'HwConfig', obj.hw_cfg);
                [~, v0, ~] = obj.hw.readLevelCm();
                obj.v_last = v0;
                obj.y_last = obj.cal_draft.level_v_to_cm_slope * v0 + obj.cal_draft.level_v_to_cm_offset;
                obj.win_t = [];
                obj.win_y = [];
                obj.win_v = [];
                obj.dydt_last = 0.0;
                obj.hw.writeActuators(obj.u_cmd, obj.z_cmd);
            elseif strcmp(obj.target_mode, 'Demo LabJack (--demo)')
                obj.hw = GuntRT010Hardware('DemoMode', true, 'ReadOnly', false, 'HwConfig', obj.hw_cfg);
                [~, v0, ~] = obj.hw.readLevelCm();
                obj.v_last = v0;
                obj.y_last = obj.cal_draft.level_v_to_cm_slope * v0 + obj.cal_draft.level_v_to_cm_offset;
                obj.win_t = [];
                obj.win_y = [];
                obj.win_v = [];
                obj.dydt_last = 0.0;
                obj.hw.writeActuators(obj.u_cmd, obj.z_cmd);
            end

            if isempty(obj.log_t)
                obj.t_offset = 0.0;
            else
                obj.t_offset = obj.log_t(end) + obj.Ts;
            end
            obj.t_start_tic = tic;
            obj.is_running = true;

            obj.btn_start.Enable = 'off';
            obj.dd_target.Enable = 'off';
            if strcmp(obj.sweep_mode, 'none')
                obj.setStatusBadge('CONECTADO', [0.10, 0.58, 0.28]);
            end
            obj.updateKPIs();

            obj.loop_timer = timer( ...
                'ExecutionMode', 'fixedRate', ...
                'Period', obj.Ts, ...
                'BusyMode', 'drop', ...
                'Name', 'GuntRT010CalibratorTimer', ...
                'TimerFcn', @(~, ~) obj.onTimerTick());
            start(obj.loop_timer);
        end

        function stop(obj)
            obj.is_running = false;
            obj.sweep_mode = 'none';
            if ~isempty(obj.loop_timer)
                try
                    if isvalid(obj.loop_timer)
                        stop(obj.loop_timer);
                        delete(obj.loop_timer);
                    end
                catch
                end
                obj.loop_timer = [];
            end
            if ~isempty(obj.hw)
                try
                    obj.hw.safeStop();
                    obj.hw.close();
                catch
                end
                obj.hw = [];
            end
            obj.u_cmd = 0.0;
            obj.z_cmd = 0.0;
            if ~isempty(obj.sld_u) && isvalid(obj.sld_u), obj.sld_u.Value = 0.0; end
            if ~isempty(obj.edt_u) && isvalid(obj.edt_u), obj.edt_u.Value = 0.0; end
            if ~isempty(obj.sld_z) && isvalid(obj.sld_z), obj.sld_z.Value = 0.0; end
            if ~isempty(obj.edt_z) && isvalid(obj.edt_z), obj.edt_z.Value = 0.0; end
            if ~isempty(obj.lbl_u_v) && isvalid(obj.lbl_u_v), obj.lbl_u_v.Text = 'V_AO0 = 0.00 V'; end
            if ~isempty(obj.lbl_z_v) && isvalid(obj.lbl_z_v), obj.lbl_z_v.Text = 'V_AO1 = 0.00 V'; end
            if ~isempty(obj.fig) && isvalid(obj.fig)
                obj.btn_start.Enable = 'on';
                obj.dd_target.Enable = 'on';
                if ~contains(obj.lbl_status.Text, 'INTERLOCK') && ~contains(obj.lbl_status.Text, 'BLOQUEADO')
                    obj.setStatusBadge('DETENIDO (0 V)', [0.35, 0.38, 0.42]);
                end
            end
            obj.updateKPIs();
        end

        function stepOnce(obj)
            obj.executeStep();
        end

        function startPumpSweep(obj)
            if strcmp(obj.target_mode, 'Planta Real (GUNT RT 010)') && obj.y_last >= 19.5
                if ~isempty(obj.fig) && isvalid(obj.fig) && strcmp(obj.fig.Visible, 'on')
                    uialert(obj.fig, 'El nivel actual supera 19.5 cm. Drene un poco antes del barrido de bomba.', 'Nivel Alto');
                end
                return;
            end
            if ~isempty(obj.tab_grp) && isvalid(obj.tab_grp)
                obj.tab_grp.SelectedTab = obj.tab_grp.Children(1);
            end
            obj.pump_pts = zeros(0, 4);
            obj.sweep_mode = 'pump';
            obj.sw = struct( ...
                'levels', 0:5:65, ...
                'idx', 1, ...
                'tick_in_step', 0, ...
                'ticks_per_step', 12, ...
                'step_t', [], ...
                'step_y', [], ...
                'base_rate', NaN);
            obj.setValve(0.0);
            obj.setPump(obj.sw.levels(1));
            obj.setStatusBadge('BARRIDO BOMBA', [0.14, 0.44, 0.78]);
            obj.refreshPumpTab();
        end

        function startValveSweep(obj)
            if obj.y_last < 5.0
                if ~isempty(obj.fig) && isvalid(obj.fig) && strcmp(obj.fig.Visible, 'on')
                    uialert(obj.fig, ...
                        sprintf('Nivel insuficiente (%.2f cm). Llene el tanque al menos a 5.0 cm antes del barrido de valvula.', obj.y_last), ...
                        'Nivel Bajo');
                    return;
                else
                    error('GuntRT010Calibrator:LowLevelForValveSweep', ...
                        'Nivel %.2f cm insuficiente (< 5.0 cm) para barrido de valvula.', obj.y_last);
                end
            end
            if ~isempty(obj.tab_grp) && isvalid(obj.tab_grp)
                obj.tab_grp.SelectedTab = obj.tab_grp.Children(2);
            end
            obj.valve_pts = zeros(0, 5);
            obj.sweep_mode = 'valve';
            obj.sw = struct( ...
                'levels', 0:5:80, ...
                'idx', 1, ...
                'tick_in_step', 0, ...
                'ticks_per_step', 12, ...
                'step_t', [], ...
                'step_y', [], ...
                'base_rate', NaN);
            obj.setPump(0.0);
            obj.setValve(obj.sw.levels(1));
            obj.setStatusBadge('BARRIDO VALVULA', [0.14, 0.44, 0.78]);
            obj.refreshValveTab();
        end

        function markCurrentPumpStart(obj)
            obj.cal_draft.pump_start_pct = obj.u_cmd;
            obj.refreshPumpTab();
            obj.refreshSummary();
        end

        function markCurrentValveOpen(obj)
            obj.cal_draft.valve_open_pct = obj.z_cmd;
            obj.refreshValveTab();
            obj.refreshSummary();
        end

        function recordPumpPoint(obj)
            v_ao0 = (obj.u_cmd / 100.0) * obj.hw_cfg.ao_max_v;
            obj.appendOrReplacePumpPoint(obj.u_cmd, v_ao0, obj.dydt_last, obj.y_last);
            obj.autoUpdatePumpThreshold();
            obj.refreshPumpTab();
            obj.refreshSummary();
        end

        function recordValvePoint(obj)
            v_ao1 = (obj.z_cmd / 100.0) * obj.hw_cfg.ao_max_v;
            neg_rate = -obj.dydt_last;
            c_est = max(neg_rate, 0.0) / sqrt(max(obj.y_last, 0.5));
            obj.appendOrReplaceValvePoint(obj.z_cmd, v_ao1, neg_rate, obj.y_last, c_est);
            obj.autoUpdateValveThreshold();
            obj.refreshValveTab();
            obj.refreshSummary();
        end

        function captureSensorPoint(obj, h_cm)
            h_val = double(h_cm);
            if obj.is_running && ~isempty(obj.win_v)
                n_use = min(numel(obj.win_v), 10);
                vs = obj.win_v((end - n_use + 1):end);
                v_mean = mean(vs);
                v_std = std(vs);
            elseif strcmp(obj.target_mode, 'Planta Real (GUNT RT 010)') && ~isempty(obj.hw) && obj.hw.is_open
                vs = zeros(8, 1);
                for i = 1:8
                    [~, vi, ~] = obj.hw.readLevelCm();
                    vs(i) = vi;
                end
                v_mean = mean(vs);
                v_std = std(vs);
            elseif ~isempty(obj.win_v)
                vs = obj.win_v((max(1, end - 9)):end);
                v_mean = mean(vs);
                v_std = std(vs);
            else
                v_mean = obj.v_last;
                v_std = 0.0;
            end
            obj.ai0_pts(end + 1, :) = [v_mean, h_val, v_std];
            obj.refreshSensorTab();
        end

        function fit = fitSensorCalibration(obj)
            if size(obj.ai0_pts, 1) < 2
                if ~isempty(obj.fig) && isvalid(obj.fig) && strcmp(obj.fig.Visible, 'on')
                    uialert(obj.fig, 'Capture al menos 2 puntos de regla distintos antes de ajustar.', 'Puntos Insuficientes');
                end
                error('GuntRT010Calibrator:NeedMorePoints', 'Se requieren >= 2 puntos en Sensor AI0.');
            end
            V = obj.ai0_pts(:, 1);
            H = obj.ai0_pts(:, 2);
            if (max(V) - min(V)) < 0.05
                if ~isempty(obj.fig) && isvalid(obj.fig) && strcmp(obj.fig.Visible, 'on')
                    uialert(obj.fig, 'La variacion de voltaje es menor a 0.05 V. Capture niveles mas separados.', 'Delta V Pequeno');
                end
                error('GuntRT010Calibrator:SmallDeltaV', 'Delta V < 0.05 V.');
            end

            pp = polyfit(V, H, 1);
            H_pred = polyval(pp, V);
            res = H - H_pred;
            ss_tot = sum((H - mean(H)) .^ 2);
            if ss_tot > 1e-12
                r2 = 1.0 - sum(res .^ 2) / ss_tot;
            else
                r2 = 1.0;
            end
            rmse = sqrt(mean(res .^ 2));

            obj.cal_draft.level_v_to_cm_slope = pp(1);
            obj.cal_draft.level_v_to_cm_offset = pp(2);
            obj.cal_draft.ai0_r2 = r2;
            obj.cal_draft.ai0_rmse_cm = rmse;
            obj.cal_draft.ai0_max_err_cm = max(abs(res));
            obj.cal_draft.ai0_n_points = numel(V);

            % Reinterpretar y_last en vivo con la nueva recta
            obj.y_last = pp(1) * obj.v_last + pp(2);

            fit = struct('slope', pp(1), 'offset', pp(2), 'r2', r2, 'rmse_cm', rmse);
            obj.refreshSensorTab();
            obj.refreshSummary();
            obj.updateKPIs();
        end

        function recordEquilibriumPoint(obj)
            u_mod = rt010_equilibrium_u(obj.y_last, obj.z_cmd, obj.sim_plant);
            du = obj.u_cmd - u_mod;
            row = [obj.y_last, obj.z_cmd, obj.u_cmd, u_mod, du, obj.dydt_last];
            obj.eq_pts(end + 1, :) = row;
            obj.cal_draft.eq_points = obj.eq_pts;
            obj.refreshEquilibriumTab();
            obj.refreshSummary();
        end

        function out = saveCalibration(obj, custom_mat_path)
            is_official = (nargin < 2 || isempty(custom_mat_path));
            if is_official
                mat_path = obj.hw_cfg.cal_file;
            else
                mat_path = char(custom_mat_path);
                d = fileparts(mat_path);
                if ~isempty(d) && ~isfolder(d), mkdir(d); end
            end

            cal = obj.cal_draft;
            cal.ai_level_ch = obj.hw_cfg.ai_level_ch;
            cal.ao_pump_ch = obj.hw_cfg.ao_pump_ch;
            cal.ao_valve_ch = obj.hw_cfg.ao_valve_ch;
            cal.pump_points = obj.pump_pts;
            cal.valve_points = obj.valve_pts;
            cal.ai0_points = obj.ai0_pts;
            cal.eq_points = obj.eq_pts;
            cal.calibration_date = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));

            save(mat_path, 'cal');

            out = struct('mat_path', mat_path, 'csv_path', '', 'fig_path', '', 'cal', cal);

            if is_official
                if ~isfolder(obj.cfg.paths.raw_gunt), mkdir(obj.cfg.paths.raw_gunt); end
                stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
                csv_path = fullfile(obj.cfg.paths.raw_gunt, sprintf('calibracion_sesion_%s.csv', stamp));
                local_export_cal_csv(csv_path, cal, obj.pump_pts, obj.valve_pts, obj.ai0_pts, obj.eq_pts);
                out.csv_path = csv_path;

                if ~isfolder(obj.cfg.paths.figures), mkdir(obj.cfg.paths.figures); end
                fig_path = fullfile(obj.cfg.paths.figures, 'hw_calibracion_interactiva.png');
                local_export_cal_figure(fig_path, cal, obj.pump_pts, obj.valve_pts, obj.ai0_pts);
                out.fig_path = fig_path;
            end
        end

        function d = getCalibrationDraft(obj)
            d = obj.cal_draft;
        end

        function tbls = getTables(obj)
            tbls = struct( ...
                'pump', obj.pump_pts, ...
                'valve', obj.valve_pts, ...
                'ai0', obj.ai0_pts, ...
                'eq', obj.eq_pts);
        end
    end

    %% === Logica Interna, Barridos y UI ===
    methods (Access = private)
        function initDraftFromConfig(obj)
            obj.cal_draft = struct( ...
                'ai_level_ch', obj.hw_cfg.ai_level_ch, ...
                'ao_pump_ch', obj.hw_cfg.ao_pump_ch, ...
                'ao_valve_ch', obj.hw_cfg.ao_valve_ch, ...
                'level_v_to_cm_slope', obj.hw_cfg.level_v_to_cm_slope, ...
                'level_v_to_cm_offset', obj.hw_cfg.level_v_to_cm_offset, ...
                'pump_start_pct', obj.hw_cfg.pump_start_pct, ...
                'valve_open_pct', obj.hw_cfg.valve_open_pct, ...
                'pump_v_per_pct', obj.hw_cfg.pump_v_per_pct, ...
                'pump_offset_v', obj.hw_cfg.pump_offset_v, ...
                'valve_v_per_pct', obj.hw_cfg.valve_v_per_pct, ...
                'valve_offset_v', obj.hw_cfg.valve_offset_v, ...
                'eq_points', obj.hw_cfg.eq_points);
            if ~isempty(obj.hw_cfg.eq_points) && size(obj.hw_cfg.eq_points, 2) == 6
                obj.eq_pts = obj.hw_cfg.eq_points;
            end
        end

        function resetSimulationState(obj)
            p = obj.sim_plant;
            y0 = 6.0;
            obj.u_cmd = 0.0;
            obj.z_cmd = 0.0;
            obj.sim_h_cm = max(y0 - p.y0_cm, 0.0);
            obj.sim_q_in = 0.0;
            obj.sim_u_hist = zeros(max(1, ceil(p.tau_delay / obj.Ts) + 2), 1);

            obj.win_t = [];
            obj.win_y = [];
            obj.win_v = [];
            obj.dydt_last = 0.0;
            obj.v_last = (y0 - obj.hw_cfg.level_v_to_cm_offset) / obj.hw_cfg.level_v_to_cm_slope;
            obj.y_last = obj.cal_draft.level_v_to_cm_slope * obj.v_last + obj.cal_draft.level_v_to_cm_offset;

            if ~isempty(obj.sld_u) && isvalid(obj.sld_u), obj.sld_u.Value = 0.0; end
            if ~isempty(obj.edt_u) && isvalid(obj.edt_u), obj.edt_u.Value = 0.0; end
            if ~isempty(obj.sld_z) && isvalid(obj.sld_z), obj.sld_z.Value = 0.0; end
            if ~isempty(obj.edt_z) && isvalid(obj.edt_z), obj.edt_z.Value = 0.0; end
            if ~isempty(obj.lbl_u_v) && isvalid(obj.lbl_u_v), obj.lbl_u_v.Text = 'V_AO0 = 0.00 V'; end
            if ~isempty(obj.lbl_z_v) && isvalid(obj.lbl_z_v), obj.lbl_z_v.Text = 'V_AO1 = 0.00 V'; end
            obj.updateKPIs();
        end

        function onTimerTick(obj)
            if ~obj.is_running || isempty(obj.fig) || ~isvalid(obj.fig)
                return;
            end
            try
                obj.executeStep();
            catch ME
                obj.stop();
                obj.setStatusBadge('ERROR EN LAZO', [0.80, 0.15, 0.15]);
                warning('GuntRT010Calibrator:TimerError', '%s', ME.message);
            end
        end

        function executeStep(obj)
            if obj.is_running && ~isempty(obj.t_start_tic)
                t_now = obj.t_offset + toc(obj.t_start_tic);
            else
                t_now = obj.step_count * obj.Ts;
            end
            obj.step_count = obj.step_count + 1;

            % 1. Leer nivel actual (fisico o simulado)
            use_hw = ~strcmp(obj.dd_target.Value, 'Simulador Planta Identificada');
            if use_hw
                if isempty(obj.hw) || ~obj.hw.is_open
                    error('GuntRT010Calibrator:HWClosed', 'Conexion de hardware no abierta.');
                end
                [~, vk, ~] = obj.hw.readLevelCm();
                yk = obj.cal_draft.level_v_to_cm_slope * vk + obj.cal_draft.level_v_to_cm_offset;
            else
                y_phys = obj.sim_h_cm + obj.sim_plant.y0_cm;
                vk = (y_phys - obj.hw_cfg.level_v_to_cm_offset) / obj.hw_cfg.level_v_to_cm_slope;
                yk = obj.cal_draft.level_v_to_cm_slope * vk + obj.cal_draft.level_v_to_cm_offset;
            end

            % 2. Proteccion por nivel alto en planta real
            if strcmp(obj.dd_target.Value, 'Planta Real (GUNT RT 010)') && yk >= obj.hw_cfg.H_safe_max_cm
                if ~isempty(obj.hw)
                    obj.hw.writeActuators(0.0, 100.0);
                end
                obj.y_last = yk;
                obj.v_last = vk;
                obj.setStatusBadge('INTERLOCK NIVEL ALTO', [0.85, 0.12, 0.12]);
                obj.stop();
                return;
            end

            % 3. Actualizar ventana deslizante y velocidad dY/dt
            obj.y_last = yk;
            obj.v_last = vk;
            obj.win_t(end + 1) = t_now;
            obj.win_y(end + 1) = yk;
            obj.win_v(end + 1) = vk;
            if numel(obj.win_t) > 12
                obj.win_t = obj.win_t(end - 11 : end);
                obj.win_y = obj.win_y(end - 11 : end);
                obj.win_v = obj.win_v(end - 11 : end);
            end
            n_slope = min(numel(obj.win_t), 6);
            if n_slope >= 2
                obj.dydt_last = local_slope_ls(obj.win_t(end - n_slope + 1 : end), obj.win_y(end - n_slope + 1 : end));
            else
                obj.dydt_last = 0.0;
            end

            % 4. Avanzar barrido automatico si esta activo
            if strcmp(obj.sweep_mode, 'pump')
                obj.stepPumpSweep(t_now, yk);
            elseif strcmp(obj.sweep_mode, 'valve')
                obj.stepValveSweep(t_now, yk);
            end

            % 5. Aplicar actuacion y avanzar planta (real o simulada)
            if use_hw
                obj.hw.writeActuators(obj.u_cmd, obj.z_cmd);
            else
                obj.advanceSimulator(obj.u_cmd, obj.z_cmd);
            end

            % 6. Registrar monitor y actualizar UI
            obj.log_t(end + 1, 1) = t_now;
            obj.log_y(end + 1, 1) = yk;
            obj.log_u(end + 1, 1) = obj.u_cmd;
            obj.log_z(end + 1, 1) = obj.z_cmd;
            if numel(obj.log_t) > 900
                obj.log_t = obj.log_t(end - 899 : end);
                obj.log_y = obj.log_y(end - 899 : end);
                obj.log_u = obj.log_u(end - 899 : end);
                obj.log_z = obj.log_z(end - 899 : end);
            end

            obj.updateKPIs();
            obj.updateLiveMonitorPlot(false);
        end

        function stepPumpSweep(obj, t_now, yk)
            if yk >= 19.5
                obj.finishSweep('Nivel >= 19.5 cm (tope seguro)');
                return;
            end
            obj.sw.tick_in_step = obj.sw.tick_in_step + 1;
            obj.sw.step_t(end + 1) = t_now;
            obj.sw.step_y(end + 1) = yk;

            if obj.sw.tick_in_step >= obj.sw.ticks_per_step
                u_val = obj.sw.levels(obj.sw.idx);
                v_ao0 = (u_val / 100.0) * obj.hw_cfg.ao_max_v;
                % Usar segunda mitad del escalon (evita retardo inicial tau_delay)
                n_h = numel(obj.sw.step_t);
                i0 = max(1, ceil(n_h * 0.4));
                rate = local_slope_ls(obj.sw.step_t(i0:end), obj.sw.step_y(i0:end));
                obj.appendOrReplacePumpPoint(u_val, v_ao0, rate, yk);
                if obj.sw.idx == 1
                    obj.sw.base_rate = rate;
                end
                obj.autoUpdatePumpThreshold();
                obj.refreshPumpTab();
                obj.refreshSummary();

                if obj.sw.idx >= numel(obj.sw.levels)
                    obj.finishSweep('Completado');
                    return;
                end
                obj.sw.idx = obj.sw.idx + 1;
                obj.sw.tick_in_step = 0;
                obj.sw.step_t = [];
                obj.sw.step_y = [];
                obj.setPump(obj.sw.levels(obj.sw.idx));
            end
        end

        function stepValveSweep(obj, t_now, yk)
            if yk <= 1.5
                obj.finishSweep('Nivel <= 1.5 cm (vacio)');
                return;
            end
            obj.sw.tick_in_step = obj.sw.tick_in_step + 1;
            obj.sw.step_t(end + 1) = t_now;
            obj.sw.step_y(end + 1) = yk;

            if obj.sw.tick_in_step >= obj.sw.ticks_per_step
                z_val = obj.sw.levels(obj.sw.idx);
                v_ao1 = (z_val / 100.0) * obj.hw_cfg.ao_max_v;
                n_h = numel(obj.sw.step_t);
                i0 = max(1, ceil(n_h * 0.4));
                neg_rate = -local_slope_ls(obj.sw.step_t(i0:end), obj.sw.step_y(i0:end));
                c_est = max(neg_rate, 0.0) / sqrt(max(yk, 0.5));
                obj.appendOrReplaceValvePoint(z_val, v_ao1, neg_rate, yk, c_est);
                if obj.sw.idx == 1
                    obj.sw.base_rate = neg_rate;
                end
                obj.autoUpdateValveThreshold();
                obj.refreshValveTab();
                obj.refreshSummary();

                if obj.sw.idx >= numel(obj.sw.levels)
                    obj.finishSweep('Completado');
                    return;
                end
                obj.sw.idx = obj.sw.idx + 1;
                obj.sw.tick_in_step = 0;
                obj.sw.step_t = [];
                obj.sw.step_y = [];
                obj.setValve(obj.sw.levels(obj.sw.idx));
            end
        end

        function finishSweep(obj, ~)
            obj.sweep_mode = 'none';
            obj.setPump(0.0);
            obj.setValve(0.0);
            if obj.is_running
                obj.setStatusBadge('CONECTADO', [0.10, 0.58, 0.28]);
            else
                obj.setStatusBadge('DETENIDO (0 V)', [0.35, 0.38, 0.42]);
            end
        end

        function autoUpdatePumpThreshold(obj)
            if isempty(obj.pump_pts), return; end
            pts = obj.pump_pts;
            idx0 = find(abs(pts(:, 1)) < 1e-6, 1, 'first');
            if ~isempty(idx0)
                thr = max(0.03, pts(idx0, 3) + 0.03);
            else
                thr = 0.03;
            end
            hit = find(pts(:, 1) > 0.5 & pts(:, 3) >= thr, 1, 'first');
            if ~isempty(hit)
                obj.cal_draft.pump_start_pct = pts(hit, 1);
            end
        end

        function autoUpdateValveThreshold(obj)
            if isempty(obj.valve_pts), return; end
            pts = obj.valve_pts;
            idx0 = find(abs(pts(:, 1)) < 1e-6, 1, 'first');
            if ~isempty(idx0)
                thr = max(0.03, pts(idx0, 3) + 0.025);
            else
                thr = 0.03;
            end
            hit = find(pts(:, 1) > 0.5 & pts(:, 3) >= thr, 1, 'first');
            if ~isempty(hit)
                obj.cal_draft.valve_open_pct = pts(hit, 1);
            end
        end

        function appendOrReplacePumpPoint(obj, u_pct, v_ao0, dydt, y_cm)
            if ~isempty(obj.pump_pts)
                idx = find(abs(obj.pump_pts(:, 1) - u_pct) < 0.05, 1, 'first');
                if ~isempty(idx)
                    obj.pump_pts(idx, :) = [u_pct, v_ao0, dydt, y_cm];
                else
                    obj.pump_pts(end + 1, :) = [u_pct, v_ao0, dydt, y_cm];
                end
                [~, ord] = sort(obj.pump_pts(:, 1));
                obj.pump_pts = obj.pump_pts(ord, :);
            else
                obj.pump_pts = [u_pct, v_ao0, dydt, y_cm];
            end
        end

        function appendOrReplaceValvePoint(obj, z_pct, v_ao1, neg_rate, y_cm, c_est)
            if ~isempty(obj.valve_pts)
                idx = find(abs(obj.valve_pts(:, 1) - z_pct) < 0.05, 1, 'first');
                if ~isempty(idx)
                    obj.valve_pts(idx, :) = [z_pct, v_ao1, neg_rate, y_cm, c_est];
                else
                    obj.valve_pts(end + 1, :) = [z_pct, v_ao1, neg_rate, y_cm, c_est];
                end
                [~, ord] = sort(obj.valve_pts(:, 1));
                obj.valve_pts = obj.valve_pts(ord, :);
            else
                obj.valve_pts = [z_pct, v_ao1, neg_rate, y_cm, c_est];
            end
        end

        function advanceSimulator(obj, u_in, z_in)
            obj.sim_u_hist(end + 1, 1) = u_in;
            p = obj.sim_plant;
            d_samples = p.tau_delay / obj.Ts;
            k_cur = numel(obj.sim_u_hist);

            u_d1 = local_u_del(obj.sim_u_hist, k_cur, k_cur, d_samples);
            u_dm = local_u_del(obj.sim_u_hist, k_cur, k_cur + 0.5, d_samples);
            u_d2 = local_u_del(obj.sim_u_hist, k_cur, k_cur + 1.0, d_samples);

            xk = [obj.sim_h_cm; obj.sim_q_in];
            k1 = rt010_nonlinear_ode(xk, u_d1, z_in, p);
            k2 = rt010_nonlinear_ode(xk + 0.5 * obj.Ts * k1, u_dm, z_in, p);
            k3 = rt010_nonlinear_ode(xk + 0.5 * obj.Ts * k2, u_dm, z_in, p);
            k4 = rt010_nonlinear_ode(xk + obj.Ts * k3, u_d2, z_in, p);
            xn = xk + (obj.Ts / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);

            obj.sim_h_cm = max(min(xn(1), p.H_max_cm), 0.0);
            if p.tau_pump > 1e-4
                obj.sim_q_in = max(xn(2), 0.0);
            else
                obj.sim_q_in = p.k_in * (max(u_d2 - p.u_dead, 0.0) ^ p.gamma_u);
            end
        end

        %% === Actualizacion de Indicadores, Graficas y Tablas ===
        function updateKPIs(obj)
            if ~isempty(obj.lbl_kpi_y) && isvalid(obj.lbl_kpi_y)
                obj.lbl_kpi_y.Text = sprintf('%.2f cm', obj.y_last);
            end
            if ~isempty(obj.lbl_kpi_v) && isvalid(obj.lbl_kpi_v)
                obj.lbl_kpi_v.Text = sprintf('%.4f V', obj.v_last);
            end
            if ~isempty(obj.lbl_kpi_dydt) && isvalid(obj.lbl_kpi_dydt)
                obj.lbl_kpi_dydt.Text = sprintf('%+.3f cm/s', obj.dydt_last);
                if obj.dydt_last > 0.03
                    obj.lbl_kpi_dydt.FontColor = [0.06, 0.52, 0.22];
                elseif obj.dydt_last < -0.03
                    obj.lbl_kpi_dydt.FontColor = [0.78, 0.16, 0.14];
                else
                    obj.lbl_kpi_dydt.FontColor = [0.22, 0.26, 0.32];
                end
            end
            if ~isempty(obj.lbl_kpi_u) && isvalid(obj.lbl_kpi_u)
                vu = (obj.u_cmd / 100.0) * obj.hw_cfg.ao_max_v;
                obj.lbl_kpi_u.Text = sprintf('%.1f%% (%.2fV)', obj.u_cmd, vu);
            end
            if ~isempty(obj.lbl_kpi_z) && isvalid(obj.lbl_kpi_z)
                vz = (obj.z_cmd / 100.0) * obj.hw_cfg.ao_max_v;
                obj.lbl_kpi_z.Text = sprintf('%.1f%% (%.2fV)', obj.z_cmd, vz);
            end
        end

        function setStatusBadge(obj, txt, rgb)
            if ~isempty(obj.lbl_status) && isvalid(obj.lbl_status)
                obj.lbl_status.Text = txt;
                obj.lbl_status.FontColor = [1, 1, 1];
                obj.lbl_status.BackgroundColor = rgb;
            end
        end

        function refreshSummary(obj)
            if isempty(obj.lbl_cal_summary) || ~isvalid(obj.lbl_cal_summary)
                return;
            end
            c = obj.cal_draft;
            sign_str = '+';
            if c.level_v_to_cm_offset < 0, sign_str = '-'; end
            lines = { ...
                sprintf('Sensor AI0 : h = %.4f * V %s %.4f cm', c.level_v_to_cm_slope, sign_str, abs(c.level_v_to_cm_offset)), ...
                sprintf('Bomba AO0  : Arranque = %.1f %% (%.2f V)', c.pump_start_pct, (c.pump_start_pct / 100.0) * obj.hw_cfg.ao_max_v), ...
                sprintf('Valvula AO1: Apertura = %.1f %% (%.2f V)', c.valve_open_pct, (c.valve_open_pct / 100.0) * obj.hw_cfg.ao_max_v), ...
                sprintf('Equilibrios registrados: %d puntos', size(obj.eq_pts, 1))};
            obj.lbl_cal_summary.Text = strjoin(lines, newline);
        end

        function refreshAllTabs(obj, force_draw)
            obj.refreshPumpTab();
            obj.refreshValveTab();
            obj.refreshSensorTab();
            obj.refreshEquilibriumTab();
            obj.updateLiveMonitorPlot(force_draw);
        end

        function refreshPumpTab(obj)
            if isempty(obj.ax_pump) || ~isvalid(obj.ax_pump), return; end
            if isempty(obj.pump_pts)
                set(obj.h_pump_pts, 'XData', NaN, 'YData', NaN);
                obj.tbl_pump.Data = cell(0, 5);
            else
                pts = obj.pump_pts;
                set(obj.h_pump_pts, 'XData', pts(:, 1), 'YData', pts(:, 3));
                n = size(pts, 1);
                rows = cell(n, 5);
                for i = 1:n
                    rows{i, 1} = i;
                    rows{i, 2} = sprintf('%.1f', pts(i, 1));
                    rows{i, 3} = sprintf('%.2f', pts(i, 2));
                    rows{i, 4} = sprintf('%+.4f', pts(i, 3));
                    rows{i, 5} = sprintf('%.2f', pts(i, 4));
                end
                obj.tbl_pump.Data = rows;
            end
            thr = obj.cal_draft.pump_start_pct;
            obj.h_pump_thr.Value = thr;
            obj.h_pump_thr.Label = sprintf('Arranque %.1f%%', thr);
        end

        function refreshValveTab(obj)
            if isempty(obj.ax_valve) || ~isvalid(obj.ax_valve), return; end
            if isempty(obj.valve_pts)
                set(obj.h_valve_pts, 'XData', NaN, 'YData', NaN);
                obj.tbl_valve.Data = cell(0, 6);
            else
                pts = obj.valve_pts;
                set(obj.h_valve_pts, 'XData', pts(:, 1), 'YData', pts(:, 3));
                n = size(pts, 1);
                rows = cell(n, 6);
                for i = 1:n
                    rows{i, 1} = i;
                    rows{i, 2} = sprintf('%.1f', pts(i, 1));
                    rows{i, 3} = sprintf('%.2f', pts(i, 2));
                    rows{i, 4} = sprintf('%+.4f', pts(i, 3));
                    rows{i, 5} = sprintf('%.2f', pts(i, 4));
                    rows{i, 6} = sprintf('%.4f', pts(i, 5));
                end
                obj.tbl_valve.Data = rows;
            end
            thr = obj.cal_draft.valve_open_pct;
            obj.h_valve_thr.Value = thr;
            obj.h_valve_thr.Label = sprintf('Abre %.1f%%', thr);
        end

        function refreshSensorTab(obj)
            if isempty(obj.ax_ai0) || ~isvalid(obj.ax_ai0), return; end
            c = obj.cal_draft;
            v_line = [0.4, 3.6];
            h_line = c.level_v_to_cm_slope * v_line + c.level_v_to_cm_offset;
            set(obj.h_ai0_fit, 'XData', v_line, 'YData', h_line);

            if isempty(obj.ai0_pts)
                set(obj.h_ai0_pts, 'XData', NaN, 'YData', NaN);
                obj.tbl_ai0.Data = cell(0, 5);
            else
                pts = obj.ai0_pts;
                set(obj.h_ai0_pts, 'XData', pts(:, 1), 'YData', pts(:, 2));
                h_pred = c.level_v_to_cm_slope * pts(:, 1) + c.level_v_to_cm_offset;
                err = pts(:, 2) - h_pred;
                n = size(pts, 1);
                rows = cell(n, 5);
                for i = 1:n
                    rows{i, 1} = i;
                    rows{i, 2} = sprintf('%.4f', pts(i, 1));
                    rows{i, 3} = sprintf('%.2f', pts(i, 2));
                    rows{i, 4} = sprintf('%.2f', h_pred(i));
                    rows{i, 5} = sprintf('%+.3f', err(i));
                end
                obj.tbl_ai0.Data = rows;
            end
        end

        function refreshEquilibriumTab(obj)
            if isempty(obj.tbl_eq) || ~isvalid(obj.tbl_eq), return; end
            if isempty(obj.eq_pts)
                obj.tbl_eq.Data = cell(0, 7);
            else
                pts = obj.eq_pts;
                n = size(pts, 1);
                rows = cell(n, 7);
                for i = 1:n
                    rows{i, 1} = i;
                    rows{i, 2} = sprintf('%.2f', pts(i, 1));
                    rows{i, 3} = sprintf('%.1f', pts(i, 2));
                    rows{i, 4} = sprintf('%.1f', pts(i, 3));
                    rows{i, 5} = sprintf('%.1f', pts(i, 4));
                    rows{i, 6} = sprintf('%+.1f', pts(i, 5));
                    rows{i, 7} = sprintf('%+.3f', pts(i, 6));
                end
                obj.tbl_eq.Data = rows;
            end
        end

        function updateLiveMonitorPlot(obj, force_draw)
            if isempty(obj.ax_live) || ~isvalid(obj.ax_live), return; end
            if isempty(obj.log_t)
                set(obj.h_live_y, 'XData', NaN, 'YData', NaN);
                set(obj.h_live_u, 'XData', NaN, 'YData', NaN);
                set(obj.h_live_z, 'XData', NaN, 'YData', NaN);
                if force_draw, drawnow; else, drawnow limitrate; end
                return;
            end
            mask = obj.log_t >= max(0.0, obj.log_t(end) - 120.0);
            tp = obj.log_t(mask);
            set(obj.h_live_y, 'XData', tp, 'YData', obj.log_y(mask));
            set(obj.h_live_u, 'XData', tp, 'YData', obj.log_u(mask));
            set(obj.h_live_z, 'XData', tp, 'YData', obj.log_z(mask));
            t_lo = max(0.0, tp(1));
            t_hi = max(tp(end), t_lo + 10.0);
            xlim(obj.ax_live, [t_lo, t_hi]);
            if force_draw
                drawnow;
            else
                drawnow limitrate;
            end
        end

        %% === Construccion UI ===
        function buildUI(obj, vis)
            obj.fig = uifigure( ...
                'Name', 'GUNT RT 010 - Calibrador de Bomba, Valvula y Sensor (MATLAB)', ...
                'Position', [50, 40, 1280, 750], ...
                'Visible', vis, ...
                'Color', [0.96, 0.97, 0.98], ...
                'CloseRequestFcn', @(~, ~) obj.close());
            try
                obj.fig.Theme = 'light';
            catch
            end

            root_gl = uigridlayout(obj.fig, [1, 2]);
            root_gl.ColumnWidth = {370, '1x'};
            root_gl.Padding = [10, 10, 10, 10];
            root_gl.ColumnSpacing = 12;

            %% --- Columna Izquierda ---
            left_gl = uigridlayout(root_gl, [3, 1]);
            left_gl.RowHeight = {132, 342, '1x'};
            left_gl.Padding = [0, 0, 0, 0];
            left_gl.RowSpacing = 8;

            % Panel 1: Conexion y Seguridad
            p_conn = uipanel(left_gl, 'Title', '1. Conexion y Seguridad', 'FontWeight', 'bold');
            g_conn = uigridlayout(p_conn, [3, 2]);
            g_conn.RowHeight = {28, 32, 26};
            g_conn.ColumnWidth = {80, '1x'};
            g_conn.RowSpacing = 5;

            uilabel(g_conn, 'Text', 'Destino:', 'FontWeight', 'bold');
            obj.dd_target = uidropdown(g_conn, ...
                'Items', {'Simulador Planta Identificada', 'Planta Real (GUNT RT 010)', 'Demo LabJack (--demo)'}, ...
                'Value', 'Simulador Planta Identificada', ...
                'ValueChangedFcn', @(~, ~) obj.setTargetMode(obj.dd_target.Value));

            g_cbtns = uigridlayout(g_conn, [1, 2]);
            g_cbtns.Layout.Row = 2; g_cbtns.Layout.Column = [1, 2];
            g_cbtns.Padding = [0, 0, 0, 0]; g_cbtns.ColumnSpacing = 6;
            g_cbtns.ColumnWidth = {'1x', '1.15x'};
            obj.btn_start = uibutton(g_cbtns, 'Text', 'CONECTAR / INICIAR', ...
                'BackgroundColor', [0.12, 0.60, 0.30], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.start());
            obj.btn_stop = uibutton(g_cbtns, 'Text', 'PARO EMERGENCIA (0 V)', ...
                'BackgroundColor', [0.82, 0.16, 0.16], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.stop());

            uilabel(g_conn, 'Text', 'Estado:', 'FontWeight', 'bold');
            obj.lbl_status = uilabel(g_conn, 'Text', 'DETENIDO (0 V)', ...
                'HorizontalAlignment', 'center', 'FontWeight', 'bold', ...
                'FontColor', [1 1 1], 'BackgroundColor', [0.35, 0.38, 0.42]);

            % Panel 2: Control Directo Bomba y Valvula
            p_act = uipanel(left_gl, 'Title', '2. Control Directo Bomba (AO0) y Valvula (AO1)', 'FontWeight', 'bold');
            g_act = uigridlayout(p_act, [8, 1]);
            g_act.RowHeight = {22, 34, 24, 22, 34, 24, 26, 30};
            g_act.Padding = [8, 6, 8, 6];
            g_act.RowSpacing = 4;

            g_uh = uigridlayout(g_act, [1, 2]); g_uh.Padding = [0 0 0 0];
            uilabel(g_uh, 'Text', 'Bomba AO0 [%]:', 'FontWeight', 'bold');
            obj.lbl_u_v = uilabel(g_uh, 'Text', 'V_AO0 = 0.00 V', 'HorizontalAlignment', 'right', 'FontColor', [0.22, 0.32, 0.55], 'FontWeight', 'bold');

            g_us = uigridlayout(g_act, [1, 2]); g_us.ColumnWidth = {'1x', 66}; g_us.Padding = [0 0 0 0];
            obj.sld_u = uislider(g_us, 'Limits', [0, 100], 'Value', 0.0, ...
                'ValueChangedFcn', @(s, ~) obj.setPump(s.Value), ...
                'ValueChangingFcn', @(~, ev) obj.setPump(ev.Value));
            obj.edt_u = uieditfield(g_us, 'numeric', 'Limits', [0, 100], 'Value', 0.0, ...
                'ValueDisplayFormat', '%.1f', 'ValueChangedFcn', @(e, ~) obj.setPump(e.Value));

            g_ub = uigridlayout(g_act, [1, 5]); g_ub.Padding = [0 0 0 0]; g_ub.ColumnSpacing = 4;
            uibutton(g_ub, 'Text', '0%',  'ButtonPushedFcn', @(~, ~) obj.setPump(0.0));
            uibutton(g_ub, 'Text', '-5%', 'ButtonPushedFcn', @(~, ~) obj.setPump(obj.u_cmd - 5));
            uibutton(g_ub, 'Text', '-1%', 'ButtonPushedFcn', @(~, ~) obj.setPump(obj.u_cmd - 1));
            uibutton(g_ub, 'Text', '+1%', 'ButtonPushedFcn', @(~, ~) obj.setPump(obj.u_cmd + 1));
            uibutton(g_ub, 'Text', '+5%', 'ButtonPushedFcn', @(~, ~) obj.setPump(obj.u_cmd + 5));

            g_zh = uigridlayout(g_act, [1, 2]); g_zh.Padding = [0 0 0 0];
            uilabel(g_zh, 'Text', 'Valvula AO1 [%]:', 'FontWeight', 'bold');
            obj.lbl_z_v = uilabel(g_zh, 'Text', 'V_AO1 = 0.00 V', 'HorizontalAlignment', 'right', 'FontColor', [0.08, 0.50, 0.24], 'FontWeight', 'bold');

            g_zs = uigridlayout(g_act, [1, 2]); g_zs.ColumnWidth = {'1x', 66}; g_zs.Padding = [0 0 0 0];
            obj.sld_z = uislider(g_zs, 'Limits', [0, 100], 'Value', 0.0, ...
                'ValueChangedFcn', @(s, ~) obj.setValve(s.Value), ...
                'ValueChangingFcn', @(~, ev) obj.setValve(ev.Value));
            obj.edt_z = uieditfield(g_zs, 'numeric', 'Limits', [0, 100], 'Value', 0.0, ...
                'ValueDisplayFormat', '%.1f', 'ValueChangedFcn', @(e, ~) obj.setValve(e.Value));

            g_zb = uigridlayout(g_act, [1, 6]); g_zb.Padding = [0 0 0 0]; g_zb.ColumnSpacing = 3;
            uibutton(g_zb, 'Text', '0%',   'ButtonPushedFcn', @(~, ~) obj.setValve(0.0));
            uibutton(g_zb, 'Text', '-5%',  'ButtonPushedFcn', @(~, ~) obj.setValve(obj.z_cmd - 5));
            uibutton(g_zb, 'Text', '-1%',  'ButtonPushedFcn', @(~, ~) obj.setValve(obj.z_cmd - 1));
            uibutton(g_zb, 'Text', '+1%',  'ButtonPushedFcn', @(~, ~) obj.setValve(obj.z_cmd + 1));
            uibutton(g_zb, 'Text', '+5%',  'ButtonPushedFcn', @(~, ~) obj.setValve(obj.z_cmd + 5));
            uibutton(g_zb, 'Text', '100%', 'ButtonPushedFcn', @(~, ~) obj.setValve(100.0));

            uilabel(g_act, 'Text', 'Acciones hidraulicas rapidas:', 'FontSize', 11, 'FontColor', [0.35, 0.38, 0.44]);
            g_hyd = uigridlayout(g_act, [1, 3]); g_hyd.Padding = [0 0 0 0]; g_hyd.ColumnSpacing = 4;
            uibutton(g_hyd, 'Text', 'Llenar Suave', 'BackgroundColor', [0.85, 0.93, 1.0], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.onQuickFill());
            uibutton(g_hyd, 'Text', 'Mantener (0,0)', ...
                'ButtonPushedFcn', @(~, ~) obj.onQuickHold());
            uibutton(g_hyd, 'Text', 'Drenar (0,100)', 'BackgroundColor', [0.96, 0.87, 0.70], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.onQuickDrain());

            % Panel 3: Calibracion Activa y Guardado
            p_cal = uipanel(left_gl, 'Title', '3. Calibracion Activa y Guardado', 'FontWeight', 'bold');
            g_cal = uigridlayout(p_cal, [2, 1]);
            g_cal.RowHeight = {'1x', 32};
            g_cal.Padding = [8, 6, 8, 6];
            g_cal.RowSpacing = 6;

            obj.lbl_cal_summary = uilabel(g_cal, 'Text', '', 'VerticalAlignment', 'top', ...
                'FontSize', 11.5, 'WordWrap', 'on', 'FontColor', [0.12, 0.16, 0.22]);

            g_csav = uigridlayout(g_cal, [1, 2]); g_csav.Padding = [0 0 0 0]; g_csav.ColumnSpacing = 6;
            obj.btn_save_cal = uibutton(g_csav, 'Text', 'Guardar Calibracion Oficial', ...
                'BackgroundColor', [0.14, 0.45, 0.78], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.onSaveOfficial());
            obj.btn_restore_csv = uibutton(g_csav, 'Text', 'Restaurar CSV Base', ...
                'ButtonPushedFcn', @(~, ~) obj.onRestoreBaseCsv());

            %% --- Columna Derecha (KPIs + 4 Pestanas) ---
            right_gl = uigridlayout(root_gl, [2, 1]);
            right_gl.RowHeight = {60, '1x'};
            right_gl.Padding = [0, 0, 0, 0];
            right_gl.RowSpacing = 8;

            kpi_gl = uigridlayout(right_gl, [1, 5]);
            kpi_gl.ColumnWidth = {'1x', '1x', '1x', '1x', '1x'};
            kpi_gl.Padding = [0, 0, 0, 0];
            kpi_gl.ColumnSpacing = 6;

            obj.lbl_kpi_y    = local_kpi_card(kpi_gl, 'Nivel Y (AI0)', '6.00 cm');
            obj.lbl_kpi_v    = local_kpi_card(kpi_gl, 'Voltaje AI0', '1.4290 V');
            obj.lbl_kpi_dydt = local_kpi_card(kpi_gl, 'Velocidad dY/dt', '+0.000 cm/s');
            obj.lbl_kpi_u    = local_kpi_card(kpi_gl, 'Bomba AO0', '0.0% (0.00V)');
            obj.lbl_kpi_z    = local_kpi_card(kpi_gl, 'Valvula AO1', '0.0% (0.00V)');

            obj.tab_grp = uitabgroup(right_gl);

            % --- Tab 1: Bomba (AO0) ---
            t1 = uitab(obj.tab_grp, 'Title', '1. Bomba (AO0)');
            g1 = uigridlayout(t1, [3, 1]);
            g1.RowHeight = {32, '1x', 180}; g1.Padding = [8, 6, 8, 6]; g1.RowSpacing = 6;

            bar1 = uigridlayout(g1, [1, 4]); bar1.Padding = [0 0 0 0]; bar1.ColumnSpacing = 6;
            bar1.ColumnWidth = {160, 130, '1x', 95};
            uibutton(bar1, 'Text', 'Marcar Arranque Actual', 'BackgroundColor', [0.85, 0.96, 0.88], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.markCurrentPumpStart());
            uibutton(bar1, 'Text', 'Registrar Punto', 'ButtonPushedFcn', @(~, ~) obj.recordPumpPoint());
            obj.btn_pump_sweep = uibutton(bar1, 'Text', 'Barrido Auto (0->65%)', ...
                'BackgroundColor', [0.14, 0.45, 0.78], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.onPumpSweepBtn());
            uibutton(bar1, 'Text', 'Limpiar', 'ButtonPushedFcn', @(~, ~) obj.onClearPump());

            obj.ax_pump = uiaxes(g1);
            title(obj.ax_pump, 'Respuesta Caudal de Bomba (dY/dt) vs Porcentaje AO0');
            xlabel(obj.ax_pump, 'Comando Bomba AO0 [%]');
            ylabel(obj.ax_pump, 'Tasa de Llenado dY/dt [cm/s]');
            xlim(obj.ax_pump, [-2, 102]);
            grid(obj.ax_pump, 'on'); hold(obj.ax_pump, 'on');
            yline(obj.ax_pump, 0.0, 'k:', 'HandleVisibility', 'off');
            obj.h_pump_pts = plot(obj.ax_pump, NaN, NaN, 'o-', 'Color', [0.12, 0.44, 0.78], 'LineWidth', 1.6, 'MarkerSize', 6, 'DisplayName', 'Puntos Bomba');
            obj.h_pump_thr = xline(obj.ax_pump, obj.cal_draft.pump_start_pct, '--', 'Arranque', 'Color', [0.08, 0.58, 0.28], 'LineWidth', 1.4, 'LabelVerticalAlignment', 'bottom');

            obj.tbl_pump = uitable(g1, ...
                'ColumnName', {'#', 'Bomba U [%]', 'V_AO0 [V]', 'dY/dt [cm/s]', 'Nivel Y [cm]'}, ...
                'ColumnWidth', {36, '1x', '1x', '1x', '1x'}, ...
                'ColumnEditable', false, 'RowName', {}, 'Data', cell(0, 5));

            % --- Tab 2: Valvula (AO1) ---
            t2 = uitab(obj.tab_grp, 'Title', '2. Valvula (AO1)');
            g2 = uigridlayout(t2, [3, 1]);
            g2.RowHeight = {32, '1x', 180}; g2.Padding = [8, 6, 8, 6]; g2.RowSpacing = 6;

            bar2 = uigridlayout(g2, [1, 4]); bar2.Padding = [0 0 0 0]; bar2.ColumnSpacing = 6;
            bar2.ColumnWidth = {165, 130, '1x', 95};
            uibutton(bar2, 'Text', 'Marcar Apertura Actual', 'BackgroundColor', [0.85, 0.96, 0.88], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.markCurrentValveOpen());
            uibutton(bar2, 'Text', 'Registrar Punto', 'ButtonPushedFcn', @(~, ~) obj.recordValvePoint());
            obj.btn_valve_sweep = uibutton(bar2, 'Text', 'Barrido Auto (0->80%)', ...
                'BackgroundColor', [0.14, 0.45, 0.78], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.onValveSweepBtn());
            uibutton(bar2, 'Text', 'Limpiar', 'ButtonPushedFcn', @(~, ~) obj.onClearValve());

            obj.ax_valve = uiaxes(g2);
            title(obj.ax_valve, 'Tasa de Drenaje (-dY/dt) vs Apertura Valvula AO1');
            xlabel(obj.ax_valve, 'Comando Valvula AO1 [%]');
            ylabel(obj.ax_valve, 'Tasa de Drenaje -dY/dt [cm/s]');
            xlim(obj.ax_valve, [-2, 102]);
            grid(obj.ax_valve, 'on'); hold(obj.ax_valve, 'on');
            yline(obj.ax_valve, 0.0, 'k:', 'HandleVisibility', 'off');
            obj.h_valve_pts = plot(obj.ax_valve, NaN, NaN, 's-', 'Color', [0.82, 0.28, 0.14], 'LineWidth', 1.6, 'MarkerSize', 6, 'DisplayName', 'Puntos Valvula');
            obj.h_valve_thr = xline(obj.ax_valve, obj.cal_draft.valve_open_pct, '--', 'Apertura', 'Color', [0.08, 0.58, 0.28], 'LineWidth', 1.4, 'LabelVerticalAlignment', 'bottom');

            obj.tbl_valve = uitable(g2, ...
                'ColumnName', {'#', 'Valvula Z [%]', 'V_AO1 [V]', 'Drenaje -dY/dt', 'Nivel Y [cm]', 'Coef. c(Z)'}, ...
                'ColumnWidth', {36, '1x', '1x', '1x', '1x', '1x'}, ...
                'ColumnEditable', false, 'RowName', {}, 'Data', cell(0, 6));

            % --- Tab 3: Sensor AI0 (Regla) ---
            t3 = uitab(obj.tab_grp, 'Title', '3. Sensor AI0 (Regla)');
            g3 = uigridlayout(t3, [3, 1]);
            g3.RowHeight = {32, '1x', 180}; g3.Padding = [8, 6, 8, 6]; g3.RowSpacing = 6;

            bar3 = uigridlayout(g3, [1, 5]); bar3.Padding = [0 0 0 0]; bar3.ColumnSpacing = 6;
            bar3.ColumnWidth = {115, 78, 140, 150, 95};
            uilabel(bar3, 'Text', 'Altura regla [cm]:', 'FontWeight', 'bold');
            obj.edt_ruler_h = uieditfield(bar3, 'numeric', 'Limits', [0, 24], 'Value', 10.0, 'ValueDisplayFormat', '%.2f');
            uibutton(bar3, 'Text', 'Capturar Punto', 'BackgroundColor', [0.85, 0.96, 0.88], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.captureSensorPoint(obj.edt_ruler_h.Value));
            uibutton(bar3, 'Text', 'Ajustar Recta AI0', 'BackgroundColor', [0.14, 0.45, 0.78], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.onFitAi0Btn());
            uibutton(bar3, 'Text', 'Limpiar', 'ButtonPushedFcn', @(~, ~) obj.onClearAi0());

            obj.ax_ai0 = uiaxes(g3);
            title(obj.ax_ai0, 'Calibracion Sensor de Presion AI0 vs Regla Fisica');
            xlabel(obj.ax_ai0, 'Voltaje Sensor AI0 [V]');
            ylabel(obj.ax_ai0, 'Altura Tanque [cm]');
            xlim(obj.ax_ai0, [0.4, 3.6]);
            ylim(obj.ax_ai0, [-1.0, 22.0]);
            grid(obj.ax_ai0, 'on'); hold(obj.ax_ai0, 'on');
            obj.h_ai0_fit = plot(obj.ax_ai0, NaN, NaN, '-', 'Color', [0.85, 0.22, 0.12], 'LineWidth', 1.6, 'DisplayName', 'Recta Calibrada');
            obj.h_ai0_pts = plot(obj.ax_ai0, NaN, NaN, 'o', 'Color', [0.10, 0.44, 0.80], 'MarkerFaceColor', [0.20, 0.58, 0.90], 'MarkerSize', 7, 'DisplayName', 'Puntos Regla');
            legend(obj.ax_ai0, 'Location', 'northwest');

            obj.tbl_ai0 = uitable(g3, ...
                'ColumnName', {'#', 'Voltaje AI0 [V]', 'Altura Regla [cm]', 'Ajuste [cm]', 'Error [cm]'}, ...
                'ColumnWidth', {36, '1x', '1x', '1x', '1x'}, ...
                'ColumnEditable', false, 'RowName', {}, 'Data', cell(0, 5));

            % --- Tab 4: Equilibrio y Monitor ---
            t4 = uitab(obj.tab_grp, 'Title', '4. Equilibrio y Monitor');
            g4 = uigridlayout(t4, [3, 1]);
            g4.RowHeight = {32, '1x', 180}; g4.Padding = [8, 6, 8, 6]; g4.RowSpacing = 6;

            bar4 = uigridlayout(g4, [1, 3]); bar4.Padding = [0 0 0 0]; bar4.ColumnSpacing = 6;
            bar4.ColumnWidth = {220, 140, 120};
            uibutton(bar4, 'Text', 'Registrar Equilibrio (h, U, Z)', 'BackgroundColor', [0.14, 0.45, 0.78], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.recordEquilibriumPoint());
            uibutton(bar4, 'Text', 'Limpiar Equilibrios', 'ButtonPushedFcn', @(~, ~) obj.onClearEq());
            uibutton(bar4, 'Text', 'Limpiar Monitor', 'ButtonPushedFcn', @(~, ~) obj.onClearMonitor());

            obj.ax_live = uiaxes(g4);
            title(obj.ax_live, 'Monitor Continuo en Lazo Abierto (Nivel vs Bomba y Valvula)');
            xlabel(obj.ax_live, 'Tiempo [s]');
            grid(obj.ax_live, 'on');
            yyaxis(obj.ax_live, 'left');
            ylabel(obj.ax_live, 'Nivel Y [cm]');
            ylim(obj.ax_live, [-1.5, 25.0]);
            hold(obj.ax_live, 'on');
            obj.h_live_y = plot(obj.ax_live, NaN, NaN, 'Color', [0.10, 0.44, 0.80], 'LineWidth', 1.8, 'DisplayName', 'Nivel Y [cm]');
            yyaxis(obj.ax_live, 'right');
            ylabel(obj.ax_live, 'Bomba / Valvula [%]');
            ylim(obj.ax_live, [-5, 105]);
            hold(obj.ax_live, 'on');
            obj.h_live_u = plot(obj.ax_live, NaN, NaN, 'Color', [0.85, 0.22, 0.12], 'LineWidth', 1.5, 'DisplayName', 'Bomba U [%]');
            obj.h_live_z = stairs(obj.ax_live, NaN, NaN, 'Color', [0.10, 0.58, 0.28], 'LineWidth', 1.4, 'DisplayName', 'Valvula Z [%]');
            legend(obj.ax_live, 'Location', 'northwest', 'NumColumns', 3);

            obj.tbl_eq = uitable(g4, ...
                'ColumnName', {'#', 'Nivel Y [cm]', 'Valvula Z [%]', 'Bomba Real [%]', 'Bomba Mod. F1 [%]', 'Dif. dU [%]', 'dY/dt [cm/s]'}, ...
                'ColumnWidth', {34, '1x', '1x', '1x', '1x', '1x', '1x'}, ...
                'ColumnEditable', false, 'RowName', {}, 'Data', cell(0, 7));
        end

        %% === Callbacks de UI ===
        function onQuickFill(obj)
            obj.sweep_mode = 'none';
            obj.setValve(0.0);
            obj.setPump(55.0);
            if obj.is_running, obj.setStatusBadge('LLENANDO (55%)', [0.14, 0.44, 0.78]); end
        end

        function onQuickHold(obj)
            obj.sweep_mode = 'none';
            obj.setPump(0.0);
            obj.setValve(0.0);
            if obj.is_running, obj.setStatusBadge('CONECTADO', [0.10, 0.58, 0.28]); end
        end

        function onQuickDrain(obj)
            obj.sweep_mode = 'none';
            obj.setPump(0.0);
            obj.setValve(100.0);
            if obj.is_running, obj.setStatusBadge('DRENANDO (100%)', [0.78, 0.45, 0.05]); end
        end

        function onPumpSweepBtn(obj)
            if ~obj.is_running
                obj.start();
            end
            obj.startPumpSweep();
        end

        function onValveSweepBtn(obj)
            if ~obj.is_running
                obj.start();
            end
            obj.startValveSweep();
        end

        function onClearPump(obj)
            obj.pump_pts = zeros(0, 4);
            obj.refreshPumpTab();
        end

        function onClearValve(obj)
            obj.valve_pts = zeros(0, 5);
            obj.refreshValveTab();
        end

        function onFitAi0Btn(obj)
            fit = obj.fitSensorCalibration();
            if ~isempty(obj.fig) && isvalid(obj.fig) && strcmp(obj.fig.Visible, 'on')
                uialert(obj.fig, ...
                    sprintf('Recta ajustada:\nh = %.4f * V + (%.4f)\nR^2 = %.6f | RMSE = %.4f cm', ...
                    fit.slope, fit.offset, fit.r2, fit.rmse_cm), ...
                    'Ajuste AI0 Exitoso', 'Icon', 'success');
            end
        end

        function onClearAi0(obj)
            obj.ai0_pts = zeros(0, 3);
            obj.refreshSensorTab();
        end

        function onClearEq(obj)
            obj.eq_pts = zeros(0, 6);
            obj.cal_draft.eq_points = [];
            obj.refreshEquilibriumTab();
            obj.refreshSummary();
        end

        function onClearMonitor(obj)
            obj.log_t = [];
            obj.log_y = [];
            obj.log_u = [];
            obj.log_z = [];
            obj.updateLiveMonitorPlot(true);
        end

        function onSaveOfficial(obj)
            out = obj.saveCalibration();
            if ~isempty(obj.fig) && isvalid(obj.fig) && strcmp(obj.fig.Visible, 'on')
                uialert(obj.fig, ...
                    sprintf('Calibracion oficial actualizada:\n- %s\n- %s\n- %s', ...
                    out.mat_path, out.csv_path, out.fig_path), ...
                    'Guardado Oficial Exitoso', 'Icon', 'success');
            end
        end

        function onRestoreBaseCsv(obj)
            csv_base = fullfile(obj.cfg.paths.raw_gunt, 'calibracion_bomba_valvula_ai0.csv');
            if isfile(csv_base)
                run_rt010_aplicar_calibracion_csv();
            end
            obj.hw_cfg = rt010_hw_config();
            obj.initDraftFromConfig();
            obj.refreshSummary();
            obj.refreshAllTabs(true);
        end
    end
end

%% === Helpers Locales ===
function lbl = local_kpi_card(parent_gl, title_str, init_val)
p = uipanel(parent_gl, 'Title', title_str, 'FontSize', 10, 'FontWeight', 'bold', 'BackgroundColor', [1, 1, 1]);
g = uigridlayout(p, [1, 1]); g.Padding = [4, 2, 4, 4];
lbl = uilabel(g, 'Text', init_val, 'HorizontalAlignment', 'center', ...
    'FontSize', 12, 'FontWeight', 'bold', 'FontColor', [0.10, 0.14, 0.20]);
end

function s = local_slope_ls(t_vec, y_vec)
t_vec = t_vec(:);
y_vec = y_vec(:);
dt = t_vec - mean(t_vec);
denom = sum(dt .^ 2);
if denom <= 1e-9 || numel(t_vec) < 2
    s = 0.0;
else
    s = sum(dt .* (y_vec - mean(y_vec))) / denom;
end
end

function val = local_u_del(u_hist, k_avail, idx_float, d_samples)
idx_q = idx_float - d_samples;
if idx_q <= 1.0
    val = u_hist(1);
elseif idx_q >= k_avail
    val = u_hist(k_avail);
else
    i0 = floor(idx_q);
    frac = idx_q - i0;
    val = (1.0 - frac) * u_hist(i0) + frac * u_hist(i0 + 1);
end
end

function local_export_cal_csv(csv_path, cal, pump_pts, valve_pts, ai0_pts, eq_pts)
fid = fopen(csv_path, 'w', 'n', 'UTF-8');
if fid < 0
    return;
end
cl = onCleanup(@() fclose(fid));
fprintf(fid, '# Calibracion Interactiva GUNT RT 010 (%s)\n', cal.calibration_date);
fprintf(fid, '# AI0: h_cm = %.6f * V + (%.6f)\n', cal.level_v_to_cm_slope, cal.level_v_to_cm_offset);
fprintf(fid, '# Bomba arranque [%%]: %.2f | Valvula apertura [%%]: %.2f\n', cal.pump_start_pct, cal.valve_open_pct);

fprintf(fid, '\n[BOMBA_AO0]\nU_pct,V_AO0,dYdt_cm_s,Nivel_cm\n');
for i = 1:size(pump_pts, 1)
    fprintf(fid, '%.2f,%.4f,%.5f,%.3f\n', pump_pts(i, 1), pump_pts(i, 2), pump_pts(i, 3), pump_pts(i, 4));
end

fprintf(fid, '\n[VALVULA_AO1]\nZ_pct,V_AO1,Drain_neg_dYdt_cm_s,Nivel_cm,c_est\n');
for i = 1:size(valve_pts, 1)
    fprintf(fid, '%.2f,%.4f,%.5f,%.3f,%.5f\n', valve_pts(i, 1), valve_pts(i, 2), valve_pts(i, 3), valve_pts(i, 4), valve_pts(i, 5));
end

fprintf(fid, '\n[SENSOR_AI0]\nV_mean,Altura_Regla_cm,V_std\n');
for i = 1:size(ai0_pts, 1)
    fprintf(fid, '%.5f,%.3f,%.5f\n', ai0_pts(i, 1), ai0_pts(i, 2), ai0_pts(i, 3));
end

fprintf(fid, '\n[EQUILIBRIO]\nNivel_cm,Valvula_Z_pct,Bomba_Real_pct,Bomba_Mod_pct,Dif_dU_pct,dYdt_cm_s\n');
for i = 1:size(eq_pts, 1)
    fprintf(fid, '%.3f,%.2f,%.2f,%.2f,%.2f,%.5f\n', eq_pts(i, 1), eq_pts(i, 2), eq_pts(i, 3), eq_pts(i, 4), eq_pts(i, 5), eq_pts(i, 6));
end
end

function local_export_cal_figure(fig_path, cal, pump_pts, valve_pts, ai0_pts)
fig = figure('Visible', 'off', 'Theme', 'light', 'Position', [100, 100, 1220, 420], 'Color', 'w');
cl = onCleanup(@() close(fig));
tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
if ~isempty(pump_pts)
    plot(pump_pts(:, 1), pump_pts(:, 3), 'o-', 'Color', [0.12, 0.44, 0.78], 'LineWidth', 1.6); hold on;
end
xline(cal.pump_start_pct, '--', sprintf('Arranque %.1f%%', cal.pump_start_pct), 'Color', [0.08, 0.58, 0.28], 'LineWidth', 1.4);
title('Bomba (AO0): dY/dt vs %'); xlabel('Bomba U [%]'); ylabel('dY/dt [cm/s]'); grid on;

nexttile;
if ~isempty(valve_pts)
    plot(valve_pts(:, 1), valve_pts(:, 3), 's-', 'Color', [0.82, 0.28, 0.14], 'LineWidth', 1.6); hold on;
end
xline(cal.valve_open_pct, '--', sprintf('Abre %.1f%%', cal.valve_open_pct), 'Color', [0.08, 0.58, 0.28], 'LineWidth', 1.4);
title('Valvula (AO1): Drenaje vs %'); xlabel('Valvula Z [%]'); ylabel('-dY/dt [cm/s]'); grid on;

nexttile;
v_l = [0.4, 3.6];
plot(v_l, cal.level_v_to_cm_slope * v_l + cal.level_v_to_cm_offset, '-', 'Color', [0.85, 0.22, 0.12], 'LineWidth', 1.6, 'DisplayName', 'Recta AI0'); hold on;
if ~isempty(ai0_pts)
    plot(ai0_pts(:, 1), ai0_pts(:, 2), 'o', 'Color', [0.10, 0.44, 0.80], 'MarkerFaceColor', [0.20, 0.58, 0.90], 'DisplayName', 'Puntos');
end
title('Sensor AI0: h vs V'); xlabel('Voltaje AI0 [V]'); ylabel('Altura [cm]'); legend('Location', 'northwest'); grid on;

exportgraphics(fig, fig_path, 'Resolution', 300);
end
