classdef GuntRT010ControlPanel < handle
% GUNTRT010CONTROLPANEL Interfaz grafica en tiempo real para GUNT RT 010.
%   app = GuntRT010ControlPanel('Visible', 'on')
%
%   Permite ajustar en vivo parametros de control PID discreto, FIS Mamdani,
%   control proporcional P o lazo abierto Manual, comandando directamente:
%     - Planta Real (GUNT RT 010 / LabJack U12)
%     - Simulador Planta Identificada (Fase 1)
%     - Demo LabJack (--demo)

    properties (SetAccess = private)
        fig
        is_running logical = false
        target_mode char = 'Simulador Planta Identificada'
        control_mode char = 'PID Discreto'
        Ts double = 0.2
        cfg struct
        hw_cfg struct
        sim_plant struct
    end

    properties (Access = private)
        % Estado de hardware y temporizador
        hw = []
        loop_timer = []
        t_start_tic
        sim_noise_seed double = 1

        % Estado de simulador interno
        sim_h_cm double = 6.0
        sim_q_in double = 0.0
        sim_u_hist double = []

        % Estado de controladores
        pid_st struct
        fis_st struct
        fis_cache_pso struct
        fis_cache_nom struct
        fis_cache_active struct
        fis_bp_pso struct
        fis_bp_nom struct
        frozen_pid struct
        frozen_fis struct
        has_frozen logical = false

        % Variables operativas en vivo
        u_last double = 0.0
        e_last double = 0.0
        y_last double = 0.0
        v_raw_last double = 0.0
        itae_acc double = 0.0
        u_l2_sq_acc double = 0.0
        step_count double = 0
        t_offset double = 0.0

        % Historial de telemetria
        log_t double = []
        log_r double = []
        log_y double = []
        log_u double = []
        log_z double = []
        log_v double = []

        % Medidor en vivo de estabilizacion (ts), reaccion (tr) y comparador
        cur_trial struct = struct()
        trial_history struct = struct([])
        trial_seq double = 0
        last_ev_r double = NaN
        last_ev_z double = NaN
        last_ev_cfg_sig char = ''
        ev_marker_t double = []
        settle_marks_id double = []
        settle_marks_t double = []
        settle_marks_y double = []
        settle_marks_ts double = []
        settle_dwell_s double = 2.0

        % Controles UI
        dd_target
        dd_mode
        btn_start
        btn_stop
        btn_save
        btn_clear
        chk_window
        chk_sim_noise

        sld_r
        edt_r
        sld_z
        edt_z
        sld_u_man
        edt_u_man

        tab_ctrl
        edt_kp
        edt_ki
        edt_kd
        edt_tf_pid
        dd_aw

        edt_ge
        edt_gde
        edt_gu
        edt_tf_fis
        dd_fis_base

        edt_kc

        lbl_kpi_y
        lbl_kpi_e
        lbl_kpi_u
        lbl_kpi_z
        lbl_kpi_ts
        lbl_kpi_energy
        lbl_kpi_status

        tbl_history
        btn_bench
        btn_clear_tbl

        ax_level
        ax_act
        ax_tank
        h_ev_lines
        h_settle_vline
        h_ref_line
        h_band_hi
        h_band_lo
        h_lvl_line
        h_settle_pts
        h_settle_lbl
        h_u_line
        h_z_line
        h_tank_water
        h_tank_ref
    end

    methods
        function obj = GuntRT010ControlPanel(varargin)
            p = inputParser;
            addParameter(p, 'Visible', 'on', @(s) ischar(s) || isstring(s));
            parse(p, varargin{:});

            obj.cfg = proyecto_config();
            obj.hw_cfg = rt010_hw_config();
            obj.Ts = obj.cfg.Ts;

            % Cargar planta identificada (Fase 1)
            ident_path = fullfile(obj.cfg.paths.results, 'fase1_identificacion.mat');
            if isfile(ident_path)
                ld = load(ident_path, 'res');
                obj.sim_plant = ld.res.plant_identified;
            else
                obj.sim_plant = obj.cfg.plant;
            end

            % Cargar controladores optimos congelados (Fase 2)
            obj.fis_bp_nom = struct('e', [1/3, 2/3, 1.0], 'de', [1/3, 2/3, 1.0], 'du', [1/3, 2/3, 1.0]);
            obj.fis_cache_nom = fast_mamdani_prep(obj.fis_bp_nom);

            frozen_path = fullfile(obj.cfg.paths.results, 'fase2_controladores_congelados.mat');
            if isfile(frozen_path)
                lf = load(frozen_path, 'frozen');
                obj.frozen_pid = lf.frozen.pid_opt;
                obj.frozen_fis = lf.frozen.fis_opt;
                obj.fis_bp_pso = obj.frozen_fis.bp;
                obj.fis_cache_pso = fast_mamdani_prep(obj.fis_bp_pso);
                obj.has_frozen = true;
            else
                obj.frozen_pid = struct('Kp', 12.0, 'Ki', 0.30, 'Kd', 1.0, 'Tf', 0.8, 'aw_mode', 'backcalc');
                obj.frozen_fis = struct('Ge', 0.25, 'Gde', 0.60, 'Gu', 30.0, 'Tf', 0.4, 'bp', obj.fis_bp_nom);
                obj.fis_bp_pso = obj.fis_bp_nom;
                obj.fis_cache_pso = obj.fis_cache_nom;
                obj.has_frozen = false;
            end
            obj.fis_cache_active = obj.fis_cache_pso;

            obj.buildUI(char(p.Results.Visible));
            obj.loadPidPsoPreset();
            obj.loadFisPsoPreset();
            obj.resetSimulationState();
            obj.updatePlots(true);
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
            if ~isempty(obj.btn_bench) && isvalid(obj.btn_bench)
                if strcmp(target_str, 'Simulador Planta Identificada')
                    obj.btn_bench.Enable = 'on';
                else
                    obj.btn_bench.Enable = 'off';
                end
            end
            obj.resetSimulationState();
        end

        function setControlMode(obj, mode_str)
            mode_str = char(mode_str);
            valid_items = obj.dd_mode.Items;
            assert(ismember(mode_str, valid_items), 'Modo invalido: %s', mode_str);
            obj.dd_mode.Value = mode_str;
            obj.onModeChanged();
        end

        function loadPidPsoPreset(obj, activate_mode)
            obj.edt_kp.Value = obj.frozen_pid.Kp;
            obj.edt_ki.Value = obj.frozen_pid.Ki;
            obj.edt_kd.Value = obj.frozen_pid.Kd;
            obj.edt_tf_pid.Value = obj.frozen_pid.Tf;
            obj.dd_aw.Value = 'backcalc';
            if nargin >= 2 && activate_mode && ~strcmp(obj.dd_mode.Value, 'PID Discreto')
                obj.setControlMode('PID Discreto');
            end
        end

        function loadPidBasePreset(obj, activate_mode)
            obj.edt_kp.Value = 8.0;
            obj.edt_ki.Value = 0.25;
            obj.edt_kd.Value = 2.0;
            obj.edt_tf_pid.Value = 0.4;
            obj.dd_aw.Value = 'backcalc';
            if nargin >= 2 && activate_mode && ~strcmp(obj.dd_mode.Value, 'PID Discreto')
                obj.setControlMode('PID Discreto');
            end
        end

        function loadFisPsoPreset(obj, activate_mode)
            obj.edt_ge.Value = obj.frozen_fis.Ge;
            obj.edt_gde.Value = obj.frozen_fis.Gde;
            obj.edt_gu.Value = obj.frozen_fis.Gu;
            obj.edt_tf_fis.Value = obj.frozen_fis.Tf;
            obj.dd_fis_base.Value = 'FIS-PSO Optimo (Fase 2)';
            obj.fis_cache_active = obj.fis_cache_pso;
            if nargin >= 2 && activate_mode && ~strcmp(obj.dd_mode.Value, 'FIS Mamdani')
                obj.setControlMode('FIS Mamdani');
            end
        end

        function loadFisNominalPreset(obj, activate_mode)
            obj.edt_ge.Value = 1.0 / 6.0;
            obj.edt_gde.Value = 1.0 / 1.5;
            obj.edt_gu.Value = 12.0;
            obj.edt_tf_fis.Value = 0.4;
            obj.dd_fis_base.Value = 'FIS Nominal (Fase 1)';
            obj.fis_cache_active = obj.fis_cache_nom;
            if nargin >= 2 && activate_mode && ~strcmp(obj.dd_mode.Value, 'FIS Mamdani')
                obj.setControlMode('FIS Mamdani');
            end
        end

        function runBenchmarkStep(obj, auto_start)
            if nargin < 2 || isempty(auto_start)
                auto_start = true;
            end
            if ~strcmp(obj.dd_target.Value, 'Simulador Planta Identificada')
                if ~isempty(obj.fig) && isvalid(obj.fig) && strcmp(obj.fig.Visible, 'on')
                    uialert(obj.fig, ...
                        'El escalon automatico (6 -> 11 cm) solo se ejecuta en Simulador Planta Identificada para proteger la planta fisica.', ...
                        'Solo Simulador');
                end
                return;
            end
            if obj.is_running
                obj.stop();
            end
            obj.clearTraceOnly();
            obj.resetSimulationState();
            obj.setSetpoint(11.0);
            obj.setValve(50.0);
            obj.updatePlots(true);
            if auto_start
                obj.start();
            end
        end

        function clearHistory(obj)
            obj.trial_history = struct([]);
            if isempty(fieldnames(obj.cur_trial))
                obj.trial_seq = 0;
            else
                old_id = obj.cur_trial.id;
                obj.trial_seq = 1;
                obj.cur_trial.id = 1;
                if ~isempty(obj.settle_marks_id)
                    keep = (obj.settle_marks_id == old_id);
                    obj.settle_marks_id = ones(1, sum(keep));
                    obj.settle_marks_t = obj.settle_marks_t(keep);
                    obj.settle_marks_y = obj.settle_marks_y(keep);
                    obj.settle_marks_ts = obj.settle_marks_ts(keep);
                end
            end
            obj.updateComparisonTable();
        end

        function hist = getTrialHistory(obj)
            if isempty(obj.trial_history)
                if isempty(fieldnames(obj.cur_trial))
                    hist = struct([]);
                else
                    hist = obj.cur_trial;
                end
            else
                if isempty(fieldnames(obj.cur_trial))
                    hist = obj.trial_history;
                else
                    hist = [obj.trial_history, obj.cur_trial];
                end
            end
        end

        function tr = getCurrentTrial(obj)
            tr = obj.cur_trial;
        end

        function setSetpoint(obj, r_cm)
            val = min(max(double(r_cm), 0.0), 20.0);
            obj.sld_r.Value = val;
            obj.edt_r.Value = val;
        end

        function setValve(obj, z_pct)
            val = min(max(double(z_pct), 0.0), 100.0);
            obj.sld_z.Value = val;
            obj.edt_z.Value = val;
        end

        function setManualPump(obj, u_pct)
            val = min(max(double(u_pct), 0.0), 100.0);
            obj.sld_u_man.Value = val;
            obj.edt_u_man.Value = val;
        end

        function start(obj)
            if obj.is_running
                return;
            end
            obj.target_mode = obj.dd_target.Value;
            obj.control_mode = obj.dd_mode.Value;

            if strcmp(obj.target_mode, 'Planta Real (GUNT RT 010)')
                if GuntRT010Hardware.isRT0X0Running()
                    obj.setStatusBadge('BLOQUEADO: RT0X0 ABIERTO', [0.82 0.18 0.18]);
                    if strcmp(obj.fig.Visible, 'on')
                        uialert(obj.fig, ...
                            'Cierre la aplicacion RT0X0.exe antes de controlar el banco fisico desde MATLAB.', ...
                            'Conflicto de Puerto USB (RT0X0.exe)');
                    end
                    error('GuntRT010ControlPanel:RT0X0Conflict', 'Cierre RT0X0.exe antes de iniciar en vivo.');
                end
                obj.hw = GuntRT010Hardware('DemoMode', false, 'ReadOnly', false, 'HwConfig', obj.hw_cfg);
                [y0, v0, ~] = obj.hw.readLevelCm();
                obj.y_last = y0;
                obj.v_raw_last = v0;
                obj.u_last = 0.0;
                if isempty(obj.log_t)
                    obj.t_offset = 0.0;
                else
                    obj.t_offset = obj.log_t(end) + obj.Ts;
                end
            elseif strcmp(obj.target_mode, 'Demo LabJack (--demo)')
                obj.hw = GuntRT010Hardware('DemoMode', true, 'ReadOnly', false, 'HwConfig', obj.hw_cfg);
                [y0, v0, ~] = obj.hw.readLevelCm();
                obj.y_last = y0;
                obj.v_raw_last = v0;
                obj.u_last = 0.0;
                if isempty(obj.log_t)
                    obj.t_offset = 0.0;
                else
                    obj.t_offset = obj.log_t(end) + obj.Ts;
                end
            else
                obj.clearTraceOnly();
                obj.resetSimulationState();
                obj.t_offset = 0.0;
            end

            obj.e_last = obj.edt_r.Value - obj.y_last;
            obj.seedControllersBumpless(obj.u_last, true);
            obj.t_start_tic = tic;
            obj.is_running = true;

            obj.btn_start.Enable = 'off';
            obj.dd_target.Enable = 'off';
            obj.setStatusBadge('EJECUTANDO', [0.10 0.58 0.28]);
            obj.updateSettlingKPI();

            obj.loop_timer = timer( ...
                'ExecutionMode', 'fixedRate', ...
                'Period', obj.Ts, ...
                'BusyMode', 'drop', ...
                'Name', 'GuntRT010ControlTimer', ...
                'TimerFcn', @(~, ~) obj.onTimerTick());
            start(obj.loop_timer);
        end

        function stop(obj)
            obj.is_running = false;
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
            obj.finalizeCurrentTrial();
            obj.updateComparisonTable();
            obj.updateSettlingKPI();
            if ~isempty(obj.fig) && isvalid(obj.fig)
                obj.btn_start.Enable = 'on';
                obj.dd_target.Enable = 'on';
                if ~contains(obj.lbl_kpi_status.Text, 'INTERLOCK')
                    obj.setStatusBadge('DETENIDO (0 V)', [0.35 0.38 0.42]);
                end
            end
        end

        function stepOnce(obj)
            % Executa un paso sincrono del lazo (util en pruebas deterministas)
            obj.executeControlStep();
        end

        function paths = saveLog(obj, custom_basepath)
            if isempty(obj.log_t)
                error('GuntRT010ControlPanel:EmptyLog', 'No hay datos registrados para guardar.');
            end
            if nargin < 2 || isempty(custom_basepath)
                if ~isfolder(obj.cfg.paths.raw_gunt)
                    mkdir(obj.cfg.paths.raw_gunt);
                end
                stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
                mode_slug = regexprep(lower(obj.control_mode), '[^a-z0-9]+', '_');
                custom_basepath = fullfile(obj.cfg.paths.raw_gunt, sprintf('panel_%s_%s', mode_slug, stamp));
            else
                out_dir = fileparts(custom_basepath);
                if ~isempty(out_dir) && ~isfolder(out_dir)
                    mkdir(out_dir);
                end
            end

            dat_path = [custom_basepath, '.dat'];
            mat_path = [custom_basepath, '.mat'];

            fid = fopen(dat_path, 'w', 'n', 'UTF-8');
            if fid < 0
                error('GuntRT010ControlPanel:FileWrite', 'No se pudo escribir %s', dat_path);
            end
            cl = onCleanup(@() fclose(fid));
            fprintf(fid, 't\tR\tY\tU\tZ\n');
            for k = 1:numel(obj.log_t)
                ln = sprintf('%.2f\t%.2f\t%.2f\t%.1f\t%.1f', ...
                    obj.log_t(k), obj.log_r(k), obj.log_y(k), obj.log_u(k), obj.log_z(k));
                ln = strrep(ln, '.', ',');
                fprintf(fid, '%s\n', ln);
            end
            clear cl;

            log_struct = obj.getLogStruct(); %#ok<NASGU>
            save(mat_path, 'log_struct');

            paths = struct('dat_path', dat_path, 'mat_path', mat_path);
        end

        function clearLog(obj)
            obj.clearTraceOnly();
            if ~obj.is_running
                obj.resetSimulationState();
            end
            obj.updatePlots(true);
        end

        function s = getLogStruct(obj)
            s = struct();
            s.t = obj.log_t(:);
            s.r_cm = obj.log_r(:);
            s.y_cm = obj.log_y(:);
            s.u_pct = obj.log_u(:);
            s.z_pct = obj.log_z(:);
            s.v_raw = obj.log_v(:);
            s.target_mode = obj.target_mode;
            s.control_mode = obj.control_mode;
            s.Ts = obj.Ts;
            s.itae = obj.itae_acc;
            s.u_l2 = sqrt(obj.u_l2_sq_acc);
            s.pid_params = struct('Kp', obj.edt_kp.Value, 'Ki', obj.edt_ki.Value, ...
                'Kd', obj.edt_kd.Value, 'Tf', obj.edt_tf_pid.Value, 'aw_mode', obj.dd_aw.Value);
            s.fis_params = struct('Ge', obj.edt_ge.Value, 'Gde', obj.edt_gde.Value, ...
                'Gu', obj.edt_gu.Value, 'Tf', obj.edt_tf_fis.Value, 'base', obj.dd_fis_base.Value);
            s.p_kc = obj.edt_kc.Value;
            s.trial_history = obj.getTrialHistory();
        end
    end

    %% === Logica interna de control, simulador y graficos ===
    methods (Access = private)
        function onTimerTick(obj)
            if ~obj.is_running || isempty(obj.fig) || ~isvalid(obj.fig)
                return;
            end
            try
                obj.executeControlStep();
            catch ME
                obj.stop();
                obj.setStatusBadge('ERROR EN LAZO', [0.80 0.15 0.15]);
                warning('GuntRT010ControlPanel:TimerError', '%s', ME.message);
            end
        end

        function executeControlStep(obj)
            if obj.is_running && ~isempty(obj.t_start_tic)
                t_now = obj.t_offset + toc(obj.t_start_tic);
            else
                t_now = obj.step_count * obj.Ts;
            end
            obj.step_count = obj.step_count + 1;

            r_now = obj.edt_r.Value;
            z_now = obj.edt_z.Value;
            use_hw = ~strcmp(obj.dd_target.Value, 'Simulador Planta Identificada');

            % 1. Leer nivel actual
            if use_hw
                if isempty(obj.hw) || ~obj.hw.is_open
                    error('GuntRT010ControlPanel:HWClosed', 'Conexion de hardware no abierta.');
                end
                [yk, vk, ~] = obj.hw.readLevelCm();
            else
                yk = obj.sim_h_cm + obj.sim_plant.y0_cm;
                if obj.chk_sim_noise.Value
                    yk = max(yk + obj.sim_plant.sensor_noise_std_cm * local_det_noise(obj.step_count), 0.0);
                end
                vk = (yk - obj.hw_cfg.level_v_to_cm_offset) / obj.hw_cfg.level_v_to_cm_slope;
            end

            % 2. Proteccion por nivel alto en planta real
            if strcmp(obj.dd_target.Value, 'Planta Real (GUNT RT 010)') && yk >= obj.hw_cfg.H_safe_max_cm
                if ~isempty(obj.hw)
                    obj.hw.writeActuators(0.0, 100.0);
                end
                obj.u_last = 0.0;
                obj.y_last = yk;
                obj.v_raw_last = vk;
                obj.appendLog(t_now, r_now, yk, 0.0, 100.0, vk);
                obj.setStatusBadge('INTERLOCK NIVEL ALTO', [0.85 0.12 0.12]);
                obj.stop();
                obj.updatePlots(true);
                return;
            end

            % 3. Calcular ley de control segun modo activo y actualizar medidor de estabilizacion
            mode = obj.dd_mode.Value;
            obj.updateTrialMetrics(t_now, r_now, yk, z_now, mode);
            act = obj.cfg.actuator;
            switch mode
                case 'PID Discreto'
                    pid_p = struct( ...
                        'Kp', obj.edt_kp.Value, ...
                        'Ki', obj.edt_ki.Value, ...
                        'Kd', obj.edt_kd.Value, ...
                        'Tf', obj.edt_tf_pid.Value, ...
                        'aw_mode', obj.dd_aw.Value);
                    [uk, obj.pid_st] = pid_discrete_step(r_now, yk, obj.pid_st, pid_p, obj.Ts, act);

                case 'FIS Mamdani'
                    Tf_f = obj.edt_tf_fis.Value;
                    e = r_now - yk;
                    if Tf_f > 0.0
                        de_f = (Tf_f / (Tf_f + obj.Ts)) * obj.fis_st.de_prev + ...
                               (1.0 / (Tf_f + obj.Ts)) * (e - obj.fis_st.e_prev);
                    else
                        de_f = (e - obj.fis_st.e_prev) / obj.Ts;
                    end
                    du_n = fast_mamdani_eval(obj.edt_ge.Value * e, obj.edt_gde.Value * de_f, obj.fis_cache_active);
                    v = obj.fis_st.u_prev + obj.edt_gu.Value * du_n * obj.Ts;
                    du_max = act.rate_limit_per_s * obj.Ts;
                    v_r = min(max(v, obj.fis_st.u_prev - du_max), obj.fis_st.u_prev + du_max);
                    uk = min(max(v_r, act.u_min), act.u_max);
                    obj.fis_st.e_prev = e;
                    obj.fis_st.de_prev = de_f;
                    obj.fis_st.u_prev = uk;

                case 'Proporcional P'
                    uk = min(max(obj.edt_kc.Value * (r_now - yk), act.u_min), act.u_max);

                case 'Manual (Lazo Abierto)'
                    uk = min(max(obj.edt_u_man.Value, act.u_min), act.u_max);

                otherwise
                    uk = 0.0;
            end

            % 4. Aplicar actuacion y avanzar planta (real o simulada)
            if use_hw
                obj.hw.writeActuators(uk, z_now);
            else
                obj.advanceSimulator(uk, z_now);
            end

            obj.u_last = uk;
            obj.y_last = yk;
            obj.v_raw_last = vk;
            obj.e_last = r_now - yk;
            obj.itae_acc = obj.itae_acc + t_now * abs(obj.e_last) * obj.Ts;
            obj.u_l2_sq_acc = obj.u_l2_sq_acc + obj.Ts * (uk ^ 2);

            obj.appendLog(t_now, r_now, yk, uk, z_now, vk);
            obj.updateKPIs(yk, obj.e_last, uk, z_now, vk);
            obj.updatePlots(false);
        end

        function advanceSimulator(obj, u_cmd, z_cmd)
            obj.sim_u_hist(end + 1, 1) = u_cmd;
            p = obj.sim_plant;
            d_samples = p.tau_delay / obj.Ts;
            k_cur = numel(obj.sim_u_hist);

            u_d1 = local_u_del(obj.sim_u_hist, k_cur, k_cur, d_samples);
            u_dm = local_u_del(obj.sim_u_hist, k_cur, k_cur + 0.5, d_samples);
            u_d2 = local_u_del(obj.sim_u_hist, k_cur, k_cur + 1.0, d_samples);

            xk = [obj.sim_h_cm; obj.sim_q_in];
            k1 = rt010_nonlinear_ode(xk, u_d1, z_cmd, p);
            k2 = rt010_nonlinear_ode(xk + 0.5 * obj.Ts * k1, u_dm, z_cmd, p);
            k3 = rt010_nonlinear_ode(xk + 0.5 * obj.Ts * k2, u_dm, z_cmd, p);
            k4 = rt010_nonlinear_ode(xk + obj.Ts * k3, u_d2, z_cmd, p);
            xn = xk + (obj.Ts / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);

            obj.sim_h_cm = max(min(xn(1), p.H_max_cm), 0.0);
            if p.tau_pump > 1e-4
                obj.sim_q_in = max(xn(2), 0.0);
            else
                obj.sim_q_in = p.k_in * (max(u_d2 - p.u_dead, 0.0) ^ p.gamma_u);
            end
        end

        function resetSimulationState(obj)
            p = obj.sim_plant;
            y0 = 6.0;
            z0 = 50.0;
            u0 = rt010_equilibrium_u(y0, z0, p);
            obj.sim_h_cm = max(y0 - p.y0_cm, 0.0);
            obj.sim_q_in = p.k_in * (max(u0 - p.u_dead, 0.0) ^ p.gamma_u);
            obj.sim_u_hist = u0 * ones(max(1, ceil(p.tau_delay / obj.Ts) + 2), 1);

            obj.y_last = y0;
            obj.v_raw_last = (y0 - obj.hw_cfg.level_v_to_cm_offset) / obj.hw_cfg.level_v_to_cm_slope;
            obj.u_last = u0;
            obj.e_last = obj.edt_r.Value - y0;
            obj.seedControllersBumpless(u0, true);
            obj.updateKPIs(y0, obj.e_last, u0, obj.edt_z.Value, obj.v_raw_last);
        end

        function seedControllersBumpless(obj, u_cur, is_initial)
            if nargin < 3
                is_initial = false;
            end
            obj.pid_st = pid_init_state(u_cur);
            if is_initial
                obj.pid_st.I = u_cur;
                obj.pid_st.e_prev = 0.0;
            else
                obj.pid_st.I = u_cur - obj.edt_kp.Value * obj.e_last;
                obj.pid_st.e_prev = obj.e_last;
            end
            obj.pid_st.D_prev = 0.0;

            obj.fis_st = fis_init_state(u_cur);
            if is_initial
                obj.fis_st.e_prev = 0.0;
            else
                obj.fis_st.e_prev = obj.e_last;
            end
            obj.fis_st.de_prev = 0.0;

            obj.sld_u_man.Value = u_cur;
            obj.edt_u_man.Value = u_cur;
        end

        function appendLog(obj, t_now, r, y, u, z, v)
            obj.log_t(end + 1, 1) = t_now;
            obj.log_r(end + 1, 1) = r;
            obj.log_y(end + 1, 1) = y;
            obj.log_u(end + 1, 1) = u;
            obj.log_z(end + 1, 1) = z;
            obj.log_v(end + 1, 1) = v;
        end

        function onModeChanged(obj)
            obj.control_mode = obj.dd_mode.Value;
            if contains(obj.control_mode, 'PID')
                obj.tab_ctrl.SelectedTab = obj.tab_ctrl.Children(1);
            elseif contains(obj.control_mode, 'FIS')
                obj.tab_ctrl.SelectedTab = obj.tab_ctrl.Children(2);
            elseif contains(obj.control_mode, 'Proporcional')
                obj.tab_ctrl.SelectedTab = obj.tab_ctrl.Children(3);
            end
            obj.seedControllersBumpless(obj.u_last, obj.step_count == 0);
        end

        function onFisBaseChanged(obj)
            if contains(obj.dd_fis_base.Value, 'PSO')
                obj.fis_cache_active = obj.fis_cache_pso;
            else
                obj.fis_cache_active = obj.fis_cache_nom;
            end
        end

        function clearTraceOnly(obj)
            obj.finalizeCurrentTrial();
            obj.updateComparisonTable();
            obj.log_t = [];
            obj.log_r = [];
            obj.log_y = [];
            obj.log_u = [];
            obj.log_z = [];
            obj.log_v = [];
            obj.itae_acc = 0.0;
            obj.u_l2_sq_acc = 0.0;
            obj.step_count = 0;
            obj.t_offset = 0.0;
            obj.last_ev_r = NaN;
            obj.last_ev_z = NaN;
            obj.last_ev_cfg_sig = '';
            obj.ev_marker_t = [];
            obj.settle_marks_id = [];
            obj.settle_marks_t = [];
            obj.settle_marks_y = [];
            obj.settle_marks_ts = [];
            obj.updateSettlingKPI();
            obj.updatePlots(true);
        end

        function cfg_sig = getConfigSignature(obj, mode)
            switch mode
                case 'PID Discreto'
                    cfg_sig = sprintf('PID|%.4f|%.4f|%.4f|%.4f|%s', ...
                        obj.edt_kp.Value, obj.edt_ki.Value, obj.edt_kd.Value, obj.edt_tf_pid.Value, obj.dd_aw.Value);
                case 'FIS Mamdani'
                    cfg_sig = sprintf('FIS|%.4f|%.4f|%.4f|%.4f|%s', ...
                        obj.edt_ge.Value, obj.edt_gde.Value, obj.edt_gu.Value, obj.edt_tf_fis.Value, obj.dd_fis_base.Value);
                case 'Proporcional P'
                    cfg_sig = sprintf('P|%.2f', obj.edt_kc.Value);
                case 'Manual (Lazo Abierto)'
                    cfg_sig = 'MAN';
                otherwise
                    cfg_sig = mode;
            end
        end

        function lbl = getCurrentConfigLabel(obj, mode)
            switch mode
                case 'PID Discreto'
                    kp = obj.edt_kp.Value; ki = obj.edt_ki.Value; kd = obj.edt_kd.Value; tf = obj.edt_tf_pid.Value;
                    fp = obj.frozen_pid;
                    if abs(kp - fp.Kp) < 1e-3 && abs(ki - fp.Ki) < 1e-3 && abs(kd - fp.Kd) < 1e-3 && abs(tf - fp.Tf) < 1e-3 && strcmp(obj.dd_aw.Value, 'backcalc')
                        lbl = 'PID-PSO Optimo';
                    elseif abs(kp - 8.0) < 1e-3 && abs(ki - 0.25) < 1e-3 && abs(kd - 2.0) < 1e-3 && abs(tf - 0.4) < 1e-3 && strcmp(obj.dd_aw.Value, 'backcalc')
                        lbl = 'PID Base';
                    else
                        lbl = sprintf('PID (Kp=%.1f,Ki=%.2f)', kp, ki);
                    end
                case 'FIS Mamdani'
                    ge = obj.edt_ge.Value; gde = obj.edt_gde.Value; gu = obj.edt_gu.Value; tf = obj.edt_tf_fis.Value;
                    ff = obj.frozen_fis;
                    is_pso_base = contains(obj.dd_fis_base.Value, 'PSO');
                    if is_pso_base && abs(ge - ff.Ge) < 1e-3 && abs(gde - ff.Gde) < 1e-3 && abs(gu - ff.Gu) < 1e-2 && abs(tf - ff.Tf) < 1e-3
                        lbl = 'FIS-PSO Optimo';
                    elseif ~is_pso_base && abs(ge - 1.0/6.0) < 1e-3 && abs(gde - 1.0/1.5) < 1e-3 && abs(gu - 12.0) < 1e-2 && abs(tf - 0.4) < 1e-3
                        lbl = 'FIS Nominal';
                    elseif is_pso_base
                        lbl = sprintf('FIS-PSO* (Ge=%.2f,Gu=%.1f)', ge, gu);
                    else
                        lbl = sprintf('FIS-Nom* (Ge=%.2f,Gu=%.1f)', ge, gu);
                    end
                case 'Proporcional P'
                    lbl = sprintf('P (Kc=%.1f)', obj.edt_kc.Value);
                case 'Manual (Lazo Abierto)'
                    lbl = 'Manual';
                otherwise
                    lbl = mode;
            end
        end

        function removeSettlingMarksForId(obj, trial_id)
            if isempty(obj.settle_marks_id)
                return;
            end
            keep = (obj.settle_marks_id ~= trial_id);
            obj.settle_marks_id = obj.settle_marks_id(keep);
            obj.settle_marks_t  = obj.settle_marks_t(keep);
            obj.settle_marks_y  = obj.settle_marks_y(keep);
            obj.settle_marks_ts = obj.settle_marks_ts(keep);
        end

        function finalizeCurrentTrial(obj)
            if isempty(fieldnames(obj.cur_trial))
                return;
            end
            tr = obj.cur_trial;
            if tr.is_manual
                tr.status = 'MANUAL';
            elseif ~tr.settled
                tr.status = 'NO ESTABILIZO';
            else
                tr.status = 'ESTABILIZADO';
            end
            if isempty(obj.trial_history)
                obj.trial_history = tr;
            else
                obj.trial_history(end + 1) = tr;
            end
            obj.cur_trial = struct();
        end

        function updateTrialMetrics(obj, t_now, r_now, yk, z_now, mode)
            cfg_sig = obj.getConfigSignature(mode);
            is_first = isempty(fieldnames(obj.cur_trial));
            ev_step = ~isnan(obj.last_ev_r) && abs(r_now - obj.last_ev_r) >= 0.05;
            ev_dist = ~isnan(obj.last_ev_z) && abs(z_now - obj.last_ev_z) >= 1.0;
            ev_cfg  = ~isempty(obj.last_ev_cfg_sig) && ~strcmp(cfg_sig, obj.last_ev_cfg_sig);

            table_dirty = false;
            if is_first || ev_step || ev_dist || ev_cfg
                if ~is_first
                    obj.finalizeCurrentTrial();
                end
                obj.trial_seq = obj.trial_seq + 1;

                if ev_step
                    ev_type = 'step';
                    ev_desc = sprintf('Escalon %.1f->%.1f cm', obj.last_ev_r, r_now);
                elseif ev_dist
                    ev_type = 'disturbance';
                    ev_desc = sprintf('Pert. Z %.0f->%.0f%%', obj.last_ev_z, z_now);
                elseif ev_cfg
                    ev_type = 'config';
                    ev_desc = 'Cambio Controlador';
                else
                    ev_type = 'step';
                    if abs(r_now - yk) >= 0.5
                        ev_desc = sprintf('Escalon %.1f->%.1f cm', yk, r_now);
                    else
                        ev_desc = sprintf('Inicio (R=%.1f cm)', r_now);
                    end
                end

                is_man = strcmp(mode, 'Manual (Lazo Abierto)');
                tr = struct( ...
                    'id', obj.trial_seq, ...
                    'config_label', obj.getCurrentConfigLabel(mode), ...
                    'event_type', ev_type, ...
                    'event_desc', ev_desc, ...
                    't0', t_now, ...
                    'y0', yk, ...
                    'r_target', r_now, ...
                    'z_target', z_now, ...
                    'tol', max(0.02 * r_now, 0.10), ...
                    'is_manual', is_man, ...
                    'dr', r_now - yk, ...
                    'has_step', abs(r_now - yk) >= 0.5, ...
                    't_prev_tick', t_now, ...
                    'y_prev_tick', yk, ...
                    't10_rel', NaN, ...
                    't90_rel', NaN, ...
                    'tr', NaN, ...
                    'y_min', yk, ...
                    'y_max', yk, ...
                    'mp_pct', 0.0, ...
                    'max_dev_cm', abs(r_now - yk), ...
                    'in_band_since_t', NaN, ...
                    'in_band_y', NaN, ...
                    'in_band_count', 0, ...
                    'settled', false, ...
                    'ts', NaN, ...
                    't_settle_abs', NaN, ...
                    'y_settle', NaN, ...
                    'e_final', r_now - yk, ...
                    't_last', t_now, ...
                    'status', 'MIDIENDO...');
                if is_man
                    tr.status = 'MANUAL';
                end
                obj.cur_trial = tr;

                obj.last_ev_r = r_now;
                obj.last_ev_z = z_now;
                obj.last_ev_cfg_sig = cfg_sig;
                if t_now > 1e-6
                    obj.ev_marker_t(end + 1) = t_now;
                end
                table_dirty = true;
            end

            tr = obj.cur_trial;
            t_rel = t_now - tr.t0;
            e_now = r_now - yk;

            tr.e_final = e_now;
            tr.t_last = t_now;
            tr.y_min = min(tr.y_min, yk);
            tr.y_max = max(tr.y_max, yk);
            tr.max_dev_cm = max(tr.max_dev_cm, abs(e_now));

            if ~tr.is_manual
                if tr.has_step
                    if tr.dr > 0
                        tr.mp_pct = max(0.0, (tr.y_max - tr.r_target) / tr.dr * 100.0);
                    else
                        tr.mp_pct = max(0.0, (tr.r_target - tr.y_min) / abs(tr.dr) * 100.0);
                    end
                    y10 = tr.y0 + 0.10 * tr.dr;
                    y90 = tr.y0 + 0.90 * tr.dr;
                    if tr.dr > 0
                        if isnan(tr.t10_rel) && yk >= y10
                            tr.t10_rel = local_interp_cross(tr.t_prev_tick, tr.y_prev_tick, t_now, yk, y10, tr.t0);
                        end
                        if isnan(tr.t90_rel) && yk >= y90
                            tr.t90_rel = local_interp_cross(tr.t_prev_tick, tr.y_prev_tick, t_now, yk, y90, tr.t0);
                        end
                    else
                        if isnan(tr.t10_rel) && yk <= y10
                            tr.t10_rel = local_interp_cross(tr.t_prev_tick, tr.y_prev_tick, t_now, yk, y10, tr.t0);
                        end
                        if isnan(tr.t90_rel) && yk <= y90
                            tr.t90_rel = local_interp_cross(tr.t_prev_tick, tr.y_prev_tick, t_now, yk, y90, tr.t0);
                        end
                    end
                    if ~isnan(tr.t10_rel) && ~isnan(tr.t90_rel)
                        tr.tr = max(tr.t90_rel - tr.t10_rel, 0.0);
                    end
                end

                if abs(e_now) <= tr.tol
                    if isnan(tr.in_band_since_t)
                        tr.in_band_since_t = t_now;
                        tr.in_band_y = yk;
                        tr.in_band_count = 1;
                    else
                        tr.in_band_count = tr.in_band_count + 1;
                    end
                    if ~tr.settled && ((t_now - tr.in_band_since_t) >= obj.settle_dwell_s - 0.5 * obj.Ts)
                        tr.settled = true;
                        tr.t_settle_abs = tr.in_band_since_t;
                        tr.y_settle = tr.in_band_y;
                        tr.ts = max(tr.in_band_since_t - tr.t0, 0.0);
                        tr.status = 'ESTABILIZADO';
                        obj.removeSettlingMarksForId(tr.id);
                        obj.settle_marks_id(end + 1) = tr.id;
                        obj.settle_marks_t(end + 1)  = tr.t_settle_abs;
                        obj.settle_marks_y(end + 1)  = tr.y_settle;
                        obj.settle_marks_ts(end + 1) = tr.ts;
                        table_dirty = true;
                    end
                else
                    if tr.settled
                        obj.removeSettlingMarksForId(tr.id);
                        tr.settled = false;
                        tr.ts = NaN;
                        tr.t_settle_abs = NaN;
                        tr.y_settle = NaN;
                        tr.status = 'MIDIENDO...';
                        table_dirty = true;
                    end
                    tr.in_band_since_t = NaN;
                    tr.in_band_y = NaN;
                    tr.in_band_count = 0;
                end
            end

            tr.t_prev_tick = t_now;
            tr.y_prev_tick = yk;
            obj.cur_trial = tr;

            if table_dirty || mod(obj.step_count, 2) == 0
                obj.updateComparisonTable();
            end
        end

        function updateSettlingKPI(obj)
            if isempty(obj.lbl_kpi_ts) || ~isvalid(obj.lbl_kpi_ts)
                return;
            end
            if isempty(fieldnames(obj.cur_trial))
                if isempty(obj.trial_history)
                    obj.lbl_kpi_ts.Text = '--';
                    obj.lbl_kpi_ts.FontColor = [0.10, 0.14, 0.20];
                else
                    last_tr = obj.trial_history(end);
                    if last_tr.is_manual
                        obj.lbl_kpi_ts.Text = 'Manual (N/A)';
                        obj.lbl_kpi_ts.FontColor = [0.42, 0.45, 0.50];
                    elseif last_tr.settled
                        obj.lbl_kpi_ts.Text = sprintf('ts = %.1f s (OK)', last_tr.ts);
                        obj.lbl_kpi_ts.FontColor = [0.06, 0.52, 0.22];
                    else
                        obj.lbl_kpi_ts.Text = 'No estabilizo';
                        obj.lbl_kpi_ts.FontColor = [0.65, 0.18, 0.18];
                    end
                end
                return;
            end

            tr = obj.cur_trial;
            if tr.is_manual
                obj.lbl_kpi_ts.Text = 'Manual (N/A)';
                obj.lbl_kpi_ts.FontColor = [0.42, 0.45, 0.50];
            elseif tr.settled
                obj.lbl_kpi_ts.Text = sprintf('ts = %.1f s (OK)', tr.ts);
                obj.lbl_kpi_ts.FontColor = [0.06, 0.52, 0.22];
            elseif ~obj.is_running && obj.step_count == 0
                obj.lbl_kpi_ts.Text = '--';
                obj.lbl_kpi_ts.FontColor = [0.10, 0.14, 0.20];
            else
                t_el = max(tr.t_last - tr.t0, 0.0);
                if ~isnan(tr.in_band_since_t)
                    rem_s = max(obj.settle_dwell_s - (tr.t_last - tr.in_band_since_t), 0.0);
                    obj.lbl_kpi_ts.Text = sprintf('Conf: %.1fs (%.1fs)', t_el, rem_s);
                else
                    obj.lbl_kpi_ts.Text = sprintf('Mid: %.1f s...', t_el);
                end
                obj.lbl_kpi_ts.FontColor = [0.78, 0.42, 0.04];
            end
        end

        function updateComparisonTable(obj)
            if isempty(obj.tbl_history) || ~isvalid(obj.tbl_history)
                return;
            end
            hist = obj.getTrialHistory();
            n = numel(hist);
            if n == 0
                obj.tbl_history.Data = cell(0, 8);
                return;
            end
            rows = cell(n, 8);
            for k = 1:n
                tr = hist(n - k + 1); % mas reciente arriba
                rows{k, 1} = tr.id;
                rows{k, 2} = tr.config_label;
                rows{k, 3} = tr.event_desc;
                if isnan(tr.tr)
                    rows{k, 4} = '--';
                else
                    rows{k, 4} = sprintf('%.1f', tr.tr);
                end
                if tr.is_manual
                    rows{k, 5} = 'N/A';
                elseif tr.settled
                    rows{k, 5} = sprintf('%.1f', tr.ts);
                else
                    rows{k, 5} = sprintf('> %.1f', max(tr.t_last - tr.t0, 0.0));
                end
                if tr.has_step && ~tr.is_manual
                    rows{k, 6} = sprintf('Mp %.1f%%', tr.mp_pct);
                else
                    rows{k, 6} = sprintf('Desv %.2f', tr.max_dev_cm);
                end
                rows{k, 7} = sprintf('%+.2f', tr.e_final);
                rows{k, 8} = tr.status;
            end
            obj.tbl_history.Data = rows;
        end

        function updateKPIs(obj, y, e, u, z, v)
            obj.lbl_kpi_y.Text = sprintf('%.2f cm (%.2f V)', y, v);
            obj.lbl_kpi_e.Text = sprintf('%+.2f cm', e);
            obj.lbl_kpi_u.Text = sprintf('%.1f %%', u);
            obj.lbl_kpi_z.Text = sprintf('%.0f %%', z);
            obj.updateSettlingKPI();
            obj.lbl_kpi_energy.Text = sprintf('%.0f / %.0f', obj.itae_acc, sqrt(obj.u_l2_sq_acc));
        end

        function setStatusBadge(obj, txt, rgb)
            obj.lbl_kpi_status.Text = txt;
            obj.lbl_kpi_status.FontColor = [1 1 1];
            obj.lbl_kpi_status.BackgroundColor = rgb;
        end

        function updatePlots(obj, force_draw)
            if isempty(obj.fig) || ~isvalid(obj.fig)
                return;
            end
            if isempty(obj.log_t)
                set(obj.h_ev_lines,     'XData', NaN, 'YData', NaN);
                set(obj.h_settle_vline, 'XData', NaN, 'YData', NaN);
                set(obj.h_ref_line,     'XData', NaN, 'YData', NaN);
                set(obj.h_band_hi,      'XData', NaN, 'YData', NaN);
                set(obj.h_band_lo,      'XData', NaN, 'YData', NaN);
                set(obj.h_lvl_line,     'XData', NaN, 'YData', NaN);
                set(obj.h_settle_pts,   'XData', NaN, 'YData', NaN);
                set(obj.h_settle_lbl,   'Visible', 'off', 'String', '');
                set(obj.h_u_line,       'XData', NaN, 'YData', NaN);
                set(obj.h_z_line,       'XData', NaN, 'YData', NaN);
                obj.h_tank_water.Position = [0.15, 0.0, 0.70, max(obj.y_last, 0.0)];
                set(obj.h_tank_ref, 'YData', [obj.edt_r.Value, obj.edt_r.Value]);
                drawnow limitrate;
                return;
            end

            t_v = obj.log_t;
            r_v = obj.log_r;
            y_v = obj.log_y;
            u_v = obj.log_u;
            z_v = obj.log_z;

            if obj.chk_window.Value && t_v(end) > 180.0
                mask = t_v >= (t_v(end) - 180.0);
                t_p = t_v(mask); r_p = r_v(mask); y_p = y_v(mask); u_p = u_v(mask); z_p = z_v(mask);
            else
                t_p = t_v; r_p = r_v; y_p = y_v; u_p = u_v; z_p = z_v;
            end

            band_vec = max(0.02 .* r_p, 0.10);
            set(obj.h_ref_line, 'XData', t_p, 'YData', r_p);
            set(obj.h_band_hi,  'XData', t_p, 'YData', r_p + band_vec);
            set(obj.h_band_lo,  'XData', t_p, 'YData', r_p - band_vec);
            set(obj.h_lvl_line, 'XData', t_p, 'YData', y_p);
            set(obj.h_u_line,   'XData', t_p, 'YData', u_p);
            set(obj.h_z_line,   'XData', t_p, 'YData', z_p);

            t_hi = max(t_p(end), 10.0);
            t_lo = max(0.0, t_p(1));
            xlim(obj.ax_level, [t_lo, t_hi]);
            xlim(obj.ax_act,   [t_lo, t_hi]);

            % Lineas verticales de inicio de evento (t0 > 0)
            ev_vis = obj.ev_marker_t(obj.ev_marker_t >= t_lo & obj.ev_marker_t <= t_hi);
            if isempty(ev_vis)
                set(obj.h_ev_lines, 'XData', NaN, 'YData', NaN);
            else
                ne = numel(ev_vis);
                ex = nan(1, 3 * ne);
                ey = nan(1, 3 * ne);
                for i = 1:ne
                    ex(3*i - 2) = ev_vis(i);
                    ex(3*i - 1) = ev_vis(i);
                    ey(3*i - 2) = -1.5;
                    ey(3*i - 1) = 25.0;
                end
                set(obj.h_ev_lines, 'XData', ex, 'YData', ey);
            end

            % Estrellas y caidas verticales de estabilizacion confirmada (ts)
            sm_mask = (obj.settle_marks_t >= t_lo) & (obj.settle_marks_t <= t_hi);
            if ~any(sm_mask)
                set(obj.h_settle_pts,   'XData', NaN, 'YData', NaN);
                set(obj.h_settle_vline, 'XData', NaN, 'YData', NaN);
                set(obj.h_settle_lbl,   'Visible', 'off', 'String', '');
            else
                st_t  = obj.settle_marks_t(sm_mask);
                st_y  = obj.settle_marks_y(sm_mask);
                st_ts = obj.settle_marks_ts(sm_mask);
                ns = numel(st_t);
                vx = nan(1, 3 * ns);
                vy = nan(1, 3 * ns);
                for i = 1:ns
                    vx(3*i - 2) = st_t(i);
                    vx(3*i - 1) = st_t(i);
                    vy(3*i - 2) = 0.0;
                    vy(3*i - 1) = st_y(i);
                end
                set(obj.h_settle_vline, 'XData', vx, 'YData', vy);
                set(obj.h_settle_pts,   'XData', st_t, 'YData', st_y);

                t_last_s  = st_t(end);
                y_last_s  = st_y(end);
                ts_last_s = st_ts(end);
                span_t = max(t_hi - t_lo, 1.0);
                if t_last_s > t_lo + 0.72 * span_t
                    x_txt = t_last_s - 0.015 * span_t;
                    ha = 'right';
                else
                    x_txt = t_last_s + 0.015 * span_t;
                    ha = 'left';
                end
                if y_last_s > 20.5
                    y_txt = y_last_s - 0.5;
                    va = 'top';
                else
                    y_txt = y_last_s + 0.45;
                    va = 'bottom';
                end
                set(obj.h_settle_lbl, 'Position', [x_txt, y_txt, 0], ...
                    'String', sprintf(' ts = %.1f s ', ts_last_s), ...
                    'HorizontalAlignment', ha, 'VerticalAlignment', va, ...
                    'Visible', 'on');
            end

            y_cur = max(min(y_p(end), 25.0), 0.0);
            obj.h_tank_water.Position = [0.15, 0.0, 0.70, y_cur];
            set(obj.h_tank_ref, 'YData', [obj.edt_r.Value, obj.edt_r.Value]);

            if force_draw
                drawnow;
            else
                drawnow limitrate;
            end
        end

        %% === Construccion programatica de la Interfaz (uifigure) ===
        function buildUI(obj, vis)
            obj.fig = uifigure( ...
                'Name', 'GUNT RT 010 - Panel de Control en Tiempo Real (MATLAB)', ...
                'Position', [50, 40, 1300, 760], ...
                'Visible', vis, ...
                'Color', [0.96, 0.97, 0.98], ...
                'CloseRequestFcn', @(~, ~) obj.close());
            try
                obj.fig.Theme = 'light';
            catch
            end

            root_gl = uigridlayout(obj.fig, [1, 2]);
            root_gl.ColumnWidth = {385, '1x'};
            root_gl.Padding = [10, 10, 10, 10];
            root_gl.ColumnSpacing = 12;

            %% --- Columna Izquierda (Controles) ---
            left_gl = uigridlayout(root_gl, [3, 1]);
            left_gl.RowHeight = {165, 250, '1x'};
            left_gl.Padding = [0, 0, 0, 0];
            left_gl.RowSpacing = 8;

            % Panel 1: Conexion y Modo
            p_conn = uipanel(left_gl, 'Title', '1. Conexion, Destino y Modo', 'FontWeight', 'bold');
            g_conn = uigridlayout(p_conn, [4, 2]);
            g_conn.RowHeight = {26, 26, 32, 26};
            g_conn.ColumnWidth = {115, '1x'};
            g_conn.RowSpacing = 5;

            uilabel(g_conn, 'Text', 'Planta / Destino:', 'FontWeight', 'bold');
            obj.dd_target = uidropdown(g_conn, ...
                'Items', {'Simulador Planta Identificada', 'Planta Real (GUNT RT 010)', 'Demo LabJack (--demo)'}, ...
                'Value', 'Simulador Planta Identificada', ...
                'ValueChangedFcn', @(~, ~) obj.setTargetMode(obj.dd_target.Value));

            uilabel(g_conn, 'Text', 'Controlador:', 'FontWeight', 'bold');
            obj.dd_mode = uidropdown(g_conn, ...
                'Items', {'PID Discreto', 'FIS Mamdani', 'Proporcional P', 'Manual (Lazo Abierto)'}, ...
                'Value', 'PID Discreto', ...
                'ValueChangedFcn', @(~, ~) obj.onModeChanged());

            obj.btn_start = uibutton(g_conn, 'Text', 'INICIAR', ...
                'BackgroundColor', [0.12, 0.60, 0.30], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.start());
            obj.btn_stop = uibutton(g_conn, 'Text', 'PARO EMERGENCIA (0 V)', ...
                'BackgroundColor', [0.82, 0.16, 0.16], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.stop());

            obj.btn_save = uibutton(g_conn, 'Text', 'Guardar .dat/.mat', ...
                'ButtonPushedFcn', @(~, ~) obj.onSaveButton());
            obj.btn_clear = uibutton(g_conn, 'Text', 'Limpiar Graficas', ...
                'ButtonPushedFcn', @(~, ~) obj.clearLog());

            % Panel 2: Consigna, Valvula y Manual
            p_sp = uipanel(left_gl, 'Title', '2. Consigna R, Perturbacion Z y Manual', 'FontWeight', 'bold');
            g_sp = uigridlayout(p_sp, [6, 3]);
            g_sp.RowHeight = {34, 24, 34, 24, 34, 28};
            g_sp.ColumnWidth = {95, '1x', 68};
            g_sp.RowSpacing = 3;

            uilabel(g_sp, 'Text', 'Setpoint R [cm]:');
            obj.sld_r = uislider(g_sp, 'Limits', [0, 20], 'Value', 10.0, ...
                'ValueChangedFcn', @(s, ~) obj.syncSliderEdit(s, obj.edt_r), ...
                'ValueChangingFcn', @(~, ev) set(obj.edt_r, 'Value', ev.Value));
            obj.edt_r = uieditfield(g_sp, 'numeric', 'Limits', [0, 20], 'Value', 10.0, ...
                'ValueDisplayFormat', '%.2f', ...
                'ValueChangedFcn', @(e, ~) obj.syncEditSlider(e, obj.sld_r));

            uilabel(g_sp, 'Text', 'Presets R:', 'FontSize', 11);
            g_pr = uigridlayout(g_sp, [1, 4]);
            g_pr.Layout.Column = [2, 3]; g_pr.Padding = [0 0 0 0]; g_pr.ColumnSpacing = 4;
            for val = [6, 9, 12, 15]
                uibutton(g_pr, 'Text', sprintf('%d cm', val), ...
                    'ButtonPushedFcn', @(~, ~) obj.setSetpoint(val));
            end

            uilabel(g_sp, 'Text', 'Valvula Z [%]:');
            obj.sld_z = uislider(g_sp, 'Limits', [0, 100], 'Value', 50.0, ...
                'ValueChangedFcn', @(s, ~) obj.syncSliderEdit(s, obj.edt_z), ...
                'ValueChangingFcn', @(~, ev) set(obj.edt_z, 'Value', ev.Value));
            obj.edt_z = uieditfield(g_sp, 'numeric', 'Limits', [0, 100], 'Value', 50.0, ...
                'ValueDisplayFormat', '%.1f', ...
                'ValueChangedFcn', @(e, ~) obj.syncEditSlider(e, obj.sld_z));

            uilabel(g_sp, 'Text', 'Presets Z:', 'FontSize', 11);
            g_pz = uigridlayout(g_sp, [1, 5]);
            g_pz.Layout.Column = [2, 3]; g_pz.Padding = [0 0 0 0]; g_pz.ColumnSpacing = 3;
            for val = [0, 30, 50, 75, 100]
                uibutton(g_pz, 'Text', sprintf('%d%%', val), ...
                    'ButtonPushedFcn', @(~, ~) obj.setValve(val));
            end

            uilabel(g_sp, 'Text', 'Bomba Man [%]:');
            obj.sld_u_man = uislider(g_sp, 'Limits', [0, 100], 'Value', 0.0, ...
                'ValueChangedFcn', @(s, ~) obj.syncSliderEdit(s, obj.edt_u_man), ...
                'ValueChangingFcn', @(~, ev) set(obj.edt_u_man, 'Value', ev.Value));
            obj.edt_u_man = uieditfield(g_sp, 'numeric', 'Limits', [0, 100], 'Value', 0.0, ...
                'ValueDisplayFormat', '%.1f', ...
                'ValueChangedFcn', @(e, ~) obj.syncEditSlider(e, obj.sld_u_man));

            g_r6 = uigridlayout(g_sp, [1, 3]);
            g_r6.Layout.Column = [1, 3];
            g_r6.ColumnWidth = {'1.5x', '1x', '0.9x'};
            g_r6.Padding = [0, 0, 0, 0];
            g_r6.ColumnSpacing = 5;
            uibutton(g_r6, 'Text', 'Drenar (U=0%, Z=100%)', ...
                'BackgroundColor', [0.95, 0.85, 0.65], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.onDrainTank());
            obj.chk_window = uicheckbox(g_r6, 'Text', 'Ventana 180s', 'Value', true);
            obj.chk_sim_noise = uicheckbox(g_r6, 'Text', 'Ruido Sim', 'Value', true);

            % Panel 3: Parametros del Controlador (Pestanias en vivo)
            p_par = uipanel(left_gl, 'Title', '3. Parametros del Controlador (En Vivo)', 'FontWeight', 'bold');
            g_par = uigridlayout(p_par, [1, 1]);
            g_par.Padding = [4, 4, 4, 4];
            obj.tab_ctrl = uitabgroup(g_par);

            % Tab PID
            t_pid = uitab(obj.tab_ctrl, 'Title', 'PID');
            g_pid = uigridlayout(t_pid, [6, 2]);
            g_pid.RowHeight = {28, 28, 28, 28, 28, 30};
            g_pid.ColumnWidth = {145, '1x'};
            g_pid.RowSpacing = 5;

            uilabel(g_pid, 'Text', 'Ganancia Kp:');
            obj.edt_kp = uieditfield(g_pid, 'numeric', 'Limits', [0, 100], 'Value', 19.1601, 'ValueDisplayFormat', '%.4f');
            uilabel(g_pid, 'Text', 'Integral Ki [1/s]:');
            obj.edt_ki = uieditfield(g_pid, 'numeric', 'Limits', [0, 20], 'Value', 0.4016, 'ValueDisplayFormat', '%.4f');
            uilabel(g_pid, 'Text', 'Derivativa Kd [s]:');
            obj.edt_kd = uieditfield(g_pid, 'numeric', 'Limits', [0, 50], 'Value', 0.1812, 'ValueDisplayFormat', '%.4f');
            uilabel(g_pid, 'Text', 'Filtro Tf [s]:');
            obj.edt_tf_pid = uieditfield(g_pid, 'numeric', 'Limits', [0, 10], 'Value', 1.6079, 'ValueDisplayFormat', '%.4f');
            uilabel(g_pid, 'Text', 'Anti-Windup:');
            obj.dd_aw = uidropdown(g_pid, 'Items', {'backcalc', 'clamping', 'none'}, 'Value', 'backcalc');

            uibutton(g_pid, 'Text', 'Cargar PID-PSO Optimo', ...
                'BackgroundColor', [0.16, 0.46, 0.78], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.loadPidPsoPreset(true));
            uibutton(g_pid, 'Text', 'Cargar PID Base', ...
                'ButtonPushedFcn', @(~, ~) obj.loadPidBasePreset(true));

            % Tab FIS Mamdani
            t_fis = uitab(obj.tab_ctrl, 'Title', 'FIS Mamdani');
            g_fis = uigridlayout(t_fis, [6, 2]);
            g_fis.RowHeight = {28, 28, 28, 28, 28, 30};
            g_fis.ColumnWidth = {145, '1x'};
            g_fis.RowSpacing = 5;

            uilabel(g_fis, 'Text', 'Escala Error Ge:');
            obj.edt_ge = uieditfield(g_fis, 'numeric', 'Limits', [0.001, 10], 'Value', 0.2428, 'ValueDisplayFormat', '%.4f');
            uilabel(g_fis, 'Text', 'Escala dError Gde:');
            obj.edt_gde = uieditfield(g_fis, 'numeric', 'Limits', [0.001, 20], 'Value', 0.5325, 'ValueDisplayFormat', '%.4f');
            uilabel(g_fis, 'Text', 'Ganancia Salida Gu:');
            obj.edt_gu = uieditfield(g_fis, 'numeric', 'Limits', [0.1, 200], 'Value', 48.2148, 'ValueDisplayFormat', '%.4f');
            uilabel(g_fis, 'Text', 'Filtro Tf [s]:');
            obj.edt_tf_fis = uieditfield(g_fis, 'numeric', 'Limits', [0, 10], 'Value', 0.2000, 'ValueDisplayFormat', '%.4f');
            uilabel(g_fis, 'Text', 'Base de Membresias:');
            obj.dd_fis_base = uidropdown(g_fis, 'Items', {'FIS-PSO Optimo (Fase 2)', 'FIS Nominal (Fase 1)'}, ...
                'Value', 'FIS-PSO Optimo (Fase 2)', 'ValueChangedFcn', @(~, ~) obj.onFisBaseChanged());

            uibutton(g_fis, 'Text', 'Cargar FIS-PSO Optimo', ...
                'BackgroundColor', [0.82, 0.30, 0.14], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.loadFisPsoPreset(true));
            uibutton(g_fis, 'Text', 'Cargar FIS Nominal', ...
                'ButtonPushedFcn', @(~, ~) obj.loadFisNominalPreset(true));

            % Tab Proporcional P
            t_p = uitab(obj.tab_ctrl, 'Title', 'P');
            g_p = uigridlayout(t_p, [3, 2]);
            g_p.RowHeight = {30, 30, '1x'};
            g_p.ColumnWidth = {145, '1x'};
            uilabel(g_p, 'Text', 'Ganancia Kc:');
            obj.edt_kc = uieditfield(g_p, 'numeric', 'Limits', [0, 100], 'Value', 15.0, 'ValueDisplayFormat', '%.2f');
            uibutton(g_p, 'Text', 'Kc = 10 (Sebastian)', 'ButtonPushedFcn', @(~, ~) obj.onPresetPButton(10.0));
            uibutton(g_p, 'Text', 'Kc = 15 (Sebastian)', 'ButtonPushedFcn', @(~, ~) obj.onPresetPButton(15.0));

            %% --- Columna Derecha (KPIs + Graficas + Tanque + Comparador) ---
            right_gl = uigridlayout(root_gl, [3, 1]);
            right_gl.RowHeight = {60, '1x', 158};
            right_gl.Padding = [0, 0, 0, 0];
            right_gl.RowSpacing = 8;

            % Franja superior de KPIs (7 tarjetas)
            kpi_gl = uigridlayout(right_gl, [1, 7]);
            kpi_gl.ColumnWidth = {'1.25x', '0.85x', '0.85x', '0.80x', '1.35x', '1.00x', '1.25x'};
            kpi_gl.Padding = [0, 0, 0, 0];
            kpi_gl.ColumnSpacing = 5;

            obj.lbl_kpi_y      = local_kpi_card(kpi_gl, 'Nivel Y (AI0)', '6.00 cm');
            obj.lbl_kpi_e      = local_kpi_card(kpi_gl, 'Error (R - Y)', '+0.00 cm');
            obj.lbl_kpi_u      = local_kpi_card(kpi_gl, 'Bomba U (AO0)', '0.0 %');
            obj.lbl_kpi_z      = local_kpi_card(kpi_gl, 'Valvula Z (AO1)', '50 %');
            obj.lbl_kpi_ts     = local_kpi_card(kpi_gl, 'Estabilizacion ts', '--');
            obj.lbl_kpi_energy = local_kpi_card(kpi_gl, 'ITAE / ||u||_L2', '0 / 0');

            p_st = uipanel(kpi_gl, 'Title', 'Estado del Lazo', 'FontSize', 10, 'FontWeight', 'bold');
            g_st = uigridlayout(p_st, [1, 1]); g_st.Padding = [4, 2, 4, 4];
            obj.lbl_kpi_status = uilabel(g_st, 'Text', 'DETENIDO (0 V)', ...
                'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'FontSize', 11, ...
                'FontColor', [1 1 1], 'BackgroundColor', [0.35, 0.38, 0.42]);

            % Area central de graficas + columna visual del tanque
            viz_gl = uigridlayout(right_gl, [1, 2]);
            viz_gl.ColumnWidth = {'1x', 135};
            viz_gl.Padding = [0, 0, 0, 0];
            viz_gl.ColumnSpacing = 8;

            plots_gl = uigridlayout(viz_gl, [2, 1]);
            plots_gl.RowHeight = {'1.25x', '1x'};
            plots_gl.Padding = [0, 0, 0, 0];
            plots_gl.RowSpacing = 6;

            obj.ax_level = uiaxes(plots_gl);
            title(obj.ax_level, 'Seguimiento de Nivel y Banda \pm 2%');
            ylabel(obj.ax_level, 'Nivel [cm]');
            ylim(obj.ax_level, [-1.5, 25.5]);
            grid(obj.ax_level, 'on');
            hold(obj.ax_level, 'on');
            yline(obj.ax_level, obj.hw_cfg.H_safe_max_cm, 'r--', 'LineWidth', 1.1, 'DisplayName', 'Seguridad 24 cm');
            obj.h_ev_lines     = plot(obj.ax_level, NaN, NaN, '--', 'Color', [0.65, 0.65, 0.68], 'LineWidth', 1.0, 'HandleVisibility', 'off');
            obj.h_settle_vline = plot(obj.ax_level, NaN, NaN, ':', 'Color', [0.06, 0.56, 0.24], 'LineWidth', 1.3, 'HandleVisibility', 'off');
            obj.h_band_hi      = plot(obj.ax_level, NaN, NaN, ':', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off');
            obj.h_band_lo      = plot(obj.ax_level, NaN, NaN, ':', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off');
            obj.h_ref_line     = plot(obj.ax_level, NaN, NaN, 'k--', 'LineWidth', 1.4, 'DisplayName', 'Referencia R');
            obj.h_lvl_line     = plot(obj.ax_level, NaN, NaN, 'Color', [0.10, 0.44, 0.80], 'LineWidth', 1.8, 'DisplayName', 'Nivel Y');
            obj.h_settle_pts   = plot(obj.ax_level, NaN, NaN, 'p', 'MarkerSize', 10, ...
                'MarkerFaceColor', [0.08, 0.68, 0.30], 'MarkerEdgeColor', [0.03, 0.36, 0.14], ...
                'LineStyle', 'none', 'DisplayName', 'Estabilizado (ts)');
            obj.h_settle_lbl   = text(obj.ax_level, NaN, NaN, '', 'Visible', 'off', ...
                'Color', [0.04, 0.42, 0.16], 'FontWeight', 'bold', 'FontSize', 9.5, ...
                'BackgroundColor', [0.92, 0.99, 0.94], 'EdgeColor', [0.10, 0.58, 0.28], 'Margin', 2);
            legend(obj.ax_level, 'Location', 'northwest', 'NumColumns', 4);

            obj.ax_act = uiaxes(plots_gl);
            title(obj.ax_act, 'Senales de Actuadores (Bomba AO0 y Valvula AO1)');
            ylabel(obj.ax_act, 'Porcentaje [%]');
            xlabel(obj.ax_act, 'Tiempo [s]');
            ylim(obj.ax_act, [-5, 105]);
            grid(obj.ax_act, 'on');
            hold(obj.ax_act, 'on');
            obj.h_u_line = plot(obj.ax_act, NaN, NaN, 'Color', [0.85, 0.22, 0.12], 'LineWidth', 1.6, 'DisplayName', 'Bomba U [%]');
            obj.h_z_line = stairs(obj.ax_act, NaN, NaN, 'Color', [0.10, 0.58, 0.28], 'LineWidth', 1.4, 'DisplayName', 'Valvula Z [%]');
            legend(obj.ax_act, 'Location', 'northeast', 'NumColumns', 2);

            % Columna visual animada del tanque
            obj.ax_tank = uiaxes(viz_gl);
            title(obj.ax_tank, 'Tanque RT 010');
            ylabel(obj.ax_tank, 'Altura [cm]');
            xlim(obj.ax_tank, [0, 1]);
            ylim(obj.ax_tank, [0, 25]);
            set(obj.ax_tank, 'XTick', []);
            grid(obj.ax_tank, 'on');
            hold(obj.ax_tank, 'on');
            rectangle(obj.ax_tank, 'Position', [0.15, 0.0, 0.70, 25.0], ...
                'EdgeColor', [0.25 0.25 0.25], 'LineWidth', 1.5, 'FaceColor', [0.97 0.98 1.0]);
            obj.h_tank_water = rectangle(obj.ax_tank, 'Position', [0.15, 0.0, 0.70, 6.0], ...
                'EdgeColor', 'none', 'FaceColor', [0.20, 0.58, 0.90]);
            obj.h_tank_ref = plot(obj.ax_tank, [0.08, 0.92], [10.0, 10.0], 'r--', 'LineWidth', 2.0);
            yline(obj.ax_tank, obj.hw_cfg.H_safe_max_cm, 'r:', 'LineWidth', 1.2);

            % Panel inferior: Historial y comparador de estabilizacion
            p_cmp = uipanel(right_gl, 'Title', 'Historial y Comparador de Estabilizacion (banda ±2%, 2.0 s)', 'FontWeight', 'bold');
            g_cmp = uigridlayout(p_cmp, [2, 1]);
            g_cmp.RowHeight = {26, '1x'};
            g_cmp.Padding = [6, 4, 6, 4];
            g_cmp.RowSpacing = 4;

            g_cbar = uigridlayout(g_cmp, [1, 3]);
            g_cbar.ColumnWidth = {'1x', 190, 110};
            g_cbar.Padding = [0, 0, 0, 0];
            g_cbar.ColumnSpacing = 6;
            uilabel(g_cbar, 'Text', 'Cambia modo, preset, R o Z para medir y comparar automaticamente', ...
                'FontSize', 11, 'FontColor', [0.32, 0.36, 0.42]);
            obj.btn_bench = uibutton(g_cbar, 'Text', 'Probar Escalon (6->11 cm)', ...
                'BackgroundColor', [0.16, 0.46, 0.78], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) obj.runBenchmarkStep(true));
            obj.btn_clear_tbl = uibutton(g_cbar, 'Text', 'Limpiar Tabla', ...
                'ButtonPushedFcn', @(~, ~) obj.clearHistory());

            obj.tbl_history = uitable(g_cmp, ...
                'ColumnName', {'#', 'Configuracion', 'Evento', 'Reac. tr [s]', 'Estab. ts [s]', 'Mp / Desv.', 'Error [cm]', 'Estado'}, ...
                'ColumnWidth', {34, '1x', '1x', 82, 88, 90, 80, 112}, ...
                'ColumnEditable', false, ...
                'RowName', {}, ...
                'Data', cell(0, 8));
        end

        function syncSliderEdit(obj, sld, edt)
            edt.Value = sld.Value;
        end

        function syncEditSlider(obj, edt, sld)
            sld.Value = min(max(edt.Value, sld.Limits(1)), sld.Limits(2));
        end

        function onDrainTank(obj)
            obj.setControlMode('Manual (Lazo Abierto)');
            obj.setManualPump(0.0);
            obj.setValve(100.0);
        end

        function onPresetPButton(obj, kc_val)
            obj.edt_kc.Value = kc_val;
            if ~strcmp(obj.dd_mode.Value, 'Proporcional P')
                obj.setControlMode('Proporcional P');
            end
        end

        function onSaveButton(obj)
            if isempty(obj.log_t)
                uialert(obj.fig, 'No hay muestras registradas para guardar.', 'Sin datos');
                return;
            end
            paths = obj.saveLog();
            uialert(obj.fig, sprintf('Registro guardado:\n%s', paths.dat_path), 'Guardado Exitoso', 'Icon', 'success');
        end
    end
end

function lbl = local_kpi_card(parent_gl, title_str, init_val)
p = uipanel(parent_gl, 'Title', title_str, 'FontSize', 10, 'FontWeight', 'bold', 'BackgroundColor', [1 1 1]);
g = uigridlayout(p, [1, 1]); g.Padding = [4, 2, 4, 4];
lbl = uilabel(g, 'Text', init_val, 'HorizontalAlignment', 'center', ...
    'FontSize', 12, 'FontWeight', 'bold', 'FontColor', [0.10, 0.14, 0.20]);
end

function t_rel = local_interp_cross(t1, y1, t2, y2, y_target, t0)
if abs(y2 - y1) > 1e-9 && t2 > t1
    frac = min(max((y_target - y1) / (y2 - y1), 0.0), 1.0);
    t_abs = t1 + frac * (t2 - t1);
else
    t_abs = t2;
end
t_rel = max(t_abs - t0, 0.0);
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

function n = local_det_noise(k)
% Ruido deterministico pseudo-aleatorio ligero sin alterar rng global
n = sin(12.9898 * k + 78.233) * 0.65 + cos(43.123 * k) * 0.35;
end
