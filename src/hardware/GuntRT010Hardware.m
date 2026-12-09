classdef GuntRT010Hardware < handle
% GUNTRT010HARDWARE Controlador MATLAB 64-bit para GUNT RT 010 via LabJack U12.
%   Establece un puente IPC seguro con u12_bridge.exe (32-bit x86) sobre la
%   libreria oficial ljackuw.dll, con proteccion contra conflicto de RT0X0.exe,
%   limites de voltaje [0, 5] V, modo solo lectura y apagado seguro automatico.

    properties (SetAccess = private)
        demo_mode logical = false
        read_only logical = false
        hw_cfg struct
        is_open logical = false
        last_u_pct double = 0.0
        last_z_pct double = 0.0
        banner char = ''
    end

    properties (Access = private)
        proc
        stdin_writer
        stdout_reader
    end

    methods (Static)
        function tf = isRT0X0Running()
            procs = System.Diagnostics.Process.GetProcessesByName('RT0X0');
            tf = (procs.Length > 0);
        end
    end

    methods
        function obj = GuntRT010Hardware(varargin)
            p = inputParser;
            addParameter(p, 'DemoMode', false, @islogical);
            addParameter(p, 'ReadOnly', false, @islogical);
            addParameter(p, 'AllowWithRT0X0', false, @islogical);
            addParameter(p, 'DeviceId', -1, @(x) isnumeric(x) && isscalar(x));
            addParameter(p, 'HwConfig', [], @(x) isempty(x) || isstruct(x));
            parse(p, varargin{:});
            opts = p.Results;

            obj.demo_mode = opts.DemoMode;
            obj.read_only = opts.ReadOnly;
            if isempty(opts.HwConfig)
                obj.hw_cfg = rt010_hw_config();
            else
                obj.hw_cfg = opts.HwConfig;
            end

            if ~obj.demo_mode && ~obj.read_only && ~opts.AllowWithRT0X0 && GuntRT010Hardware.isRT0X0Running()
                error('GuntRT010Hardware:RT0X0Conflict', ...
                    ['El software RT0X0.exe esta abierto actualmente. Para evitar conflicto de ', ...
                     'control sobre los actuadores (AO0/AO1), cierre RT0X0.exe antes de ', ...
                     'ejecutar control en vivo desde MATLAB.']);
            end

            if ~isfile(obj.hw_cfg.bridge_exe)
                error('GuntRT010Hardware:BridgeMissing', ...
                    'No se encontro u12_bridge.exe en: %s. Compile con build_u12_bridge.ps1.', ...
                    obj.hw_cfg.bridge_exe);
            end

            args = '';
            if obj.demo_mode
                args = [args, '--demo '];
            end
            if obj.read_only
                args = [args, '--read-only '];
            end
            args = [args, sprintf('--id %d --watchdog-ms %d --dll-dir "%s"', ...
                round(opts.DeviceId), round(obj.hw_cfg.watchdog_ms), obj.hw_cfg.dll_dir)];

            ps = System.Diagnostics.Process();
            ps.StartInfo.FileName = obj.hw_cfg.bridge_exe;
            ps.StartInfo.Arguments = strtrim(args);
            ps.StartInfo.UseShellExecute = false;
            ps.StartInfo.CreateNoWindow = true;
            ps.StartInfo.RedirectStandardInput = true;
            ps.StartInfo.RedirectStandardOutput = true;
            ps.StartInfo.RedirectStandardError = true;

            started = ps.Start();
            if ~started
                error('GuntRT010Hardware:StartFailed', 'No se pudo iniciar u12_bridge.exe');
            end

            obj.proc = ps;
            obj.stdin_writer = ps.StandardInput;
            obj.stdout_reader = ps.StandardOutput;
            obj.is_open = true;

            try
                ready_line = obj.readResponseLine();
                if ~startsWith(ready_line, 'READY')
                    error('GuntRT010Hardware:BadBanner', 'Respuesta inicial inesperada: %s', ready_line);
                end
                obj.banner = ready_line;
            catch ME
                obj.close();
                rethrow(ME);
            end
        end

        function info = getInfo(obj)
            resp = obj.sendCommand('INFO');
            info = struct();
            info.raw = resp;
            info.drv = local_extract_num(resp, 'drv');
            info.fw = local_extract_num(resp, 'fw');
            info.count = local_extract_num(resp, 'count');
            info.id = local_extract_num(resp, 'id');
            info.serial = local_extract_num(resp, 'serial');
            info.demo = local_extract_num(resp, 'demo');
        end

        function scan = scanAllChannels(obj)
            resp = obj.sendCommand('SCAN');
            tok_ai = regexp(resp, 'ai=([^\s]+)', 'tokens', 'once');
            if isempty(tok_ai)
                error('GuntRT010Hardware:ParseError', 'No se pudo parsear SCAN: %s', resp);
            end
            parts = strsplit(tok_ai{1}, ',');
            scan = struct();
            scan.ai_v = str2double(parts);
            scan.io_bits = local_extract_num(resp, 'io');
            scan.d_bits = local_extract_num(resp, 'd');
            scan.overvoltage = local_extract_num(resp, 'ov');
            scan.id = local_extract_num(resp, 'id');
            scan.raw = resp;
        end

        function [y_cm, v_raw, ov] = readLevelCm(obj)
            cmd = sprintf('READ %d %d', obj.hw_cfg.ai_level_ch, obj.hw_cfg.ai_gain);
            resp = obj.sendCommand(cmd);
            v_raw = local_extract_num(resp, 'v');
            ov = local_extract_num(resp, 'ov');
            y_cm = obj.hw_cfg.level_v_to_cm_slope * v_raw + obj.hw_cfg.level_v_to_cm_offset;
        end

        function writeActuators(obj, u_pump_pct, z_valve_pct)
            if obj.read_only
                error('GuntRT010Hardware:ReadOnly', ...
                    'Instancia en modo solo lectura: escritura de actuadores bloqueada.');
            end
            u_clamped = min(max(double(u_pump_pct), 0.0), 100.0);
            z_clamped = min(max(double(z_valve_pct), 0.0), 100.0);

            v_pump = (u_clamped / 100.0) * obj.hw_cfg.ao_max_v;
            v_valve = (z_clamped / 100.0) * obj.hw_cfg.ao_max_v;

            ao = [0.0, 0.0];
            ao(obj.hw_cfg.ao_pump_ch + 1) = v_pump;
            ao(obj.hw_cfg.ao_valve_ch + 1) = v_valve;

            obj.writeRawVolts(ao(1), ao(2));
            obj.last_u_pct = u_clamped;
            obj.last_z_pct = z_clamped;
        end

        function writeRawVolts(obj, ao0_v, ao1_v)
            if obj.read_only
                error('GuntRT010Hardware:ReadOnly', ...
                    'Instancia en modo solo lectura: escritura DAC bloqueada.');
            end
            ao0 = min(max(double(ao0_v), obj.hw_cfg.ao_min_v), obj.hw_cfg.ao_max_v);
            ao1 = min(max(double(ao1_v), obj.hw_cfg.ao_min_v), obj.hw_cfg.ao_max_v);
            cmd = sprintf('WRITE %.5f %.5f', ao0, ao1);
            obj.sendCommand(cmd);
        end

        function safeStop(obj)
            if ~obj.is_open || obj.read_only
                return;
            end
            try
                obj.sendCommand('ZERO');
                obj.last_u_pct = 0.0;
                obj.last_z_pct = 0.0;
            catch
                % No lanzar excepciones durante apagado de seguridad
            end
        end

        function close(obj)
            if ~obj.is_open
                return;
            end
            obj.is_open = false;
            try
                if ~obj.read_only
                    obj.stdin_writer.WriteLine('ZERO');
                    obj.stdin_writer.Flush();
                    try
                        obj.readResponseLine();
                    catch
                    end
                end
                obj.stdin_writer.WriteLine('QUIT');
                obj.stdin_writer.Flush();
                obj.stdin_writer.Close();
            catch
            end

            try
                if ~isempty(obj.proc) && ~obj.proc.HasExited
                    exited = obj.proc.WaitForExit(1500);
                    if ~exited
                        obj.proc.Kill();
                    end
                end
                if ~isempty(obj.proc)
                    obj.proc.Dispose();
                end
            catch
            end
            obj.last_u_pct = 0.0;
            obj.last_z_pct = 0.0;
        end

        function delete(obj)
            obj.close();
        end
    end

    methods (Access = private)
        function resp = sendCommand(obj, cmd_str)
            if ~obj.is_open
                error('GuntRT010Hardware:Closed', 'La conexion con u12_bridge esta cerrada.');
            end
            obj.stdin_writer.WriteLine(cmd_str);
            obj.stdin_writer.Flush();
            resp = obj.readResponseLine();
            if startsWith(resp, 'ERR')
                error('GuntRT010Hardware:BridgeError', 'Fallo en u12_bridge (%s): %s', cmd_str, resp);
            end
        end

        function line = readResponseLine(obj)
            raw_line = obj.stdout_reader.ReadLine();
            if isempty(raw_line)
                err_extra = '';
                try
                    err_extra = char(obj.proc.StandardError.ReadToEnd());
                catch
                end
                error('GuntRT010Hardware:EOF', 'u12_bridge cerro la comunicacion inesperadamente. %s', err_extra);
            end
            line = strtrim(char(raw_line));
        end
    end
end

function val = local_extract_num(str, key)
tok = regexp(str, [key, '=([-+0-9.eE]+)'], 'tokens', 'once');
if isempty(tok)
    val = NaN;
else
    val = str2double(tok{1});
end
end
