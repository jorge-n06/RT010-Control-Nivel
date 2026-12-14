function launch_rt010_sisotool(op_point, domain, tool_name)
% LAUNCH_RT010_SISOTOOL Abre sisotool (controlSystemDesigner) o pidTuner sobre la planta RT 010.
%   launch_rt010_sisotool()                           % OP2 (9 cm), continuo (Pade 2), sisotool
%   launch_rt010_sisotool('OP1', 'discrete')          % OP1 (6 cm), discreto Ts=0.2 s
%   launch_rt010_sisotool('OP2', 'discrete', 'pidtuner')

if nargin < 1 || isempty(op_point)
    op_point = 'OP2';
end
if nargin < 2 || isempty(domain)
    domain = 'continuous';
end
if nargin < 3 || isempty(tool_name)
    tool_name = 'sisotool';
end

this_dir = fileparts(mfilename('fullpath'));
root_dir = fileparts(this_dir);
addpath(genpath(root_dir));

ws = init_rt010_simulink_workspace(false);

op_key = upper(strtrim(char(op_point)));
dom_key = lower(strtrim(char(domain)));
tool_key = lower(strtrim(char(tool_name)));

switch op_key
    case 'OP1'
        G_pade = ws.G_op1_pade;
        G_disc = ws.G_op1_d;
        desc_op = 'OP1 (6.0 cm, Z = 50%)';
    case 'OP2'
        G_pade = ws.G_op2_pade;
        G_disc = ws.G_op2_d;
        desc_op = 'OP2 (9.0 cm, Z = 50%)';
    case 'OP3'
        G_pade = ws.G_op3_pade;
        G_disc = ws.G_op3_d;
        desc_op = 'OP3 (15.0 cm, Z = 50%)';
    otherwise
        error('launch_rt010_sisotool:BadOP', 'Punto de operacion invalido (%s). Use OP1, OP2 o OP3.', op_key);
end

switch dom_key
    case {'continuous', 'continuo', 'c'}
        G = G_pade;
        C0 = pid(ws.Kp, ws.Ki, ws.Kd, ws.Tf);
        desc_dom = 'Continuo (FOPTD con aproximacion Pade orden 2 para Lugar de Raices)';
    case {'discrete', 'discreto', 'd'}
        G = G_disc;
        C0 = ws.C_pid_pso_d;
        desc_dom = sprintf('Discreto (Ts = %.2f s, ZOH)', ws.Ts);
    otherwise
        error('launch_rt010_sisotool:BadDomain', 'Dominio invalido (%s). Use continuous o discrete.', dom_key);
end

fprintf('\n====================================================================\n');
fprintf(' SINTONIZACION NATIVA RT 010: %s | %s\n', upper(tool_key), desc_op);
fprintf('   Planta : K = %.4f cm/%% | Tp = %.2f s | tau_eff = %.3f s\n', ...
    eval(sprintf('ws.lin_%s.K', lower(op_key))), ...
    eval(sprintf('ws.lin_%s.Tp', lower(op_key))), ...
    eval(sprintf('ws.lin_%s.tau_eff', lower(op_key))));
fprintf('   Modelo : %s\n', desc_dom);
fprintf('====================================================================\n');
fprintf('  Flujo recomendado:\n');
fprintf('    1. Ajusta polos/ceros o ancho de banda graficamente en la ventana.\n');
fprintf('    2. Exporta tu controlador al Workspace (ej. como variable C).\n');
fprintf('    3. En Command Window ejecuta: apply_sisotool_to_simulink(C, true)\n');
fprintf('       para inyectar C en Simulink y compararlo frente a PID-PSO y FIS-PSO.\n\n');

switch tool_key
    case {'sisotool', 'controlsystemdesigner'}
        controlSystemDesigner({'rlocus', 'bode'}, G, C0);
    case 'pidtuner'
        pidTuner(G, C0);
    otherwise
        error('launch_rt010_sisotool:BadTool', 'Herramienta invalida (%s). Use sisotool o pidtuner.', tool_key);
end
end
