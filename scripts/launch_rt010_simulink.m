function launch_rt010_simulink(model_idx)
% LAUNCH_RT010_SIMULINK Abre los modelos en bloques Simulink del proyecto RT 010.
%   launch_rt010_simulink()     % Abre el Comparador Maestro (Modelo 4)
%   launch_rt010_simulink(1..4) % Abre un modelo especifico (1..4)

if nargin < 1 || isempty(model_idx)
    model_idx = 4;
end

this_dir = fileparts(mfilename('fullpath'));
root_dir = fileparts(this_dir);
addpath(genpath(root_dir));

init_rt010_simulink_workspace(false);

models = { ...
    'RT010_01_Planta_y_Validacion', ...
    'RT010_02_Control_PID_y_Sisotool', ...
    'RT010_03_Control_Difuso_Mamdani', ...
    'RT010_04_Comparador_Maestro_Fases'};

assert(ismember(model_idx, 1:4), 'launch_rt010_simulink:BadIndex', ...
    'Seleccione un indice de modelo entre 1 y 4.');

sim_dir = fullfile(root_dir, 'simulink');
missing = false;
for k = 1:numel(models)
    if ~isfile(fullfile(sim_dir, [models{k}, '.slx']))
        missing = true;
        break;
    end
end
if missing
    build_rt010_simulink_suite();
end

mdl = models{model_idx};
open_system(fullfile(sim_dir, [mdl, '.slx']));

fprintf('\n====================================================================\n');
fprintf(' SUITE SIMULINK GUNT RT 010 ABIERTA (%s.slx)\n', mdl);
fprintf('====================================================================\n');
for k = 1:numel(models)
    mark = ' ';
    if k == model_idx, mark = '>'; end
    fprintf('  %s [%d] %s.slx\n', mark, k, models{k});
end
fprintf('--------------------------------------------------------------------\n');
fprintf('  Para sintonizar con herramientas nativas y comparar en Simulink:\n');
fprintf('    launch_rt010_sisotool(''OP2'', ''continuous'', ''sisotool'')\n');
fprintf('    launch_rt010_sisotool(''OP2'', ''discrete'',   ''pidtuner'')\n');
fprintf('    apply_sisotool_to_simulink(C, true)\n');
fprintf('====================================================================\n\n');
end
