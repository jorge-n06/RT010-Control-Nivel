function app = launch_rt010_calibrator()
% LAUNCH_RT010_CALIBRATOR Abre el calibrador interactivo de GUNT RT 010.
%   app = launch_rt010_calibrator()

this_dir = fileparts(mfilename('fullpath'));
root_dir = fileparts(this_dir);
addpath(genpath(root_dir));

app = GuntRT010Calibrator('Visible', 'on');
fprintf('\nCalibrador GuntRT010Calibrator abierto.\n');
fprintf('  - Inicia en modo Simulador Planta Identificada para practicar sin riesgo.\n');
fprintf('  - Para calibrar el equipo fisico, cierre RT0X0.exe y seleccione\n');
fprintf('    "Planta Real (GUNT RT 010)" antes de pulsar CONECTAR / INICIAR.\n\n');
end
