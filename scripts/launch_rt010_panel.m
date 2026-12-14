function app = launch_rt010_panel()
% LAUNCH_RT010_PANEL Inicia la interfaz grafica en tiempo real para GUNT RT 010.
%   app = launch_rt010_panel()

this_dir = fileparts(mfilename('fullpath'));
root_dir = fileparts(this_dir);
addpath(genpath(root_dir));

app = GuntRT010ControlPanel('Visible', 'on');
fprintf('\nInterfaz GuntRT010ControlPanel abierta.\n');
fprintf('  - Por defecto inicia en modo Simulador Planta Identificada (100%% seguro).\n');
fprintf('  - Para controlar la GUNT RT 010 fisica, cierre RT0X0.exe y seleccione\n');
fprintf('    "Planta Real (GUNT RT 010)" en el menu Destino antes de pulsar INICIAR.\n\n');
end
