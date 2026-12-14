function cfg = proyecto_config()
% PROYECTO_CONFIG Configuracion maestra congelada del proyecto de investigacion.
%   cfg = proyecto_config() devuelve la estructura con los parametros fisicos
%   de referencia de la planta GUNT RT 010 (unidades experimentales nativas:
%   nivel en cm, senales de bomba/valvula en %, tiempo en s), restricciones del
%   actuador, manifiesto de datos reales (25-08-2026), puntos de operacion,
%   pesos de funcion de costo, semillas aleatorias y rutas del proyecto.

this_file = mfilename('fullpath');
config_dir = fileparts(this_file);
root_dir = fileparts(config_dir);

% Asegurar acceso a utilidades de planta si se llama sin addpath completo
plant_dir = fullfile(root_dir, 'src', 'plant');
if ~exist('rt010_equilibrium_u', 'file') && isfolder(plant_dir)
    addpath(plant_dir);
end

cfg = struct();
cfg.version = '1.1.0-fase1-real';
cfg.project_name = 'Evaluacion Experimental y Analisis Estadistico de Robustez: FIS Mamdani vs PID-PSO (GUNT RT 010)';
cfg.Ts = 0.2; % Periodo de muestreo experimental [s]

%% 1. Parametros fisicos iniciales de la planta real GUNT RT 010 (Unillanos)
% Nota: Las variables de estado/medicion usan centimetros (0-30 cm) para
% coincidir directamente con los registros experimentales (t, R, Y, U, Z).
plant = struct();
plant.H_max_cm = 30.0;             % Altura maxima del tanque [cm] (300 mm)
plant.y0_cm = 0.37;                % Offset de cero del sensor con tanque vacio [cm]
plant.k_in = 0.038;                % Ganancia efectiva de caudal de bomba [cm/(s * %^gamma_u)]
plant.u_dead = 26.0;               % Zona muerta por cabeza estatica de bomba centrifuga [%]
plant.gamma_u = 1.0;               % Exponente no lineal de bomba sobre zona muerta [-]
plant.c0 = 0.002;                  % Coeficiente de fuga/descarga basal con Z=0% [cm^(1/2)/s]
plant.c1 = 0.22;                   % Coeficiente lineal valvula proporcional Z [cm^(1/2)/s]
plant.c2 = 0.06;                   % Coeficiente cuadratico valvula proporcional Z [cm^(1/2)/s]
plant.h_pipe_cm = 10.0;            % Cabeza hidrostatica equivalente hasta valvula inferior [cm]
plant.tau_pump = 0.4;              % Constante de tiempo hidraulica de bomba [s]
plant.tau_delay = 0.8;             % Retardo puro de transporte/medicion [s]
plant.z_nom = 50.0;                % Apertura nominal valvula proporcional de salida [%]
plant.sensor_noise_std_cm = 0.035; % Desviacion estandar empirica de ruido del sensor [cm]
cfg.plant = plant;

%% 2. Restricciones fisicas del actuador (identicas para PID y FIS)
act = struct();
act.u_min = 0.0;                   % Saturacion inferior de bomba [%]
act.u_max = 100.0;                 % Saturacion superior de bomba [%]
act.rate_limit_per_s = 25.0;       % Limite de velocidad (slew rate) [%/s]
cfg.actuator = act;

%% 3. Puntos de operacion para linealizacion local e identificacion FOPTD
op = struct();
op.names = {'OP1_Bajo', 'OP2_Nominal', 'OP3_Alto'};
op.y_cm = [5.0, 9.0, 13.0];        % Niveles medidos representativos [cm]
op.z_pct = [plant.z_nom, plant.z_nom, plant.z_nom];
op.u_pct = rt010_equilibrium_u(op.y_cm, op.z_pct, plant);
op.step_du_pct = [4.0, 4.0, 4.0];  % Escalon de lazo abierto para FOPTD local [%]
op.t_pre_s = 30.0;                 % Tiempo previo en equilibrio [s]
op.t_post_s = 220.0;               % Duracion post-escalon [s] (total 250 s)
cfg.op_points = op;

%% 4. Configuracion congelada de funcion de costo (Eq. 2.5 - Sec. 3.6)
cost = struct();
cost.settling_band = 0.02;         % Banda de establecimiento (+/- 2%)
cost.overshoot_limit_pct = 2.0;    % Meta nominal de sobreimpulso (Mp <= 2%)
cost.ws = 1.0;                     % Peso normalizado tiempo de establecimiento
cost.wo = 2.0;                     % Peso normalizado sobreimpulso
cost.wu = 0.2;                     % Peso normalizado energia ||u||_L2^2
cost.J_pen = 1e4;                  % Penalizacion por violacion de restricciones/inestabilidad
cfg.cost = cost;

%% 5. Semillas maestras registradas (reproducibilidad estricta)
seeds = struct();
seeds.ident_synth = 202601;        % Semilla auxiliar para pruebas/ruido sintetico
seeds.pso_base = 202602;           % Semilla base para corridas PSO (Fase 2)
seeds.set_base = 202603;           % Semilla base para campana SET / LHS (Fases 3-4)
cfg.seeds = seeds;

%% 6. Rutas del proyecto (25-08-2026 es estrictamente solo lectura)
paths = struct();
paths.root = root_dir;
paths.sebastian_raw = fullfile(fileparts(root_dir), '25-08-2026', '25-08-2026');
paths.raw_gunt = fullfile(root_dir, 'data', 'raw', 'gunt_rt0x0');
paths.processed = fullfile(root_dir, 'data', 'processed');
paths.results = fullfile(root_dir, 'data', 'results');
paths.figures = fullfile(root_dir, 'figures');
paths.simulink = fullfile(root_dir, 'simulink');
cfg.paths = paths;

%% 7. Manifiesto oficial de datos reales (Sebastian Aldana, 25-08-2026)
datasets = struct();
datasets.train = [ ...
    struct('relpath', fullfile('z50', 'z50_1.dat'), 'Kc', 10.0, 'tag', 'z50_1_kc10'), ...
    struct('relpath', fullfile('z50', 'z50_2.dat'), 'Kc', 10.0, 'tag', 'z50_2_kc10'), ...
    struct('relpath', fullfile('z50', 'z50_3.dat'), 'Kc', 10.0, 'tag', 'z50_3_kc10'), ...
    struct('relpath', 'z50_1 (kp15).dat',           'Kc', 15.0, 'tag', 'z50_1_kc15'), ...
    struct('relpath', fullfile('w9', 'w9_1.dat'),   'Kc', 10.0, 'tag', 'w9_1_kc10'), ...
    struct('relpath', fullfile('w9', 'w9_2.dat'),   'Kc', 10.0, 'tag', 'w9_2_kc10'), ...
    struct('relpath', fullfile('w9', 'w9_3.dat'),   'Kc', 10.0, 'tag', 'w9_3_kc10'), ...
    struct('relpath', 'w9_1 (kp15).dat',            'Kc', 15.0, 'tag', 'w9_1_kc15') ...
];
datasets.validation = struct( ...
    'relpath', 'Datos_Validacion_Kc15_RRandom_ZRandom.dat', ...
    'Kc', 15.0, ...
    'tag', 'validacion_unseen_kc15' ...
);
cfg.datasets = datasets;
end
