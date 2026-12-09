function pcfg = pso_config()
% PSO_CONFIG Configuracion congelada para la Fase 2 (OE2): PSO equitativo.
%   pcfg = pso_config()
%
%   Carga la planta real identificada en Fase 1 (fase1_identificacion.mat) y
%   define la funcion de costo multiobjetivo normalizada, escenario nominal
%   de diseno, limites de busqueda y presupuesto identico para PID y FIS.

cfg = proyecto_config();
ident_path = fullfile(cfg.paths.results, 'fase1_identificacion.mat');
if ~isfile(ident_path)
    error('pso_config:MissingFase1', ...
        'No se encontro %s. Ejecute primero run_fase1_identificacion.', ident_path);
end
loaded = load(ident_path, 'res');
res_f1 = loaded.res;

pcfg = struct();
pcfg.cfg = cfg;
pcfg.plant = res_f1.plant_identified;
pcfg.lin_op2 = res_f1.lin_nominal_op2;
pcfg.actuator = cfg.actuator;
pcfg.Ts = cfg.Ts;

%% 1. Escenario nominal determinista de sintonizacion (sin ruido; E1-E7 reservados)
nom = struct();
nom.t_pre = 10.0;                  % Estabilizacion previa en equilibrio [s]
nom.t_post = 100.0;                % Ventana de evaluacion tras escalon [s]
nom.t_total = nom.t_pre + nom.t_post; % 110.0 s (551 muestras a Ts=0.2 s)
nom.y_init = 6.0;                  % Nivel inicial de equilibrio [cm]
nom.r_final = 11.0;                % Escalon de referencia (6 -> 11 cm)
nom.z_nom = pcfg.plant.z_nom;      % Valvula nominal Z = 50%
pcfg.nominal = nom;

%% 2. Funcion de costo multiobjetivo normalizada (identica para PID y FIS)
cost = struct();
cost.itae_ref = 1000.0;            % Escala de referencia ITAE [cm * s^2]
cost.ts_ref = 30.0;                % Escala de referencia ts [s]
cost.mp_ref = 2.0;                 % Escala de referencia sobreimpulso [%]
cost.u_l2_sq_ref = 2.0e5;          % Escala de referencia ||u||_L2^2 [%^2 * s]
cost.w_itae = 1.0;                 % Peso ITAE normalizado
cost.w_s = 1.0;                    % Peso tiempo de establecimiento ts normalizado
cost.w_o = 2.0;                    % Peso sobreimpulso Mp normalizado
cost.w_u = 0.5;                    % Peso esfuerzo energetico ||u||_L2^2 normalizado
cost.settling_band = 0.02;         % Banda de establecimiento +/- 2%
cost.mp_limit_pct = 2.0;           % Meta nominal Mp <= 2.0%
cost.ess_limit_cm = 0.05;          % Meta nominal |ess| <= 0.05 cm
cost.sat_limit_pct = 15.0;         % Limite de saturacion sostenida [%]
cost.J_pen_base = 1e4;             % Penalizacion base por violacion de restricciones
pcfg.cost = cost;

%% 3. Hiperparametros y presupuesto PSO identicos (Eq. 2.6-2.7, Shi & Eberhart 1998)
pso = struct();
pso.Np = 30;                       % Tamano del enjambre
pso.Niter = 50;                    % Numero de iteraciones
pso.evals_per_run = pso.Np * (pso.Niter + 1); % 1530 evaluaciones exactas por corrida
pso.R_runs = 30;                   % Numero de corridas independientes (R >= 30)
pso.w_max = 0.9;                   % Peso inercial inicial
pso.w_min = 0.4;                   % Peso inercial final
pso.c1 = 1.8;                      % Coeficiente cognitivo
pso.c2 = 1.8;                      % Coeficiente social
pso.vmax_frac = 0.20;              % Limite de velocidad como fraccion del rango
pso.pid_seeds = cfg.seeds.pso_base + (1:pso.R_runs);
pso.fis_seeds = cfg.seeds.pso_base + 1000 + (1:pso.R_runs);
pcfg.pso = pso;

%% 4. Espacios de busqueda acotados
% PID: [Kp, Ki, Kd, Tf]
pcfg.pid_lb = [1.0, 0.05, 0.0, 0.20];
pcfg.pid_ub = [35.0, 5.0, 20.0, 2.00];
pcfg.pid_names = {'Kp', 'Ki', 'Kd', 'Tf'};

% FIS incremental: [Ge, Gde, Gu, Tf, r1_e, r2_e, p3_e, r1_de, r2_de, p3_de, r1_du, r2_du, p3_du]
pcfg.fis_lb = [0.05, 0.10,  5.0, 0.20, 0.0, 0.0, 0.75, 0.0, 0.0, 0.75, 0.0, 0.0, 0.75];
pcfg.fis_ub = [1.00, 3.00, 80.0, 2.00, 1.0, 1.0, 1.00, 1.0, 1.0, 1.00, 1.0, 1.0, 1.00];
pcfg.fis_names = {'Ge', 'Gde', 'Gu', 'Tf', ...
    'r1_e', 'r2_e', 'p3_e', 'r1_de', 'r2_de', 'p3_de', 'r1_du', 'r2_du', 'p3_du'};
end
