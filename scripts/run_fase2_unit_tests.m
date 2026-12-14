function run_fase2_unit_tests()
% RUN_FASE2_UNIT_TESTS Suite de 4 pruebas unitarias de verificacion (Fase 2 - OE2).
%   Verifica:
%     1. Evaluador rapido fast_mamdani_eval vs Fuzzy Logic Toolbox evalfis (< 1e-12).
%     2. evaluate_cost_nominal('FIS', ..., false) vs modo oficial Toolbox (< 1e-10).
%     3. Motor pso_optimize: convergencia en esfera 4D, reproducibilidad por semilla y presupuesto.
%     4. Criterios estrictos de equivalencia entre PID y FIS en pso_config().

fprintf('\n====================================================================\n');
fprintf(' EJECUTANDO PRUEBAS UNITARIAS DE FASE 2 (4 SUITES)\n');
fprintf('====================================================================\n');

pcfg = pso_config();

%% TEST 1: fast_mamdani_eval vs Fuzzy Logic Toolbox evalfis
fprintf('[Test 1/4] Evaluador rapido Mamdani vs evalfis (Fuzzy Toolbox)... ');
prev_rng = rng;
rng(12345, 'twister');
max_err_fis = 0.0;

for s_i = 1:5
    x_rand = pcfg.fis_lb + rand(1, 13) .* (pcfg.fis_ub - pcfg.fis_lb);
    [~, bp] = decode_fis_vector(x_rand);
    fis_tb = build_mamdani_fis(bp);
    cache = fast_mamdani_prep(bp);

    pts = [-1.0 + 2.0 * rand(27, 2); -1.0, -1.0; 0.0, 0.0; 1.0, 1.0];
    for p_i = 1:size(pts, 1)
        v_tb = evalfis(fis_tb, pts(p_i, :));
        v_fast = fast_mamdani_eval(pts(p_i, 1), pts(p_i, 2), cache);
        max_err_fis = max(max_err_fis, abs(v_tb - v_fast));
    end
end
rng(prev_rng);
assert(max_err_fis < 1e-12, sprintf('Discrepancia Mamdani rapido vs Toolbox: %.3e', max_err_fis));
fprintf('PASS (max |err| = %.2e)\n', max_err_fis);

%% TEST 2: evaluate_cost_nominal rapido vs modo oficial Toolbox
fprintf('[Test 2/4] Simulacion y costo nominal FIS rapido vs oficial Toolbox... ');
theta_test = [0.20, 0.80, 15.0, 0.40, 0.5, 0.5, 0.95, 0.5, 0.5, 0.95, 0.5, 0.5, 0.95];
t0 = tic;
[J_fast, m_fast, sim_fast] = evaluate_cost_nominal('FIS', theta_test, pcfg, false);
dt_fast_ms = toc(t0) * 1000.0;
[J_tb,   m_tb,   sim_tb]   = evaluate_cost_nominal('FIS', theta_test, pcfg, true);

err_J = abs(J_fast - J_tb);
err_y = max(abs(sim_fast.y_cm - sim_tb.y_cm));
err_u = max(abs(sim_fast.u_pct - sim_tb.u_pct));
assert(err_J < 1e-10 && err_y < 1e-10 && err_u < 1e-10, ...
    sprintf('Discrepancia eval costo FIS: err_J=%.3e, err_y=%.3e, err_u=%.3e', err_J, err_y, err_u));
fprintf('PASS (|dJ|=%.2e, max|dy|=%.2e cm, %.2f ms/eval)\n', err_J, err_y, dt_fast_ms);

%% TEST 3: Motor pso_optimize (convergencia + reproducibilidad determinista)
fprintf('[Test 3/4] Motor pso_optimize (esfera 4D, semilla, presupuesto)... ');
x_star = [1.5, -0.8, 2.2, 0.4];
sphere_fun = @(x) sum((x - x_star) .^ 2);
lb_s = -5.0 * ones(1, 4);
ub_s =  5.0 * ones(1, 4);
opts_s = struct('Np', 30, 'Niter', 80, 'w_max', 0.9, 'w_min', 0.4, ...
    'c1', 1.8, 'c2', 1.8, 'vmax_frac', 0.2, 'seed', 77777);

r1 = pso_optimize(sphere_fun, lb_s, ub_s, opts_s);
r2 = pso_optimize(sphere_fun, lb_s, ub_s, opts_s);
assert(r1.gbest_f < 1e-6, sprintf('PSO no convergio en esfera 4D: f=%.3e', r1.gbest_f));
assert(isequal(r1.gbest_x, r2.gbest_x) && r1.gbest_f == r2.gbest_f, ...
    'PSO no es determinista con la misma semilla.');
assert(r1.n_evals == opts_s.Np * (opts_s.Niter + 1), 'Conteo de evaluaciones inconsistente.');
fprintf('PASS (f_best=%.2e, n_evals=%d)\n', r1.gbest_f, r1.n_evals);

%% TEST 4: Verificacion de equivalencia en pso_config()
fprintf('[Test 4/4] Criterios de equivalencia PID vs FIS en pso_config... ');
assert(pcfg.pso.R_runs >= 30, 'Se requieren R >= 30 corridas independientes.');
assert(numel(pcfg.pso.pid_seeds) == pcfg.pso.R_runs && numel(pcfg.pso.fis_seeds) == pcfg.pso.R_runs);
assert(isempty(intersect(pcfg.pso.pid_seeds, pcfg.pso.fis_seeds)), 'Las semillas PID y FIS deben ser disjuntas.');
assert(pcfg.pso.evals_per_run == pcfg.pso.Np * (pcfg.pso.Niter + 1));
assert(pcfg.pid_lb(4) == pcfg.fis_lb(4) && pcfg.pid_ub(4) == pcfg.fis_ub(4), ...
    'Los limites del filtro derivativo Tf deben ser identicos para PID y FIS.');
fprintf('PASS (R=%d, presupuesto=%d evals/corrida)\n', pcfg.pso.R_runs, pcfg.pso.evals_per_run);

fprintf('\n>>> ALL 4 FASE 2 UNIT TEST SUITES PASSED <<<\n\n');
end
