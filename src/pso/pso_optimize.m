function res = pso_optimize(obj_fun, lb, ub, opts)
% PSO_OPTIMIZE Motor PSO propio en MATLAB puro (Shi & Eberhart 1998).
%   res = pso_optimize(obj_fun, lb, ub, opts)
%
%   Minimiza obj_fun(x) sobre [lb, ub] usando peso inercial decreciente
%   linealmente w(t) = w_max -> w_min, limites de velocidad, acotamiento en
%   bordes y registro determinista por semilla RNG.

if nargin < 4
    opts = struct();
end

Np        = local_getopt(opts, 'Np', 30);
Niter     = local_getopt(opts, 'Niter', 50);
w_max     = local_getopt(opts, 'w_max', 0.9);
w_min     = local_getopt(opts, 'w_min', 0.4);
c1        = local_getopt(opts, 'c1', 1.8);
c2        = local_getopt(opts, 'c2', 1.8);
vmax_frac = local_getopt(opts, 'vmax_frac', 0.20);
seed      = local_getopt(opts, 'seed', 202602);
verbose   = local_getopt(opts, 'verbose', false);

lb = lb(:)';
ub = ub(:)';
dim = numel(lb);
span = ub - lb;
vmax = vmax_frac * span;

prev_rng = rng;
cleanup_rng = onCleanup(@() rng(prev_rng));
rng(seed, 'twister');

t_start = tic;

lb_mat = repmat(lb, Np, 1);
ub_mat = repmat(ub, Np, 1);
vmax_mat = repmat(vmax, Np, 1);
span_mat = repmat(span, Np, 1);

% Inicializacion uniforme de posiciones y velocidades
X = lb_mat + rand(Np, dim) .* span_mat;
V = (-0.1 + 0.2 * rand(Np, dim)) .* span_mat;

f_vals = zeros(Np, 1);
for i = 1:Np
    f_vals(i) = obj_fun(X(i, :));
end
n_evals = Np;

pbest_X = X;
pbest_f = f_vals;
[gbest_f, g_idx] = min(pbest_f);
gbest_X = pbest_X(g_idx, :);

history_best = zeros(Niter + 1, 1);
history_mean = zeros(Niter + 1, 1);
history_best(1) = gbest_f;
history_mean(1) = mean(f_vals);

for iter = 1:Niter
    w = w_max - (w_max - w_min) * (iter / Niter);
    r1 = rand(Np, dim);
    r2 = rand(Np, dim);

    g_mat = repmat(gbest_X, Np, 1);
    V = w * V + c1 * r1 .* (pbest_X - X) + c2 * r2 .* (g_mat - X);
    V = min(max(V, -vmax_mat), vmax_mat);

    X = X + V;
    hit_low = X < lb_mat;
    hit_high = X > ub_mat;
    X(hit_low) = lb_mat(hit_low);
    X(hit_high) = ub_mat(hit_high);
    V(hit_low | hit_high) = 0.0;

    for i = 1:Np
        fi = obj_fun(X(i, :));
        f_vals(i) = fi;
        if fi < pbest_f(i)
            pbest_f(i) = fi;
            pbest_X(i, :) = X(i, :);
            if fi < gbest_f
                gbest_f = fi;
                gbest_X = X(i, :);
            end
        end
    end
    n_evals = n_evals + Np;

    history_best(iter + 1) = gbest_f;
    history_mean(iter + 1) = mean(f_vals);

    if verbose && (mod(iter, 10) == 0 || iter == Niter)
        fprintf('    Iter %3d/%3d | J_best = %.6f | J_mean = %.6f\n', ...
            iter, Niter, gbest_f, history_mean(iter + 1));
    end
end

elapsed_s = toc(t_start);

res = struct();
res.gbest_x = gbest_X;
res.gbest_f = gbest_f;
res.history_best = history_best;
res.history_mean = history_mean;
res.n_evals = n_evals;
res.seed = seed;
res.elapsed_s = elapsed_s;
res.opts = struct('Np', Np, 'Niter', Niter, 'w_max', w_max, 'w_min', w_min, ...
    'c1', c1, 'c2', c2, 'vmax_frac', vmax_frac, 'seed', seed);
end

function val = local_getopt(s, name, default_val)
if isfield(s, name) && ~isempty(s.(name))
    val = s.(name);
else
    val = default_val;
end
end
