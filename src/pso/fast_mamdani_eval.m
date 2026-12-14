function du_n = fast_mamdani_eval(e_n, de_n, cache)
% FAST_MAMDANI_EVAL Evaluador rapido exacto del FIS Mamdani 7x7 (min-max-centroid).
%   du_n = fast_mamdani_eval(e_n, de_n, cache)
%
%   Reproduce exactamente Fuzzy Logic Toolbox evalfis(..., 'centroid') con
%   101 muestras en [-1, 1] y sin sobrecarga de objetos durante el PSO.

e_c  = min(max(e_n,  -1.0), 1.0);
de_c = min(max(de_n, -1.0), 1.0);

mu_e  = local_eval_7_ruspini(e_c,  cache.bp_e);
mu_de = local_eval_7_ruspini(de_c, cache.bp_de);

w_out = zeros(7, 1);
idx_e  = find(mu_e  > 0.0);
idx_de = find(mu_de > 0.0);

for ii = 1:numel(idx_e)
    r = idx_e(ii);
    me = mu_e(r);
    for jj = 1:numel(idx_de)
        c = idx_de(jj);
        md = mu_de(c);
        w_rule = me;
        if md < w_rule, w_rule = md; end
        ok = cache.rule_out(r, c);
        if w_rule > w_out(ok)
            w_out(ok) = w_rule;
        end
    end
end

mu_agg = zeros(1, 101);
M_out = cache.M_out;
for k = 1:7
    wk = w_out(k);
    if wk > 0.0
        row_k = M_out(k, :);
        for g = 1:101
            v = row_k(g);
            if wk < v, v = wk; end
            if v > mu_agg(g), mu_agg(g) = v; end
        end
    end
end

den = sum(mu_agg);
if den > 1e-12
    du_n = sum(cache.u_grid .* mu_agg) / den;
else
    du_n = 0.0;
end
end

function mu = local_eval_7_ruspini(x, bp)
p1 = bp(1); p2 = bp(2); p3 = bp(3);
mu = zeros(7, 1);

if x <= -p3
    mu(1) = 1.0;
elseif x < -p2
    mu(1) = (-p2 - x) / (p3 - p2);
end

if x > -p3 && x < -p1
    if x <= -p2
        mu(2) = (x + p3) / (p3 - p2);
    else
        mu(2) = (-p1 - x) / (p2 - p1);
    end
end

if x > -p2 && x < 0.0
    if x <= -p1
        mu(3) = (x + p2) / (p2 - p1);
    else
        mu(3) = -x / p1;
    end
end

if x > -p1 && x < p1
    if x <= 0.0
        mu(4) = (x + p1) / p1;
    else
        mu(4) = (p1 - x) / p1;
    end
end

if x > 0.0 && x < p2
    if x <= p1
        mu(5) = x / p1;
    else
        mu(5) = (p2 - x) / (p2 - p1);
    end
end

if x > p1 && x < p3
    if x <= p2
        mu(6) = (x - p1) / (p2 - p1);
    else
        mu(6) = (p3 - x) / (p3 - p2);
    end
end

if x >= p3
    mu(7) = 1.0;
elseif x > p2
    mu(7) = (x - p2) / (p3 - p2);
end
end
