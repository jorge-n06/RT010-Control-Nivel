function cache = fast_mamdani_prep(bp)
% FAST_MAMDANI_PREP Precalcula la matriz de membresias de salida y tabla de reglas.
%   cache = fast_mamdani_prep(bp)
%
%   Usa exactamente 101 puntos de discretizacion en [-1, 1] (identico a la
%   resolucion por defecto de Fuzzy Logic Toolbox evalfis con centroide).

u_grid = linspace(-1.0, 1.0, 101);
M_out = zeros(7, 101);
bp_du = bp.du(:)';
for j = 1:101
    M_out(:, j) = local_eval_7_ruspini(u_grid(j), bp_du);
end

rule_out = zeros(7, 7);
for r = 1:7
    for c = 1:7
        rule_out(r, c) = min(max(r + c - 4, 1), 7);
    end
end

cache = struct();
cache.bp_e = bp.e(:)';
cache.bp_de = bp.de(:)';
cache.bp_du = bp_du;
cache.u_grid = u_grid;
cache.M_out = M_out;
cache.rule_out = rule_out;
end

function mu = local_eval_7_ruspini(x, bp)
p1 = bp(1); p2 = bp(2); p3 = bp(3);
mu = zeros(7, 1);

% 1: NG trapmf([-1, -1, -p3, -p2])
if x <= -p3
    mu(1) = 1.0;
elseif x < -p2
    mu(1) = (-p2 - x) / (p3 - p2);
end

% 2: NM trimf([-p3, -p2, -p1])
if x > -p3 && x < -p1
    if x <= -p2
        mu(2) = (x + p3) / (p3 - p2);
    else
        mu(2) = (-p1 - x) / (p2 - p1);
    end
end

% 3: NP trimf([-p2, -p1, 0])
if x > -p2 && x < 0.0
    if x <= -p1
        mu(3) = (x + p2) / (p2 - p1);
    else
        mu(3) = -x / p1;
    end
end

% 4: Z trimf([-p1, 0, p1])
if x > -p1 && x < p1
    if x <= 0.0
        mu(4) = (x + p1) / p1;
    else
        mu(4) = (p1 - x) / p1;
    end
end

% 5: PP trimf([0, p1, p2])
if x > 0.0 && x < p2
    if x <= p1
        mu(5) = x / p1;
    else
        mu(5) = (p2 - x) / (p2 - p1);
    end
end

% 6: PM trimf([p1, p2, p3])
if x > p1 && x < p3
    if x <= p2
        mu(6) = (x - p1) / (p2 - p1);
    else
        mu(6) = (p3 - x) / (p3 - p2);
    end
end

% 7: PG trapmf([p2, p3, 1, 1])
if x >= p3
    mu(7) = 1.0;
elseif x > p2
    mu(7) = (x - p2) / (p3 - p2);
end
end
