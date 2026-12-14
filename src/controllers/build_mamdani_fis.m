function fis = build_mamdani_fis(mf_params, save_path)
% BUILD_MAMDANI_FIS Construye el FIS tipo Mamdani de 7x7 = 49 reglas (Fuzzy Logic Toolbox).
%   fis = build_mamdani_fis()
%   fis = build_mamdani_fis(mf_params)
%   fis = build_mamdani_fis(mf_params, save_path)
%
%   Entradas normalizadas en [-1, 1]: 'e' (error), 'de' (tasa de cambio).
%   Salida normalizada en [-1, 1]: 'du' (incremento de actuacion).
%   7 terminos linguisticos simetricos con particion de unidad Ruspini:
%       NG, NM, NP, Z, PP, PM, PG
%   Parametros mf_params:
%       - Estructura con campos .e, .de, .du (vectores [p1, p2, p3] con 0 < p1 < p2 < p3 <= 1)
%       - O vector de 9 elementos [p1_e p2_e p3_e p1_de p2_de p3_de p1_du p2_du p3_du]
%
%   Implicacion: 'min' | Agregacion: 'max' | Defusificacion: 'centroid'.

if nargin < 1 || isempty(mf_params)
    bp_e  = [1/3, 2/3, 1.0];
    bp_de = [1/3, 2/3, 1.0];
    bp_du = [1/3, 2/3, 1.0];
elseif isstruct(mf_params)
    bp_e  = mf_params.e(:)';
    bp_de = mf_params.de(:)';
    bp_du = mf_params.du(:)';
elseif isnumeric(mf_params) && numel(mf_params) == 9
    v = mf_params(:)';
    bp_e  = v(1:3);
    bp_de = v(4:6);
    bp_du = v(7:9);
else
    error('build_mamdani_fis:InvalidParams', 'mf_params debe ser vacio, struct o vector de 9 elementos.');
end

local_validate_bp(bp_e, 'e');
local_validate_bp(bp_de, 'de');
local_validate_bp(bp_du, 'du');

fis = mamfis( ...
    'Name', 'GUNT_RT010_Mamdani', ...
    'AndMethod', 'min', ...
    'OrMethod', 'max', ...
    'ImplicationMethod', 'min', ...
    'AggregationMethod', 'max', ...
    'DefuzzificationMethod', 'centroid');

fis = addInput(fis, [-1, 1], 'Name', 'e');
fis = addInput(fis, [-1, 1], 'Name', 'de');
fis = addOutput(fis, [-1, 1], 'Name', 'du');

fis = local_add_7_mfs(fis, 'input', 1, bp_e);
fis = local_add_7_mfs(fis, 'input', 2, bp_de);
fis = local_add_7_mfs(fis, 'output', 1, bp_du);

% Base de 7x7 = 49 reglas MacVicar-Whelan antisimetrica
rules = zeros(49, 5);
row_idx = 0;
for r = 1:7
    for c = 1:7
        row_idx = row_idx + 1;
        out_idx = min(max(r + c - 4, 1), 7);
        rules(row_idx, :) = [r, c, out_idx, 1.0, 1]; % peso=1, operador AND=1
    end
end
fis = addRule(fis, rules);

if nargin >= 2 && ~isempty(save_path)
    out_dir = fileparts(save_path);
    if ~isempty(out_dir) && ~isfolder(out_dir)
        mkdir(out_dir);
    end
    writeFIS(fis, save_path);
end
end

function local_validate_bp(bp, var_name)
if numel(bp) ~= 3 || any(~isfinite(bp))
    error('build_mamdani_fis:BadBreakpoints', 'Puntos de ruptura invalidos en %s.', var_name);
end
if ~(bp(1) > 0.0 && bp(1) < bp(2) && bp(2) < bp(3) && bp(3) <= 1.0)
    error('build_mamdani_fis:OrderViolation', ...
        'Se requiere 0 < p1 < p2 < p3 <= 1 para %s (recibido [%.4f, %.4f, %.4f]).', ...
        var_name, bp(1), bp(2), bp(3));
end
end

function fis = local_add_7_mfs(fis, kind, idx, bp)
p1 = bp(1); p2 = bp(2); p3 = bp(3);
names = {'NG', 'NM', 'NP', 'Z', 'PP', 'PM', 'PG'};
types = {'trapmf', 'trimf', 'trimf', 'trimf', 'trimf', 'trimf', 'trapmf'};
params_cell = { ...
    [-1.0, -1.0, -p3, -p2], ...
    [-p3, -p2, -p1], ...
    [-p2, -p1, 0.0], ...
    [-p1, 0.0, p1], ...
    [0.0, p1, p2], ...
    [p1, p2, p3], ...
    [p2, p3, 1.0, 1.0] ...
};

for m = 1:7
    if strcmp(kind, 'input')
        fis = addMF(fis, fis.Inputs(idx).Name, types{m}, params_cell{m}, 'Name', names{m});
    else
        fis = addMF(fis, fis.Outputs(idx).Name, types{m}, params_cell{m}, 'Name', names{m});
    end
end
end
