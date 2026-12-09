function data = load_gunt_rt0x0(filepath, Ts_target)
% LOAD_GUNT_RT0X0 Carga robusta de archivos exportados desde GUNT RT0X0 (.dat/.csv/.txt/.xlsx).
%   data = load_gunt_rt0x0(filepath)
%   data = load_gunt_rt0x0(filepath, Ts_target)
%
%   Soporta delimitadores '\t', ';', ','; decimales europeos con coma (',');
%   cabeceras estandar (t, R, Y, U, Z) y DIN 19226 (Zeit, w, x, y, z);
%   unidades nativas en centimetros [cm] y remuestreo opcional a Ts_target.
%
%   Salida:
%       data.t             - Vector columna de tiempo [s]
%       data.r_cm          - Setpoint / referencia [cm] (NaN si falta)
%       data.y_cm          - Nivel medido del tanque [cm]
%       data.u_pct         - Senal de bomba [%]
%       data.z_pct         - Apertura valvula de salida [%] (50% por defecto si falta)
%       data.Ts            - Periodo de muestreo resultante [s]
%       data.source_file   - Ruta del archivo leido
%       data.raw_headers   - Nombres originales de columnas

if nargin < 2
    Ts_target = [];
end

if ~isfile(filepath)
    error('load_gunt_rt0x0:FileNotFound', 'No se encontro el archivo: %s', filepath);
end

[~, ~, ext] = fileparts(filepath);
ext = lower(ext);

if ismember(ext, {'.xlsx', '.xls'})
    tbl = readtable(filepath, 'VariableNamingRule', 'preserve');
    headers = tbl.Properties.VariableNames;
    num_mat = table2array(varfun(@local_to_double, tbl));
    unit_hints = headers;
else
    [headers, unit_hints, num_mat] = local_parse_delimited_file(filepath);
end

if isempty(num_mat) || size(num_mat, 1) < 2
    error('load_gunt_rt0x0:EmptyData', 'El archivo no contiene suficientes filas numericas: %s', filepath);
end

col_map = local_map_columns(headers, unit_hints);

if isnan(col_map.t) || isnan(col_map.y) || isnan(col_map.u)
    error('load_gunt_rt0x0:MissingColumns', ...
        'Faltan columnas requeridas (tiempo, nivel y/x, bomba u/y) en %s. Cabeceras: %s', ...
        filepath, strjoin(headers, ', '));
end

t_raw = num_mat(:, col_map.t);
y_raw = num_mat(:, col_map.y);
u_raw = num_mat(:, col_map.u);

if ~isnan(col_map.z)
    z_raw = num_mat(:, col_map.z);
else
    z_raw = 50.0 * ones(size(t_raw));
end

if ~isnan(col_map.r)
    r_raw = num_mat(:, col_map.r);
else
    r_raw = NaN(size(t_raw));
end

% Eliminar filas con NaN en columnas esenciales
valid = isfinite(t_raw) & isfinite(y_raw) & isfinite(u_raw) & isfinite(z_raw);
t_raw = t_raw(valid);
y_raw = y_raw(valid);
u_raw = u_raw(valid);
z_raw = z_raw(valid);
r_raw = r_raw(valid);

% Ordenar por tiempo y eliminar marcas de tiempo duplicadas
[t_raw, sort_idx] = sort(t_raw);
y_raw = y_raw(sort_idx);
u_raw = u_raw(sort_idx);
z_raw = z_raw(sort_idx);
r_raw = r_raw(sort_idx);

[t_raw, uniq_idx] = unique(t_raw, 'stable');
y_raw = y_raw(uniq_idx);
u_raw = u_raw(uniq_idx);
z_raw = z_raw(uniq_idx);
r_raw = r_raw(uniq_idx);

% Normalizar unidades de nivel a centimetros (0-30 cm para RT 010)
y_cm = local_convert_level_to_cm(y_raw, col_map.y_unit_hint);
r_cm = local_convert_level_to_cm(r_raw, col_map.r_unit_hint);

% Remuestreo a rejilla uniforme si se solicita Ts_target
dt_med = median(diff(t_raw));
if ~isempty(Ts_target) && Ts_target > 0
    is_uniform_target = (max(abs(diff(t_raw) - Ts_target)) < 1e-9);
    if ~is_uniform_target
        t_uni = (t_raw(1) : Ts_target : t_raw(end) + 1e-12)';
        y_cm = interp1(t_raw, y_cm, t_uni, 'linear');
        u_raw = interp1(t_raw, u_raw, t_uni, 'linear');
        z_raw = interp1(t_raw, z_raw, t_uni, 'linear');
        if all(isfinite(r_cm))
            r_cm = interp1(t_raw, r_cm, t_uni, 'linear');
        else
            r_cm = NaN(size(t_uni));
        end
        t_out = t_uni;
        Ts_out = Ts_target;
    else
        t_out = t_raw;
        Ts_out = Ts_target;
    end
else
    t_out = t_raw;
    Ts_out = dt_med;
end

data = struct();
data.t = t_out(:);
data.r_cm = r_cm(:);
data.y_cm = y_cm(:);
data.u_pct = u_raw(:);
data.z_pct = z_raw(:);
data.Ts = Ts_out;
data.source_file = filepath;
data.raw_headers = headers;
end

%% --- Funciones locales auxiliares ---

function vec = local_to_double(col)
if isnumeric(col)
    vec = double(col);
elseif iscell(col) || isstring(col)
    s = strrep(string(col), ',', '.');
    vec = str2double(s);
else
    vec = str2double(string(col));
end
end

function [headers, unit_hints, num_mat] = local_parse_delimited_file(filepath)
fid = fopen(filepath, 'r', 'n', 'UTF-8');
if fid < 0
    error('load_gunt_rt0x0:OpenFailed', 'No se pudo abrir el archivo: %s', filepath);
end
cleanup_obj = onCleanup(@() fclose(fid));

lines = {};
while ~feof(fid)
    ln = fgetl(fid);
    if ischar(ln)
        ln_trim = strtrim(ln);
        if ~isempty(ln_trim)
            lines{end+1, 1} = ln_trim; %#ok<AGROW>
        end
    end
end

if numel(lines) < 2
    error('load_gunt_rt0x0:TooShort', 'Archivo con menos de 2 lineas validas: %s', filepath);
end

% Eliminar posible BOM UTF-8 en primera linea
if ~isempty(lines{1}) && double(lines{1}(1)) == 65279
    lines{1} = strtrim(lines{1}(2:end));
end

% Detectar delimitador y fila de cabecera (ignorando delimitadores finales sobrantes)
candidates = {sprintf('\t'), ';', ','};
header_idx = 1;
delim = sprintf('\t');
best_score = -1;

scan_limit = min(numel(lines) - 1, 20);
for idx = 1:scan_limit
    ln = lines{idx};
    next_ln = lines{idx + 1};
    for c = 1:numel(candidates)
        d = candidates{c};
        tok_hdr = local_trim_trailing_empty(strsplit(ln, d, 'CollapseDelimiters', false));
        tok_nxt = local_trim_trailing_empty(strsplit(next_ln, d, 'CollapseDelimiters', false));
        n_tok = numel(tok_hdr);
        n_next = numel(tok_nxt);
        if n_tok >= 3 && abs(n_tok - n_next) <= 1 && ~isempty(regexp(ln, '[A-Za-z]', 'once'))
            score = n_tok * 10 - idx + 2 * (n_tok == n_next);
            if score > best_score
                best_score = score;
                header_idx = idx;
                delim = d;
            end
        end
    end
end

if best_score < 0
    counts = cellfun(@(d) count(lines{1}, d), candidates);
    [~, max_c] = max(counts);
    delim = candidates{max_c};
    header_idx = 1;
end

raw_hdr_tokens = local_trim_trailing_empty(strsplit(lines{header_idx}, delim, 'CollapseDelimiters', false));
headers = cellfun(@(s) strtrim(strip(s, '"')), raw_hdr_tokens, 'UniformOutput', false);
n_cols = numel(headers);
unit_hints = headers;

data_start = header_idx + 1;
% Detectar posible fila secundaria de unidades (ej. [s];[cm];[%])
if data_start <= numel(lines)
    row_tokens = local_trim_trailing_empty(strsplit(lines{data_start}, delim, 'CollapseDelimiters', false));
    if ~isempty(row_tokens)
        probe = local_parse_numeric_tokens(row_tokens, delim);
        if sum(isfinite(probe)) == 0
            n_u = min(n_cols, numel(row_tokens));
            for k = 1:n_u
                unit_hints{k} = [headers{k}, ' ', strtrim(strip(row_tokens{k}, '"'))];
            end
            data_start = data_start + 1;
        end
    end
end

n_rows = numel(lines) - data_start + 1;
num_mat = NaN(n_rows, n_cols);
keep = false(n_rows, 1);

for r = 1:n_rows
    ln = lines{data_start + r - 1};
    tokens = local_trim_trailing_empty(local_split_line(ln, delim));
    if numel(tokens) >= 3
        n_take = min(n_cols, numel(tokens));
        vals = local_parse_numeric_tokens(tokens(1:n_take), delim);
        if sum(isfinite(vals)) >= 3
            num_mat(r, 1:n_take) = vals;
            keep(r) = true;
        end
    end
end

num_mat = num_mat(keep, :);
end

function toks = local_trim_trailing_empty(toks)
while ~isempty(toks) && isempty(strtrim(strip(toks{end}, '"')))
    toks(end) = [];
end
end

function tokens = local_split_line(ln, delim)
if contains(ln, '"')
    esc = regexptranslate('escape', delim);
    parts = regexp(ln, ['(?:^|', esc, ')("([^"]*)"|([^', esc, ']*))'], 'tokens');
    if ~isempty(parts)
        tokens = cell(1, numel(parts));
        for k = 1:numel(parts)
            tok = parts{k};
            if numel(tok) >= 2 && ~isempty(tok{2})
                tokens{k} = tok{2};
            elseif numel(tok) >= 3
                tokens{k} = tok{3};
            else
                tokens{k} = '';
            end
        end
        return;
    end
end
tokens = strsplit(ln, delim, 'CollapseDelimiters', false);
end

function vals = local_parse_numeric_tokens(tokens, delim)
n = numel(tokens);
vals = NaN(1, n);
for k = 1:n
    s = strtrim(strip(tokens{k}, '"'));
    if ~strcmp(delim, ',') || contains(s, ',')
        s = strrep(s, ',', '.');
    end
    vals(k) = str2double(s);
end
end

function col_map = local_map_columns(headers, unit_hints)
col_map = struct('t', NaN, 'r', NaN, 'y', NaN, 'u', NaN, 'z', NaN, ...
    'y_unit_hint', '', 'r_unit_hint', '');

n = numel(headers);
h_bases = cell(1, n);
hints = cell(1, n);
for k = 1:n
    h_raw = lower(strtrim(headers{k}));
    h_base = regexprep(h_raw, '[\[\(].*?[\]\)]', '');
    h_bases{k} = regexprep(strtrim(h_base), '[^a-z0-9_]', '');
    hints{k} = lower(unit_hints{k});
end

% Detectar convencion: estandar de control (tiene columna explicita 'u') vs DIN 19226 (x=nivel, y=actuador)
has_explicit_u = any(ismember(h_bases, {'u', 'u_pct', 'bomba', 'pump', 'mv', 'stellgroesse'}));

for k = 1:n
    hb = h_bases{k};
    hint = hints{k};

    if isnan(col_map.t) && ismember(hb, {'t', 'time', 'tiempo', 'zeit', 't_s', 'sec', 's'})
        col_map.t = k;
        continue;
    end

    if isnan(col_map.z) && ismember(hb, {'z', 'z_pct', 'stoergroesse', 'valvula', 'valve', 'disturbance', 'perturbacion'})
        col_map.z = k;
        continue;
    end

    if isnan(col_map.r) && ismember(hb, {'r', 'r_cm', 'r_mm', 'w', 'w_cm', 'w_mm', 'setpoint', 'referencia', 'sollwert', 'sp', 'ref'})
        col_map.r = k;
        col_map.r_unit_hint = hint;
        continue;
    end

    if has_explicit_u
        if isnan(col_map.y) && ismember(hb, {'y', 'y_cm', 'y_mm', 'h', 'h_cm', 'h_mm', 'h_m', 'h_pct', 'x', 'level', 'nivel', 'fuellstand', 'pv', 'y_level'})
            col_map.y = k;
            col_map.y_unit_hint = hint;
        elseif isnan(col_map.u) && ismember(hb, {'u', 'u_pct', 'bomba', 'pump', 'mv', 'stellgroesse', 'control', 'output'})
            col_map.u = k;
        end
    else
        % Convencion DIN 19226: x = nivel medido, y = senal manipulada
        if isnan(col_map.y) && ismember(hb, {'x', 'h', 'h_cm', 'h_mm', 'h_m', 'h_pct', 'level', 'nivel', 'fuellstand', 'pv'})
            col_map.y = k;
            col_map.y_unit_hint = hint;
        elseif isnan(col_map.u) && ismember(hb, {'y', 'u', 'u_pct', 'stellgroesse', 'bomba', 'pump', 'mv', 'control', 'output'})
            col_map.u = k;
        end
    end
end
end

function val_cm = local_convert_level_to_cm(val_raw, unit_hint)
if all(~isfinite(val_raw))
    val_cm = val_raw;
    return;
end
if contains(unit_hint, 'mm')
    val_cm = val_raw ./ 10.0; % mm -> cm
elseif contains(unit_hint, '%') || contains(unit_hint, 'pct')
    val_cm = val_raw .* 0.30; % 0-100% -> 0-30 cm en RT 010
elseif ~isempty(regexp(unit_hint, '(\[m\]|\(m\)|_m$|\bm\b)', 'once')) && ~contains(unit_hint, 'cm')
    val_cm = val_raw .* 100.0; % m -> cm
else
    val_cm = val_raw; % Unidad nativa: cm
end
end
