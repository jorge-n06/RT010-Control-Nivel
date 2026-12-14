function proc = preprocess_ident_data(raw, Ts, varargin)
% PREPROCESS_IDENT_DATA Preprocesamiento de datos experimentales (Actividad 1.1).
%   proc = preprocess_ident_data(raw, Ts, 'Name', Value, ...)
%
%   Aplica filtrado fase cero Butterworth (Signal Processing Toolbox),
%   remocion de offset de estado estable previo al escalon y construccion
%   de objetos iddata en unidades nativas ([%], [cm]).

p = inputParser;
addRequired(p, 'raw', @isstruct);
addRequired(p, 'Ts', @(x) isnumeric(x) && isscalar(x) && x > 0);
addParameter(p, 'ApplyFilter', true, @islogical);
addParameter(p, 'FilterOrder', 2, @(x) isnumeric(x) && isscalar(x) && x >= 1);
addParameter(p, 'FilterCutoffHz', 0.6, @(x) isnumeric(x) && isscalar(x) && x > 0);
addParameter(p, 'PreSteadyTime', 25.0, @(x) isnumeric(x) && isscalar(x) && x > 0);
addParameter(p, 'TrainFraction', 1.0, @(x) isnumeric(x) && isscalar(x) && x > 0 && x <= 1.0);
parse(p, raw, Ts, varargin{:});
opts = p.Results;

t = raw.t(:);
u_raw = raw.u_pct(:);
y_raw = raw.y_cm(:);
z_pct = raw.z_pct(:);
r_cm = raw.r_cm(:);
N = numel(t);

% 1. Filtrado pasa-bajos fase cero (solo sobre la medicion y para preservar
%    el instante exacto de transicion en u)
if opts.ApplyFilter && N >= 12
    f_nyq = 1.0 / (2.0 * Ts);
    fc = min(opts.FilterCutoffHz, 0.8 * f_nyq);
    wn = fc / f_nyq;
    [b, a] = butter(opts.FilterOrder, wn, 'low');
    y_filt = filtfilt(b, a, y_raw);
else
    y_filt = y_raw;
end

% 2. Deteccion de ventana de estado estable previo al primer cambio en u
du_from_start = abs(u_raw - u_raw(1));
first_change = find(du_from_start > 1e-3, 1, 'first');
n_pre_time = max(5, floor(opts.PreSteadyTime / Ts));
if ~isempty(first_change) && first_change > 5
    n_pre = min(first_change - 1, n_pre_time);
else
    n_pre = min(floor(N / 5), n_pre_time);
end
n_pre = max(1, n_pre);

u0 = mean(u_raw(1:n_pre));
y0 = mean(y_filt(1:n_pre));
z0 = mean(z_pct(1:n_pre));

du = u_raw - u0;
dy = y_filt - y0;
dy_raw = y_raw - y0;

% 3. Construccion de objetos iddata (System Identification Toolbox)
z_full = iddata(dy, du, Ts, 'TimeUnit', 'seconds', ...
    'InputName', {'du_pump'}, 'InputUnit', {'%'}, ...
    'OutputName', {'dy_level'}, 'OutputUnit', {'cm'});

if opts.TrainFraction < 1.0
    n_tr = max(10, floor(opts.TrainFraction * N));
    z_train = z_full(1:n_tr);
    if n_tr < N
        z_val = z_full((n_tr + 1):N);
    else
        z_val = [];
    end
else
    z_train = z_full;
    z_val = [];
end

proc = struct();
proc.t = t;
proc.Ts = Ts;
proc.r_cm = r_cm;
proc.u_raw = u_raw;
proc.y_raw = y_raw;
proc.y_filt = y_filt;
proc.z_pct = z_pct;
proc.u0 = u0;
proc.y0 = y0;
proc.z0 = z0;
proc.n_pre = n_pre;
proc.du = du;
proc.dy = dy;
proc.dy_raw = dy_raw;
proc.z_full = z_full;
proc.z_train = z_train;
proc.z_val = z_val;
end
