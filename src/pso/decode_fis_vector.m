function [fparams, bp] = decode_fis_vector(x)
% DECODE_FIS_VECTOR Decodifica el vector de 13 parametros del FIS Mamdani PSO.
%   [fparams, bp] = decode_fis_vector(x)
%
%   Entradas x (1x13):
%       [Ge, Gde, Gu, Tf, r1_e, r2_e, p3_e, r1_de, r2_de, p3_de, r1_du, r2_du, p3_du]
%
%   Garantiza por construccion la restriccion de orden estricto Ruspini:
%       0 < p1 < p2 < p3 <= 1.0
%   para cada variable ('e', 'de', 'du').

x = x(:)';
assert(numel(x) == 13, 'decode_fis_vector:BadLength', 'Se esperan 13 parametros para FIS.');

fparams = struct();
fparams.Ge  = x(1);
fparams.Gde = x(2);
fparams.Gu  = x(3);
fparams.Tf  = x(4);

bp = struct();
bp.e  = local_ratios_to_bp(x(5),  x(6),  x(7));
bp.de = local_ratios_to_bp(x(8),  x(9),  x(10));
bp.du = local_ratios_to_bp(x(11), x(12), x(13));
end

function vec = local_ratios_to_bp(r1, r2, p3)
p3 = min(max(p3, 0.75), 1.0);
r2 = min(max(r2, 0.0), 1.0);
r1 = min(max(r1, 0.0), 1.0);
p2 = p3 * (0.30 + 0.60 * r2);
p1 = p2 * (0.20 + 0.65 * r1);
vec = [p1, p2, p3];
end
