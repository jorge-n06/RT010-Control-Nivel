function [repPos, repCost] = ejecutarMOPSO(funcionCosto, lb, ub, opts)
% EJECUTARMOPSO Algoritmo Particle Swarm Optimization Multiobjetivo.
% funcionCosto: handle @(x) que retorna [J1, J2]
% lb, ub: vectores fila con límites inferior y superior
% opts: struct con opts.nPop y opts.maxIter
    % TODO [Equipo MOPSO]: Implementar bucle de partículas y archivo de Pareto
    nVar = numel(lb);
    repPos = lb + rand(5, nVar) .* (ub - lb);
    repCost = zeros(5, 2);
    for i = 1:5
        repCost(i, :) = funcionCosto(repPos(i, :));
    end
end
