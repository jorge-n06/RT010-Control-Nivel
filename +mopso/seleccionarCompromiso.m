function [xOptimo, idx] = seleccionarCompromiso(repPos, repCost)
% SELECCIONARCOMPROMISO Elige el punto rodilla (Knee Point) del Frente de Pareto.
    rango = max(repCost) - min(repCost);
    rango(rango == 0) = 1;
    costNorm = (repCost - min(repCost)) ./ rango;
    [~, idx] = min(vecnorm(costNorm, 2, 2));
    xOptimo = repPos(idx, :);
end
