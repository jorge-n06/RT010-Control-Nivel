function [fisMod, ganancias] = parametrizarFIS(fisBase, x)
% PARAMETRIZARFIS Escala ganancias [Ke, Kde, Ku] y anchos de MFs sin invertir vértices.
    ganancias = x(1:3);
    fisMod = fisBase;
    for i = 1:numel(fisMod.Inputs(1).MembershipFunctions)
        p = fisBase.Inputs(1).MembershipFunctions(i).Parameters;
        fisMod.Inputs(1).MembershipFunctions(i).Parameters = max(min(p * x(4), 1), -1);
    end
    for i = 1:numel(fisMod.Inputs(2).MembershipFunctions)
        p = fisBase.Inputs(2).MembershipFunctions(i).Parameters;
        fisMod.Inputs(2).MembershipFunctions(i).Parameters = max(min(p * x(5), 1), -1);
    end
    for i = 1:numel(fisMod.Outputs(1).MembershipFunctions)
        p = fisBase.Outputs(1).MembershipFunctions(i).Parameters;
        fisMod.Outputs(1).MembershipFunctions(i).Parameters = max(min(p * x(6), 1), -1);
    end
end
