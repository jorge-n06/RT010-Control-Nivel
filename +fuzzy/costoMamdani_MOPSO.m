function J = costoMamdani_MOPSO(x, fisBase, params)
% COSTOMAMDANI_MOPSO Evalúa una partícula x = [Ke, Kde, Ku, fE, fdE, fU].
    [fisMod, ganancias] = fuzzy.parametrizarFIS(fisBase, x);
    params.fis = fisMod;
    params.ganancias = ganancias;
    res = planta.simularPlanta('mamdani', params);
    e = res.setpoint - res.nivel;
    J1_ITAE = sum(res.t .* abs(e)) * params.Ts;
    J2_Esfuerzo = sum(res.u_bomba.^2) * params.Ts;
    J = [J1_ITAE, J2_Esfuerzo];
end
