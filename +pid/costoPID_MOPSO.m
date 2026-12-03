function J = costoPID_MOPSO(x, params)
% COSTOPID_MOPSO Evalúa una partícula x = [Kp, Tn, Tv] en la planta.
    params.Kp = x(1); params.Tn = x(2); params.Tv = x(3);
    res = planta.simularPlanta('pid', params);
    e = res.setpoint - res.nivel;
    J1_ITAE = sum(res.t .* abs(e)) * params.Ts;
    J2_Esfuerzo = sum(res.u_bomba.^2) * params.Ts;
    J = [J1_ITAE, J2_Esfuerzo];
end
