function x_next = integrate_dynamics(x, u_0, u_1, params, tf, tt)
% INTEGRATE_DYNAMICS  Durumu [0, tf] boyunca RK4 ile ilerletir (Python hücre 16).
%   Kontrol u_0'dan u_1'e doğrusal değişir (dxdt'deki FOH rampası). Sadece son durumu döndürür.
    y = rk4(@dxdt, x, tf, params.rk4_steps_dyn, tt, tf, u_0, u_1, params);
    x_next = y(:, end);
end