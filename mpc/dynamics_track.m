function f = dynamics_track(x, u, params)
% DYNAMICS_TRACK  14-state vehicle dynamics with Cartesian gimbal angles.
%   f = DYNAMICS_TRACK(x, u, params)
%   x : 14x1 [m; r_I(3); v_I(3); q(4); w_B(3)]   (STC state y is NOT included)
%   u : 3x1  [T; dx; dy], dx = delta_e*cos(phi_e), dy = delta_e*sin(phi_e)
%   Same physics as utils/dynamics.m f(1:14); works with doubles and casadi.SX.
%
%   Thrust vector in body frame:
%     T_v = T*[(sin d/d)*dx; (sin d/d)*dy; cos d],  d = sqrt(dx^2 + dy^2)
%   sin(d)/d and cos(d) are evaluated as power series in d^2 (up to d^12),
%   so no square root appears and the d -> 0 limit (and its derivatives) is exact.
%   Truncation error at d = 10 deg is below 1e-18; at d = 30 deg below 1e-13.

    m   = x(1);
    r_I = x(2:4); %#ok<NASGU>
    v_I = x(5:7);
    q   = x(8:11);
    w_B = x(12:14);

    T  = u(1);
    dx = u(2);
    dy = u(3);

    d2 = dx^2 + dy^2;
    [s_over_d, c_d] = gimbal_series(d2);

    CBI = CBI_fcn(q);
    CIB = transpose(CBI);

    if isa(x, 'casadi.SX') || isa(u, 'casadi.SX')
        f = casadi.SX.zeros(14, 1);
    else
        f = zeros(14, 1);
    end

    f(1)   = -params.alpha_m*T;
    f(2:4) = v_I;

    v_norm = (v_I(1)^2 + v_I(2)^2 + v_I(3)^2 + 1e-8)^0.5;
    A_B    = -0.5*params.rho_air*v_norm*params.S_area*params.C_aero*CBI*v_I;
    T_v    = T*[s_over_d*dx; s_over_d*dy; c_d];
    f(5:7) = 1/m*CIB*(A_B + T_v) + params.g_I;
    f(8:11) = 0.5*omega(w_B)*q;

    J_B_m     = m*params.J_B;
    J_B_inv_m = params.J_B_inv/m;
    tau_thrust = skew(params.r_cm)*T_v;
    tau_aero   = skew(params.r_cp)*A_B;
    tau_gyro   = skew(w_B)*(J_B_m*w_B);
    f(12:14) = J_B_inv_m*(tau_thrust + tau_aero - tau_gyro);
end


function [s_over_d, c_d] = gimbal_series(d2)
% Power series of sin(d)/d and cos(d) in d2 = d^2 (Horner form).
    s_over_d = 1 + d2*(-1/6 + d2*(1/120 + d2*(-1/5040 + d2*(1/362880 ...
               + d2*(-1/39916800 + d2*(1/6227020800))))));
    c_d      = 1 + d2*(-1/2 + d2*(1/24 + d2*(-1/720 + d2*(1/40320 ...
               + d2*(-1/3628800 + d2*(1/479001600))))));
end
