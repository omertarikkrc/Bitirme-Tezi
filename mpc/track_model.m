function model = track_model(params)
% TRACK_MODEL  CasADi functions of the 14-state tracking dynamics.
%   model = TRACK_MODEL(params) with SCALED params.
%   model.f_func(x, u) -> 14x1   dynamics_track
%   model.A_func(x, u) -> 14x14  df/dx
%   model.B_func(x, u) -> 14x3   df/du,  u = [T; dx; dy]
%   model.n_x = 14, model.n_u = 3

    import casadi.*
    xs = SX.sym('x', 14);
    us = SX.sym('u', 3);
    fs = dynamics_track(xs, us, params);

    model.f_func = Function('f_track', {xs, us}, {fs});
    model.A_func = Function('A_track', {xs, us}, {jacobian(fs, xs)});
    model.B_func = Function('B_track', {xs, us}, {jacobian(fs, us)});
    model.n_x = 14;
    model.n_u = 3;
end
