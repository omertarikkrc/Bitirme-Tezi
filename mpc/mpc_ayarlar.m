function opts = mpc_ayarlar(params)
% MPC_AYARLAR  Default settings of the tracking MPC (scaled units).
%   opts = MPC_AYARLAR(params) with SCALED params.
%   Bryson weights: q_i = 1/tol_i^2, Q and R diagonal, P = Q.

    r_s = params.r_scale;
    m_s = params.m_scale;

    % acceptable deviations (physical values in the comments)
    opts.tol_x = [500/m_s;                      % m   : 500 kg
                  ones(3,1)*1/r_s;              % r   : 1 m
                  ones(3,1)*0.5/r_s;            % v   : 0.5 m/s
                  ones(4,1)*0.0175;             % q   : 0.0175 (~2 deg)
                  ones(3,1)*deg2rad(2)];        % w   : 2 deg/s
    opts.tol_u = [0.1e6/(m_s*r_s);              % T   : 0.1 MN
                  deg2rad(2);                   % dx  : 2 deg
                  deg2rad(2)];                  % dy  : 2 deg

    opts.dt = 0.1;                 % [s] MPC step (reference grid)
    opts.N  = 15;                  % horizon (1.5 s)

    % input constraints (values of rl_params_fcn / rl_cons_fcn)
    opts.T_min      = params.T_min_aft;          % 0.88 MN
    opts.T_max      = params.T_max;              % 6.6 MN
    opts.delta_max  = deg2rad(10);               % gimbal circle radius
    opts.delta_low  = deg2rad(1);                % radius below h_low
    opts.h_low      = 100/r_s;                   % reference altitude threshold

    % optional command-rate limits (default OFF)
    opts.rate_limits = false;
    opts.Tdot_max    = 1e6/(m_s*r_s);            % [MN/s -> scaled/s] 1 MN/s
    opts.gdot_max    = deg2rad(10);              % [rad/s] 10 deg/s

    opts.solver_verbose = 0;
end
