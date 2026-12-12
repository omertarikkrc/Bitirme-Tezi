function M = mpc_olcutler(sim, x_target, params)
% MPC_OLCUTLER  Landing metrics of a simulated flight (physical units).
%   M = MPC_OLCUTLER(sim, x_target, params)
%   sim      : output of mpc_simulate-type runs (fields t, x, u_cart, t_solve)
%   x_target : 15x1 final state of the plan (scaled), errors are w.r.t. it
%   params   : scaled params (for r_scale, m_scale)
%
%   M.e_pos [m], M.e_vel [m/s]     norms of final position / velocity error
%   M.r_f, M.v_f                   final position / velocity [m], [m/s]
%   M.v_dikey [m/s]                final vertical velocity (signed, down < 0)
%   M.v_yatay [m/s]                final horizontal speed norm(v_x, v_y)
%   M.y_f                          final STC violation state
%   M.m_f [kg], M.fuel [kg]        final mass and propellant used
%   M.dT_max [MN]                  largest thrust change between steps
%   M.gdot_max [deg/s]             largest gimbal angular rate between steps
%   M.t_mean, M.t_max [s]          MPC solve times (NaN for open loop)
%   M.n_fail                       solver failures
%   M.t_son [s], M.h_son [m]       final time and altitude of the run
%   M.temas                        true if the run stopped at ground contact

    r_s = params.r_scale;
    m_s = params.m_scale;
    xf  = sim.x(:, end);

    M.r_f   = xf(2:4)*r_s;
    M.v_f   = xf(5:7)*r_s;
    M.e_pos = norm(xf(2:4) - x_target(2:4))*r_s;
    M.e_vel = norm(xf(5:7) - x_target(5:7))*r_s;
    M.v_dikey = xf(7)*r_s;
    M.v_yatay = norm(xf(5:6))*r_s;
    M.y_f   = xf(15);
    M.m_f   = xf(1)*m_s;
    M.fuel  = (sim.x(1, 1) - xf(1))*m_s;

    dt = diff(sim.t);
    dU = diff(sim.u_cart, 1, 2);
    M.dT_max   = max(abs(dU(1, :)))*m_s*r_s/1e6;
    M.gdot_max = rad2deg(max(vecnorm(dU(2:3, :)) ./ dt(1:end-1)));

    ts = sim.t_solve(isfinite(sim.t_solve));
    if isempty(ts)
        M.t_mean = NaN;  M.t_max = NaN;
    else
        M.t_mean = mean(ts);  M.t_max = max(ts);
    end
    if isfield(sim, 'n_fail')
        M.n_fail = sim.n_fail;
    else
        M.n_fail = 0;
    end
    M.t_son = sim.t(end);
    M.h_son = xf(4)*r_s;
    M.temas = isfield(sim, 'temas') && sim.temas;
end
