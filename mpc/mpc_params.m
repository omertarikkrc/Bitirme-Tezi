function [params, params_phys] = mpc_params(with_casadi)
% MPC_PARAMS  Scaled planner parameters, built exactly as in utils/main_rl.m.
%   [params, params_phys] = MPC_PARAMS() returns the scaled params (with
%   initial guess, cost/constraint handles) and the physical-unit params.
%   MPC_PARAMS(true) also attaches the CasADi functions (rl_dynamics).

    if nargin < 1
        with_casadi = false;
    end

    params = rl_params_fcn();
    params = initialize_trajectory(params);
    params = rl_scale_params(params);
    if with_casadi
        params = rl_dynamics(params);
    end
    params.vehicle_cost_fcn = @rl_cost_fcn;
    params.vehicle_cons_fcn = @rl_cons_fcn;

    params_phys = rl_params_fcn();
end
