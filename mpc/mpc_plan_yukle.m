function plan = mpc_plan_yukle()
% MPC_PLAN_YUKLE  Load the reference plan from utils/sonuc_warm.mat.
%   plan.X (15 x K), plan.U (5 x K), plan.sigma (1 x K-1) are in SCALED units
%   (same struct field names as prox_linear output: X_new, U_new, sigma_new
%   are also kept so the struct can be passed to run_simulation directly).

    here = fileparts(mfilename('fullpath'));
    s = load(fullfile(fileparts(here), 'utils', 'sonuc_warm.mat'), 'prox_results_w');
    pr = s.prox_results_w;

    plan.X     = pr.X_new;
    plan.U     = pr.U_new;
    plan.sigma = pr.sigma_new;
    plan.X_new     = pr.X_new;
    plan.U_new     = pr.U_new;
    plan.sigma_new = pr.sigma_new;
end
