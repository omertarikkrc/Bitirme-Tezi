%% REGRESYON_PLANLAYICI  Planner regression: rerun the main_rl planning flow
%   (85 iterations + 15 warm-start iterations, same calls as utils/main_rl.m,
%   without plots) and compare with the stored reference utils/sonuc_warm.mat.
%   Takes a few minutes. Results are saved to mpc/sonuclar/regresyon_planlayici.mat.
%   Set the variable use_scp_planla = true before running to use scp_planla
%   (stage 5) instead of the inline main_rl flow.

if ~exist('use_scp_planla', 'var')
    use_scp_planla = false;
end
here = fileparts(mfilename('fullpath'));
addpath(fileparts(here)); mpc_yol();

params = rl_params_fcn();
params = initialize_trajectory(params);
params = rl_scale_params(params);
params = rl_dynamics(params);
params.vehicle_cost_fcn = @rl_cost_fcn;
params.vehicle_cons_fcn = @rl_cons_fcn;

t_reg = tic;
if use_scp_planla
    ilk_tahmin = struct('X', params.X_last, 'U', params.U_last, 'sigma', params.sigma_last);
    prox_results_w = scp_planla(params.x_init, ilk_tahmin, params, [85 15]);
else
    evalc('prox_results = prox_linear(params);');
    params_w = params;
    params_w.ite           = 15;
    params_w.adaptive_step = true;
    params_w.X_last     = prox_results.X_new;
    params_w.U_last     = prox_results.U_new;
    params_w.sigma_last = prox_results.sigma_new;
    evalc('prox_results_w = prox_linear(params_w);');
end
t_reg = toc(t_reg);

s = load(fullfile(fileparts(fileparts(here)), 'utils', 'sonuc_warm.mat'), 'prox_results_w');
old = s.prox_results_w;

t_f_new = sum(prox_results_w.sigma_new);
t_f_old = sum(old.sigma_new);
m_f_new = prox_results_w.X_new(1, end)*params.m_scale;
m_f_old = old.X_new(1, end)*params.m_scale;
dX = max(abs(prox_results_w.X_new - old.X_new), [], 'all');
dU = max(abs(prox_results_w.U_new - old.U_new), [], 'all');
dS = max(abs(prox_results_w.sigma_new - old.sigma_new));

params_phys = rl_params_fcn();
sim_new = rl_unscale_results(run_simulation(prox_results_w, params), params_phys);

fprintf('planner run time: %.1f s\n', t_reg);
fprintf('t_f: new %.6f s, stored %.6f s\n', t_f_new, t_f_old);
fprintf('m_f: new %.4f kg, stored %.4f kg\n', m_f_new, m_f_old);
fprintf('max |dX| = %.3e, max |dU| = %.3e, max |dsigma| = %.3e (scaled)\n', dX, dU, dS);
fprintf('open loop end: r = [%.6f %.6f %.6f] m, v = [%.6f %.6f %.6f] m/s, m = %.2f kg\n', ...
        sim_new.x_all(2:4, end), sim_new.x_all(5:7, end), sim_new.x_all(1, end));

save(fullfile(fileparts(here), 'sonuclar', 'regresyon_planlayici.mat'), 'prox_results_w', 't_reg');
reg_ok = abs(t_f_new - t_f_old) < 1e-6 && abs(m_f_new - m_f_old) < 1e-2 && dX < 1e-6 && dU < 1e-6;
if reg_ok
    fprintf('REGRESYON: GECTI\n');
else
    fprintf('REGRESYON: FARK VAR\n');
end
