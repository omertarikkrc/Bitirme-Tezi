%% TEST_ASAMA5  Stage 5 acceptance test: scp_planla.
%   1) regression: main_rl (now calling scp_planla) gives the same t_f, m_f
%      and final state as before (stored utils/sonuc_warm.mat, stage 0)
%   2) time-parameter update for the first plan gives (21, 1.5, 0.75, 15)
%   3) replanning from the reference state at t = 5 s with a warm start
%      converges and passes the plan acceptance check
%   4) total landing time is reasonable (close to the original)
%   Takes a few minutes (full planner run).

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(here));
addpath(fileparts(here)); mpc_yol();
out = fullfile(root, 'mpc', 'sonuclar');

%% ---- 1) regression through main_rl ----
t0 = tic;
o = main_rl_calistir();
t_main = toc(t0);
s = load(fullfile(root, 'utils', 'sonuc_warm.mat'), 'prox_results_w');
old = s.prox_results_w;
new = o.prox_results_w;
p = o.params;
t_f_new = sum(new.sigma_new);
m_f_new = new.X_new(1, end)*p.m_scale;
dX = max(abs(new.X_new - old.X_new), [], 'all');
dU = max(abs(new.U_new - old.U_new), [], 'all');
dS = max(abs(new.sigma_new - old.sigma_new));
r_f = o.results.x_all(2:4, end);  v_f = o.results.x_all(5:7, end);
fprintf('1) main_rl (%.1f s): t_f = %.6f s (stored %.6f), m_f = %.4f kg (stored %.4f)\n', ...
        t_main, t_f_new, sum(old.sigma_new), m_f_new, old.X_new(1, end)*p.m_scale);
fprintf('   max|dX| = %.3e, max|dU| = %.3e, max|dsigma| = %.3e\n', dX, dU, dS);
fprintf('   simulation end: r = [%.6f %.6f %.6f] m, v = [%.6f %.6f %.6f] m/s, m = %.2f kg\n', ...
        r_f, v_f, o.results.x_all(1, end));
assert(dX == 0 && dU == 0 && dS == 0, 'main_rl result changed');
a0 = load(fullfile(out, 'asama0_acik_dongu.mat'), 'results');
d_end = max(abs(o.results.x_all(:, end) - a0.results.x_all(:, end)));
fprintf('   final state vs stage 0 open loop: max diff %.3e (physical units)\n', d_end);
assert(d_end == 0, 'final state changed');

%% ---- 2) time parameters of the first plan ----
pi_ = o.plan_info.params;
fprintf('2) first plan: t_f = %.6f, t_scp = %.6f, min_sigma = %.6f, max_sigma = %.6f\n', ...
        pi_.t_f, pi_.t_scp, pi_.min_sigma, pi_.max_sigma);
assert(abs(pi_.t_f - 21) < 1e-12 && abs(pi_.t_scp - 1.5) < 1e-12 && ...
       abs(pi_.min_sigma - 0.75) < 1e-12 && abs(pi_.max_sigma - 15) < 1e-12, ...
       'time parameters differ from the original');

%% ---- 3) replanning from t = 5 s ----
[params, params_phys] = mpc_params(true);
plan0 = mpc_plan_yukle();
ref0 = build_reference(plan0.X, plan0.U, plan0.sigma, params, 0.1);
t_r = 5.0;
j_r = find(abs(ref0.t - t_r) < 1e-9, 1);
x_r = ref0.x(:, j_r);
guess = sicak_baslangic(ref0, t_r, x_r, params.K, params);
Gn = guess.X;  Gn(:, 2:end) = integrate_multiple(guess.X, guess.U, guess.sigma, params);
fprintf('3) warm start: node times %s s, max|nu| of the guess %.3e\n', mat2str(guess.t_nodes, 4), max(abs(guess.X - Gn), [], 'all'));
[plan1, info1] = scp_planla(x_r, guess, params, 30);
[ok1, rap1] = plan_kabul(plan1, info1);
fprintf('   replan at t = %.1f s: %d iterations, converged = %d (%s), %.1f s, solver warnings %d\n', ...
        t_r, info1.n_tur, info1.converged, info1.durma, info1.t_plan, info1.cozucu_uyari);
fprintf('   time params: t_f = %.4f, t_scp = %.4f, min_sigma = %.4f, max_sigma = %.4f\n', ...
        info1.params.t_f, info1.params.t_scp, info1.params.min_sigma, info1.params.max_sigma);
fprintf('   acceptance: ok = %d, max|nu| = %.3e, max violation = %.3e, finite = %d\n', ...
        ok1, rap1.nu_max, rap1.ihlal, rap1.finite);
notes = plan1.Note;
fprintf('   notes of the last call: %s\n', strjoin(notes, ' '));
assert(info1.converged, 'replanning did not converge in 30 iterations');
assert(ok1, 'replanned plan rejected');

%% ---- 4) landing time and simulation of the new plan ----
t_total = t_r + rap1.t_f;
fprintf('4) total landing time %.4f s (original %.4f s), remaining %.4f s\n', t_total, ref0.t_f, rap1.t_f);
p1 = info1.params;
sim1 = rl_unscale_results(run_simulation(plan1, p1), params_phys);
fprintf('   new plan flown open loop: r = [%.4f %.4f %.4f] m, v = [%.4f %.4f %.4f] m/s, m = %.2f kg (original plan m_f %.2f kg)\n', ...
        sim1.x_all(2:4, end), sim1.x_all(5:7, end), sim1.x_all(1, end), plan0.X(1, end)*params.m_scale);
assert(abs(t_total - ref0.t_f) < 0.05*ref0.t_f, 'landing time not close to the original (5 %)');

fprintf('TEST ASAMA 5: GECTI\n');
save(fullfile(out, 'asama5.mat'), 'plan1', 'info1', 'rap1', 'guess', 't_r');
