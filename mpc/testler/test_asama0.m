%% TEST_ASAMA0  Stage 0 acceptance test: open-loop flight of the reference plan.
%   Loads utils/sonuc_warm.mat, flies it with run_simulation (single shooting)
%   and checks the known result: t_f = 22.6547 s, final position error ~0.5 mm,
%   final vertical velocity ~ -5 m/s.

clear; clc;
here = fileparts(mfilename('fullpath'));
addpath(fileparts(here)); mpc_yol();

[params, params_phys] = mpc_params(false);
plan = mpc_plan_yukle();

results_sc = run_simulation(plan, params);
results    = rl_unscale_results(results_sc, params_phys);

t_f   = results.times_all(end);
r_f   = results.x_all(2:4, end);
v_f   = results.x_all(5:7, end);
m_f   = results.x_all(1, end);
y_f   = results.x_all(15, end);
e_pos = norm(r_f - params_phys.x_final(2:4));

fprintf('t_f            = %.4f s\n', t_f);
fprintf('r_f            = [%.6f %.6f %.6f] m\n', r_f);
fprintf('v_f            = [%.6f %.6f %.6f] m/s\n', v_f);
fprintf('m_f            = %.2f kg\n', m_f);
fprintf('y_f            = %.3e\n', y_f);
fprintf('|r_f - r_hedef| = %.4f mm\n', 1e3*e_pos);

assert(abs(t_f - 22.6547) < 1e-4, 't_f mismatch');
assert(e_pos < 1e-3, 'final position error larger than 1 mm');
assert(abs(v_f(3) + 5) < 0.05 && norm(v_f(1:2)) < 0.05, 'final velocity not ~[0 0 -5]');
fprintf('TEST ASAMA 0: GECTI\n');

% Save the open-loop baseline for later stages
save(fullfile(fileparts(here), 'sonuclar', 'asama0_acik_dongu.mat'), 'results', 'results_sc');
