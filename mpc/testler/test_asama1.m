%% TEST_ASAMA1  Stage 1 acceptance test: build_reference.
%   1) u_ref equals U at the node times
%   2) grid step is 0.1 s (except the last one)
%   3) final x_ref agrees with the stage 0 open-loop final state
%   4) x_ref at node times is close to the X nodes (order of the plan's nu)

clear; clc;
here = fileparts(mfilename('fullpath'));
addpath(fileparts(here)); mpc_yol();

[params, params_phys] = mpc_params(false);
plan = mpc_plan_yukle();

tic;
ref = build_reference(plan.X, plan.U, plan.sigma, params, 0.1);
t_build = toc;
fprintf('build_reference: N = %d steps, t_f = %.4f s, %.2f s CPU\n', numel(ref.dt), ref.t_f, t_build);

% --- 1) u_ref at node times ---
U_at_nodes = ref_u_at(ref, ref.t_nodes);
err_u = max(abs(U_at_nodes - plan.U), [], 'all');
fprintf('1) max |u_ref(t_k) - U_k|          = %.3e (scaled)\n', err_u);
assert(err_u < 1e-12, 'u_ref does not match U at nodes');

% --- 2) grid ---
err_dt = max(abs(ref.dt(1:end-1) - 0.1));
fprintf('2) max |dt - 0.1| (except last)    = %.3e s, last dt = %.4f s\n', err_dt, ref.dt(end));
assert(err_dt < 1e-9 && ref.dt(end) <= 0.1 + 1e-12 && ref.dt(end) > 0, 'grid is not 0.1 s');

% --- 3) final state vs open loop (stage 0) ---
ol = run_simulation(plan, params);
x_ol = ol.x_all(:, end);
x_rf = ref.x(:, end);
d_r = norm(x_rf(2:4) - x_ol(2:4)) * params.r_scale;
d_v = norm(x_rf(5:7) - x_ol(5:7)) * params.r_scale;
d_m = abs(x_rf(1) - x_ol(1)) * params.m_scale;
d_q = norm(x_rf(8:11) - x_ol(8:11));
d_w = norm(x_rf(12:14) - x_ol(12:14));
fprintf('3) x_ref(end) - open loop: |dr| = %.3e m, |dv| = %.3e m/s, |dm| = %.3e kg, |dq| = %.3e, |dw| = %.3e rad/s\n', ...
        d_r, d_v, d_m, d_q, d_w);
fprintf('   x_ref(end): r = [%.6f %.6f %.6f] m, v = [%.6f %.6f %.6f] m/s, m = %.2f kg\n', ...
        x_rf(2:4)*params.r_scale, x_rf(5:7)*params.r_scale, x_rf(1)*params.m_scale);
assert(d_r < 1e-3 && d_v < 1e-3 && d_m < 1 && d_q < 1e-5 && d_w < 1e-5, ...
       'x_ref final state does not match open loop');

% --- 4) x_ref at node times vs X nodes, compared with the plan's nu ---
X_nl = plan.X;
X_nl(:, 2:end) = integrate_multiple(plan.X, plan.U, plan.sigma, params);
nu_nl = plan.X - X_nl;                              % multiple-shooting defects (scaled)
dev   = ref.x_at_nodes - plan.X;                    % single-shooting deviation (scaled)
nu_cum = cumsum(abs(nu_nl), 2);                     % accumulated defects, per state
fprintf('4) max |x_ref(t_k) - X_k| (scaled) = %.3e, max |nu| = %.3e, sum |nu| = %.3e\n', ...
        max(abs(dev), [], 'all'), max(abs(nu_nl), [], 'all'), sum(abs(nu_nl), 'all'));
fprintf('   physical: max |dr| = %.3e m, max |dv| = %.3e m/s, max |dm| = %.3e kg\n', ...
        max(vecnorm(dev(2:4, :)))*params.r_scale, max(vecnorm(dev(5:7, :)))*params.r_scale, ...
        max(abs(dev(1, :)))*params.m_scale);
ratio = max(abs(dev(1:14, :)), [], 'all') / max(max(abs(nu_nl(1:14, :)), [], 'all'), eps);
fprintf('   ratio max|dev| / max|nu| (states 1-14) = %.2f\n', ratio);
assert(ratio < 20, 'x_ref at nodes deviates far more than the plan defects');

fprintf('TEST ASAMA 1: GECTI\n');
save(fullfile(fileparts(here), 'sonuclar', 'asama1_ref.mat'), 'ref');
