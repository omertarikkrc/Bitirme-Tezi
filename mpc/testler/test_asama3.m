%% TEST_ASAMA3  Stage 3 acceptance test: tracking MPC, version A, no disturbance.
%   0) optimizer solution == direct optimize solution of the same QP (sanity)
%   1) closed loop ~ open loop: landing errors of open-loop order, du ~ 0
%   2) input constraints hold, solver never fails
%   3) solve times are recorded

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(here));
addpath(fileparts(here)); mpc_yol();
out = fullfile(root, 'mpc', 'sonuclar');

[params, params_phys] = mpc_params(false);
plan  = mpc_plan_yukle();
ref   = build_reference(plan.X, plan.U, plan.sigma, params, 0.1);
model = track_model(params);
t0 = tic; lin = track_discretize(ref, model); t_disc = toc(t0);
opts = mpc_ayarlar(params);
t0 = tic; ctrl = mpc_kur(opts); t_build = toc(t0);
fprintf('discretization %.2f s, optimizer build %.2f s\n', t_disc, t_build);

%% ---- 0) optimizer vs direct optimize (one random step) ----
rng(2);
j = 60;
dx0 = opts.tol_x .* randn(14, 1);
[du_opt, info, zu_opt] = mpc_adim(ctrl, dx0, j, ref, lin, zeros(3, 1));
N = opts.N;
dX = sdpvar(14, N + 1, 'full');  dU = sdpvar(3, N, 'full');
cons = [dX(:, 1) == dx0];
cost = 0;
for k = 1:N
    jj = j + k - 1;
    uc = gimbal_sph2cart(ref.u(:, jj));
    cons = [cons, dX(:, k+1) == lin.A(:,:,jj)*dX(:, k) + lin.B(:,:,jj)*dU(:, k)]; %#ok<AGROW>
    cons = [cons, opts.T_min <= uc(1) + dU(1, k) <= opts.T_max]; %#ok<AGROW>
    cons = [cons, norm(uc(2:3) + dU(2:3, k)) <= opts.delta_max]; %#ok<AGROW>
    cost = cost + sum((dX(:, k)./opts.tol_x).^2) + sum((dU(:, k)./opts.tol_u).^2);
end
cost = cost + sum((dX(:, N+1)./opts.tol_x).^2);
optimize(cons, cost, sdpsettings('solver', 'mosek', 'verbose', 0));
du_dir = value(dU(:, 1));
% objective of both input sequences, evaluated with the same LTV model
J_eval = @(Useq) ltv_cost(Useq, dx0, j, lin, opts);
J_opt = J_eval(ctrl.Du*zu_opt);
J_dir = J_eval(value(dU));
d0 = max(abs((du_opt - du_dir)./opts.tol_u));
fprintf('0) step %d: J_optimizer = %.10f, J_direct = %.10f, rel. diff %.3e; |du diff|/tol = %.3e\n', ...
        j, J_opt, J_dir, abs(J_opt - J_dir)/J_dir, d0);
assert(abs(J_opt - J_dir)/J_dir < 1e-6, 'optimizer and direct objective differ');

%% ---- open loop and closed loop, no disturbance ----
x0 = ref.x(:, 1);
x_target = plan.X(:, end);
sim_ol = mpc_simule(ref, params, x0, 'open');
sim_cl = mpc_simule(ref, params, x0, 'mpc', ctrl, lin);
M_ol = mpc_olcutler(sim_ol, x_target, params);
M_cl = mpc_olcutler(sim_cl, x_target, params);

fprintf('\n%-10s %10s %10s %10s %10s %10s %10s %10s %10s\n', '', 'e_pos[m]', 'e_vel[m/s]', 'y_f', 'm_f[kg]', 'dTmax[MN]', 'gdot[d/s]', 't_mean[s]', 't_max[s]');
pr = @(n, M) fprintf('%-10s %10.4e %10.4e %10.3e %10.2f %10.4f %10.3f %10.4f %10.4f\n', ...
    n, M.e_pos, M.e_vel, M.y_f, M.m_f, M.dT_max, M.gdot_max, M.t_mean, M.t_max);
pr('acik', M_ol);
pr('MPC-A', M_cl);

%% ---- 1) closed loop ~ open loop, du ~ 0 ----
h_ref = ref.x(4, 1:end-1)*params.r_scale;
du_n  = abs(sim_cl.du ./ opts.tol_u);
hi = h_ref >= 100;
fprintf('\n1) max |du|/tol above 100 m: T %.3e, dx %.3e, dy %.3e\n', max(du_n(:, hi), [], 2));
fprintf('   max |du|/tol below 100 m: T %.3e, dx %.3e, dy %.3e\n', max(du_n(:, ~hi), [], 2));
uc_ref = gimbal_sph2cart(ref.u(:, 1:end-1));
g_ref = vecnorm(uc_ref(2:3, :));
exc = max(rad2deg(g_ref(~hi)) - 1, 0);
fprintf('   reference gimbal above the 1 deg limit below 100 m: max %.4f deg (%d steps)\n', max(exc), sum(exc > 0));
fprintf('   max |x_cl - x_ref| over the flight: r %.3e m, v %.3e m/s\n', ...
    max(vecnorm(sim_cl.x(2:4,:) - ref.x(2:4,:)))*params.r_scale, ...
    max(vecnorm(sim_cl.x(5:7,:) - ref.x(5:7,:)))*params.r_scale);
assert(max(du_n(:, hi), [], 'all') < 1e-3, 'du not ~0 above 100 m');
% below 100 m the only allowed correction is the clipping of the 1 deg circle
assert(max(du_n(2:3, ~hi), [], 'all') < 1.5*max(exc)/2 + 1e-3, 'gimbal correction larger than the 1 deg clipping');
assert(M_cl.e_pos < 5e-3 && M_cl.e_vel < 5e-3, 'closed loop not close to open loop (5 mm, 5 mm/s)');

%% ---- 2) constraints, solver ----
uc = sim_cl.u_cart;
rad = vecnorm(uc(2:3, :));
lim = opts.delta_max*ones(size(rad));  lim(ref.x(4, 1:end-1) < opts.h_low) = opts.delta_low;
v_T = max([opts.T_min - uc(1, :), uc(1, :) - opts.T_max, 0]);
v_g = max([rad - lim, 0]);
fprintf('2) max thrust bound violation %.3e MN, max gimbal circle violation %.3e deg, solver failures %d\n', ...
    v_T*params.m_scale*params.r_scale/1e6, rad2deg(v_g), sim_cl.n_fail);
assert(v_T*params.m_scale*params.r_scale < 1 && rad2deg(v_g) < 1e-5, 'constraints violated');
assert(sim_cl.n_fail == 0, 'solver failed');

%% ---- 3) solve times ----
fprintf('3) solve times recorded: %d of %d, mean %.4f s, max %.4f s\n', ...
    sum(isfinite(sim_cl.t_solve)), numel(sim_cl.t_solve), M_cl.t_mean, M_cl.t_max);
assert(all(isfinite(sim_cl.t_solve)), 'missing solve times');

fprintf('TEST ASAMA 3: GECTI\n');
save(fullfile(out, 'asama3.mat'), 'sim_ol', 'sim_cl', 'M_ol', 'M_cl', 'ref', 'opts');

%% ---- figure: deviations and corrections ----
f = figure('Visible', 'off', 'Position', [100 100 900 650]);
theme(f, 'light');
tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact');
nexttile; plot(ref.t(1:end-1), sim_cl.du(1, :)*params.m_scale*params.r_scale/1e6, 'LineWidth', 1.2);
ylabel('\deltaT [MN]'); grid on; title('MPC düzeltmesi, bozucu yok');
nexttile; plot(ref.t(1:end-1), rad2deg(sim_cl.du(2:3, :)), 'LineWidth', 1.2);
ylabel('\delta gimbal [°]'); legend('\delta_x', '\delta_y', 'Location', 'best'); grid on;
nexttile; plot(ref.t, vecnorm(sim_cl.x(2:4, :) - ref.x(2:4, :))*params.r_scale, 'LineWidth', 1.2);
ylabel('|r - r_{ref}| [m]'); xlabel('t [s]'); grid on;
set(findall(f, '-property', 'FontSize'), 'FontSize', 10);
exportgraphics(f, fullfile(out, 'figurler', 'asama3_bozucusuz.png'), 'BackgroundColor', 'white', 'Resolution', 150);
close(f);


function J = ltv_cost(Useq, dx0, j, lin, opts)
% Tracking cost of an input sequence propagated with the LTV model.
    N = opts.N;
    X = dx0;  J = 0;
    for k = 1:N
        jj = j + k - 1;
        J = J + sum((X./opts.tol_x).^2) + sum((Useq(:, k)./opts.tol_u).^2);
        X = lin.A(:,:,jj)*X + lin.B(:,:,jj)*Useq(:, k);
    end
    J = J + sum((X./opts.tol_x).^2);
end
