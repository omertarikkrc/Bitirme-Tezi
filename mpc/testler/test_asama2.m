%% TEST_ASAMA2  Stage 2 acceptance test: dynamics_track and the LTV model.
%   1) dynamics_track == dynamics.m(1:14) for the same physical thrust vector
%   2) linearization: error of A*dx0 + B*du vs nonlinear propagation is 2nd order
%      (halving the perturbation divides the error by ~4)
%   3) gimbal ~ 0: A_k and B_k finite and full rank

clear; clc;
here = fileparts(mfilename('fullpath'));
addpath(fileparts(here)); mpc_yol();

[params, params_phys] = mpc_params(false);
plan  = mpc_plan_yukle();
ref   = build_reference(plan.X, plan.U, plan.sigma, params, 0.1);
model = track_model(params);
rng(1);

%% ---- 1) dynamics_track vs dynamics.m ----
n_s = 2000;
err_num = zeros(1, n_s);  err_cas = zeros(1, n_s);
for i = 1:n_s
    j  = randi(numel(ref.t));
    x  = ref.x(:, j) + 0.01*randn(15, 1).*[0.05; 0.1*ones(6,1); ones(4,1); ones(3,1); 0];
    T  = params.T_min_aft + rand*(params.T_max - params.T_min_aft);
    de = deg2rad(10)*(2*rand - 1);
    if i <= 20, de = 0; end                          % exactly zero gimbal
    if i > 20 && i <= 40, de = 1e-9*(2*rand - 1); end% near zero gimbal
    u5 = [T; de; pi*(2*rand - 1); deg2rad(20)*(2*rand - 1); pi*(2*rand - 1)];
    f_ref = dynamics(x, u5, params);
    f_ref = f_ref(1:14);
    uc    = gimbal_sph2cart(u5);
    f_num = dynamics_track(x(1:14), uc, params);
    f_cas = full(model.f_func(x(1:14), uc));
    % per-component relative error; for v_dot the thrust/m and g terms nearly
    % cancel, so its denominator also contains |g| (scale of the summed terms)
    den = abs(f_ref) + 1e-12 + [zeros(4,1); norm(params.g_I)*ones(3,1); zeros(7,1)];
    err_num(i) = max(abs(f_num - f_ref) ./ den);
    err_cas(i) = max(abs(f_cas - f_ref) ./ den);
end
fprintf('1) %d samples (|delta_e| <= 10 deg, 20 at 0, 20 near 0):\n', n_s);
fprintf('   max rel. err dynamics_track (double) = %.3e\n', max(err_num));
fprintf('   max rel. err dynamics_track (CasADi) = %.3e\n', max(err_cas));
assert(max(err_num) < 1e-13 && max(err_cas) < 1e-13, 'dynamics_track differs from dynamics.m');

%% ---- 2) linearization order ----
% Bryson tolerances in scaled units -> perturbation directions
tol_x = [500/params.m_scale; ones(3,1)/params.r_scale; 0.5*ones(3,1)/params.r_scale; ...
         0.0175*ones(4,1); deg2rad(2)*ones(3,1)];
tol_u = [0.1e6/(params.m_scale*params.r_scale); deg2rad(2); deg2rad(2)];
N = numel(ref.dt);
j_test = unique([1, 40, 80, 120, 160, 200, N]);
tic;
lin = track_discretize(ref, model, j_test);
fprintf('2) track_discretize: %.3f s per step\n', toc/numel(j_test));
eps_list = [1, 0.5, 0.25, 0.125];
fprintf('   %4s %8s | %s\n', 'j', 't [s]', 'weighted error for eps = 1, 1/2, 1/4, 1/8  | ratios');
ratios_all = [];
for j = j_test
    dx0 = tol_x .* randn(14, 1);  dx0 = dx0 / norm(dx0 ./ tol_x);
    du  = tol_u .* randn(3, 1);   du  = du  / norm(du ./ tol_u);
    x_nom = plant_step(ref.x(:, j), ref.t(j), ref.t(j+1), ref, zeros(3,1), params);
    e = zeros(size(eps_list));
    for k = 1:numel(eps_list)
        ep = eps_list(k);
        x0 = ref.x(:, j);  x0(1:14) = x0(1:14) + ep*dx0;
        x1 = plant_step(x0, ref.t(j), ref.t(j+1), ref, ep*du, params);
        d_nl  = x1(1:14) - x_nom(1:14);
        d_lin = lin.A(:,:,j)*(ep*dx0) + lin.B(:,:,j)*(ep*du);
        e(k) = norm((d_nl - d_lin) ./ tol_x);
    end
    r = e(1:end-1) ./ e(2:end);
    ratios_all = [ratios_all, r]; %#ok<AGROW>
    fprintf('   %4d %8.3f | %.3e %.3e %.3e %.3e | %.2f %.2f %.2f\n', j, ref.t(j), e, r);
end
fprintf('   ratios: min %.2f, max %.2f\n', min(ratios_all), max(ratios_all));
assert(all(ratios_all > 3.5 & ratios_all < 4.5), 'linearization error is not second order');

% also: model end state vs reference (integration consistency)
d_end = max(abs(lin.x_end(:, j_test) - ref.x(1:14, j_test + 1)) ./ tol_x, [], 'all');
fprintf('   max |x_end(model) - x_ref(j+1)| / tol = %.3e\n', d_end);

%% ---- 3) gimbal ~ 0: finite and full rank ----
de_ref = abs(ref.u(2, :));
fprintf('3) reference gimbal: min |delta_e| = %.3e deg, max = %.3f deg\n', ...
        rad2deg(min(de_ref)), rad2deg(max(de_ref)));
ref0 = ref;
ref0.U_nodes(2, :) = 0;                       % gimbal exactly zero along the plan
lin0 = track_discretize(ref0, model, j_test);
ok = true;
fprintf('   %4s | %10s %10s | %8s %8s | %10s\n', 'j', 'rank A', 'rank B', 'cond A', 'sv_min B', 'planner B rank');
for j = j_test
    A = lin0.A(:,:,j);  B = lin0.B(:,:,j);
    fin = all(isfinite(A(:))) && all(isfinite(B(:)));
    Bs  = B ./ tol_x;  Bs = Bs .* tol_u';     % scaled to Bryson units
    rA = rank(A);  rB = rank(Bs);
    % planner (spherical) input Jacobian at delta_e = 0 for comparison
    params_c = rl_dynamics(params);
    u5 = ref_interp_u(ref0.t_nodes, ref0.U_nodes, ref0.t(j), 'right');
    Bp = full(params_c.B_func(ref0.x(:, j), u5));
    rBp = rank(Bp(1:14, 1:3));
    fprintf('   %4d | %10d %10d | %8.2e %8.2e | %10d\n', j, rA, rB, cond(A), min(svd(Bs)), rBp);
    ok = ok && fin && rA == 14 && rB == 3;
end
assert(ok, 'A_k or B_k not finite / not full rank at zero gimbal');

fprintf('TEST ASAMA 2: GECTI\n');
