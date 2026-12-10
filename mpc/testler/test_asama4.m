%% TEST_ASAMA4  Stage 4: disturbances, open loop vs version A.
%   1) regression: with wind = 0 the real system gives exactly the stage 0
%      open-loop result (the full planner regression is regresyon_planlayici.m)
%   2) metrics table and figures for the four scenarios (open loop, MPC-A)

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(here));
addpath(fileparts(here)); mpc_yol();
out = fullfile(root, 'mpc', 'sonuclar');
fig = fullfile(out, 'figurler');

[params, params_phys] = mpc_params(false);
plan  = mpc_plan_yukle();
ref   = build_reference(plan.X, plan.U, plan.sigma, params, 0.1);
model = track_model(params);
lin   = track_discretize(ref, model);
opts  = mpc_ayarlar(params);
ctrl  = mpc_kur(opts);
x_target = plan.X(:, end);

%% ---- 1) regression with wind = 0 ----
p0 = params;  p0.wind_I = zeros(3, 1);
ol_a = run_simulation(plan, params);
ol_b = run_simulation(plan, p0);
d_rs = max(abs(ol_a.x_all - ol_b.x_all), [], 'all');
sim_a = mpc_simule(ref, params, ref.x(:, 1), 'open');
sim_b = mpc_simule(ref, p0, ref.x(:, 1), 'open');
d_ms = max(abs(sim_a.x - sim_b.x), [], 'all');
fprintf('1) wind_I = 0 vs no wind field: run_simulation max diff %.3e, mpc_simule(open) max diff %.3e\n', d_rs, d_ms);
assert(d_rs == 0 && d_ms == 0, 'wind = 0 changes the result');
r_end = ol_b.x_all(2:4, end)*params.r_scale;
fprintf('   run_simulation (wind 0): t_f = %.4f s, |r_f| = %.4f mm, v_f(3) = %.6f m/s\n', ...
        ol_b.times_all(end), 1e3*norm(r_end), ol_b.x_all(7, end)*params.r_scale);

%% ---- 2) scenarios ----
S = senaryolar(params);
fprintf('\nScenarios: dr0 = [%g %g %g] m, dv0 = [%g %g %g] m/s, wind = [%g %g %g] m/s\n', ...
        S(4).dr0, S(4).dv0, S(4).wind);
rows = struct('senaryo', {}, 'yontem', {}, 'M', {});
sims = cell(4, 2);
for i = 1:4
    x0 = ref.x(:, 1) + S(i).dx0;
    sims{i, 1} = mpc_simule(ref, S(i).params_real, x0, 'open');
    sims{i, 2} = mpc_simule(ref, S(i).params_real, x0, 'mpc', ctrl, lin);
    rows(end+1) = struct('senaryo', S(i).ad, 'yontem', 'acik_dongu', ...
                         'M', mpc_olcutler(sims{i, 1}, x_target, params)); %#ok<SAGROW>
    rows(end+1) = struct('senaryo', S(i).ad, 'yontem', 'MPC_A', ...
                         'M', mpc_olcutler(sims{i, 2}, x_target, params)); %#ok<SAGROW>
end
T = olcut_tablosu(rows);
disp(T(:, 1:12));
writetable(T, fullfile(out, 'asama4_olcutler.csv'));
save(fullfile(out, 'asama4.mat'), 'T', 'sims', 'S', 'ref', 'opts');
assert(height(T) == 8 && all(isfinite(T.e_pos)), 'metrics table incomplete');
for i = 1:4
    fprintf('%s: MPC solver failures %d\n', S(i).ad, sims{i, 2}.n_fail);
end

%% ---- figures ----
r_s = params.r_scale;
f = figure('Visible', 'off', 'Position', [100 100 1000 700]);  theme(f, 'light');
tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
for i = 1:4
    nexttile;
    e_ol = vecnorm(sims{i,1}.x(2:4,:) - ref.x(2:4,:))*r_s;
    e_cl = vecnorm(sims{i,2}.x(2:4,:) - ref.x(2:4,:))*r_s;
    semilogy(ref.t, max(e_ol, 1e-6), 'LineWidth', 1.2); hold on;
    semilogy(ref.t, max(e_cl, 1e-6), 'LineWidth', 1.2);
    grid on; title(strrep(S(i).ad, '_', ' ')); xlabel('t [s]'); ylabel('|r - r_{ref}| [m]');
    legend('açık döngü', 'MPC (A)', 'Location', 'best');
end
set(findall(f, '-property', 'FontSize'), 'FontSize', 10);
exportgraphics(f, fullfile(fig, 'asama4_konum_hatasi.png'), 'BackgroundColor', 'white', 'Resolution', 150);
close(f);

f = figure('Visible', 'off', 'Position', [100 100 1000 700]);  theme(f, 'light');
tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
for i = 1:4
    nexttile;
    s = sims{i, 2};
    yyaxis left;  plot(ref.t(1:end-1), s.du(1,:)*params.m_scale*r_s/1e6, 'LineWidth', 1.1); ylabel('\deltaT [MN]');
    yyaxis right; plot(ref.t(1:end-1), rad2deg(vecnorm(s.du(2:3,:))), 'LineWidth', 1.1); ylabel('|\delta gimbal| [°]');
    grid on; title(strrep(S(i).ad, '_', ' ')); xlabel('t [s]');
end
set(findall(f, '-property', 'FontSize'), 'FontSize', 10);
exportgraphics(f, fullfile(fig, 'asama4_mpc_duzeltmeleri.png'), 'BackgroundColor', 'white', 'Resolution', 150);
close(f);

f = figure('Visible', 'off', 'Position', [100 100 1000 450]);  theme(f, 'light');
tiledlayout(f, 1, 2, 'TileSpacing', 'compact');
nexttile; hold on;
plot(ref.x(2,:)*r_s, ref.x(4,:)*r_s, 'k--', 'LineWidth', 1.2);
for i = 2:4, plot(sims{i,1}.x(2,:)*r_s, sims{i,1}.x(4,:)*r_s, 'LineWidth', 1.0); end
grid on; xlabel('x [m]'); ylabel('h [m]'); title('Açık döngü');
legend('referans', 'başlangıç hatası', 'rüzgâr', 'ikisi', 'Location', 'best');
nexttile; hold on;
plot(ref.x(2,:)*r_s, ref.x(4,:)*r_s, 'k--', 'LineWidth', 1.2);
for i = 2:4, plot(sims{i,2}.x(2,:)*r_s, sims{i,2}.x(4,:)*r_s, 'LineWidth', 1.0); end
grid on; xlabel('x [m]'); ylabel('h [m]'); title('MPC (Sürüm A)');
set(findall(f, '-property', 'FontSize'), 'FontSize', 10);
exportgraphics(f, fullfile(fig, 'asama4_yorunge_xz.png'), 'BackgroundColor', 'white', 'Resolution', 150);
close(f);

fprintf('TEST ASAMA 4: GECTI\n');
