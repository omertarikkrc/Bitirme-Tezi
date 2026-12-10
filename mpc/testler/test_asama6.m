%% TEST_ASAMA6  Stage 6 acceptance test: version B (replanning + tracker).
%   1) replan_mode = 'none' reproduces version A exactly
%   2) the tracker's YALMIP optimizer survives yalmip('clear') of the planner
%   3) 'periodic' and 'event' run in the four scenarios
%   4) last-3-s rule, minimum spacing and the acceptance check work
%      (forced rejection: kabul_tol.nu = 0 -> identical to version A)
%   5) metrics table and figures for all modes
%   Long (about 20 min): every run is cached in mpc/sonuclar/asama6/.
%   Set yeniden = true before running to recompute the cached runs.

if ~exist('yeniden', 'var'), yeniden = false; end
clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(here));
addpath(fileparts(here)); mpc_yol();
out = fullfile(root, 'mpc', 'sonuclar');
cache = fullfile(out, 'asama6');
if ~exist(cache, 'dir'), mkdir(cache); end
fig = fullfile(out, 'figurler');

[params, params_phys] = mpc_params(false);
params_plan = mpc_params(true);
plan0 = mpc_plan_yukle();
ref   = build_reference(plan0.X, plan0.U, plan0.sigma, params, 0.1);
model = track_model(params);
lin   = track_discretize(ref, model);
opts  = mpc_ayarlar(params);
ctrl  = mpc_kur(opts);
S = senaryolar(params);
x_target = plan0.X(:, end);

%% ---- 1) 'none' == version A ----
x0 = ref.x(:, 1) + S(4).dx0;
sA = mpc_simule(ref, S(4).params_real, x0, 'mpc', ctrl, lin);
sN = mpc_simule_B(ref, lin, params_plan, S(4).params_real, x0, ctrl, model, ayarlar_B('none'));
d1 = max(abs(sA.x - sN.x), [], 'all');  d1u = max(abs(sA.du - sN.du), [], 'all');
fprintf('1) none vs version A (scenario 4): max|dx| = %.3e, max|du| = %.3e, replans %d\n', d1, d1u, numel(sN.replan));
assert(d1 == 0 && d1u == 0 && isempty(sN.replan), 'none mode differs from version A');

%% ---- 2) optimizer survives yalmip('clear') ----
rng(5);  dxr = opts.tol_x .* randn(14, 1);
du1 = mpc_adim(ctrl, dxr, 30, ref, lin, zeros(3, 1));
yalmip('clear');
[du2, i2] = mpc_adim(ctrl, dxr, 30, ref, lin, zeros(3, 1));
fprintf('2) after yalmip(''clear''): ok = %d, max|du diff| = %.3e\n', i2.ok, max(abs(du1 - du2)));
assert(i2.ok && isequal(du1, du2), 'tracker optimizer broken by yalmip clear');

%% ---- 3) periodic and event in the four scenarios ----
modes = {'periodic', 'event'};
simsB = cell(4, 2);
for i = 1:4
    for m = 1:2
        f_run = fullfile(cache, sprintf('%s_%s.mat', S(i).ad, modes{m}));
        if exist(f_run, 'file') && ~yeniden
            tmp = load(f_run, 'sim');  simsB{i, m} = tmp.sim;
            fprintf('3) %s / %s: loaded from cache\n', S(i).ad, modes{m});
        else
            fprintf('3) %s / %s:\n', S(i).ad, modes{m});
            t0 = tic;
            sim = mpc_simule_B(ref, lin, params_plan, S(i).params_real, ref.x(:, 1) + S(i).dx0, ...
                               ctrl, model, ayarlar_B(modes{m}));
            sim.t_wall = toc(t0);
            save(f_run, 'sim');
            simsB{i, m} = sim;
        end
        s = simsB{i, m};
        fprintf('   %d replans (%d accepted), MPC failures %d, flight end %.3f s\n', ...
                numel(s.replan), sum([s.replan.ok]), s.n_fail, s.t(end));
    end
end

%% ---- 4) rules ----
oB = ayarlar_B('periodic');
viol_son = 0;  viol_gap = 0;  n_rep = 0;  n_ok = 0;  refs_ok = true;
for i = 1:4
    for m = 1:2
        s = simsB{i, m};
        if isempty(s.replan), continue; end
        tr = [s.replan.t];
        viol_son = viol_son + sum([s.replan.t_rem] <= oB.t_son + 1e-9);
        viol_gap = viol_gap + sum(diff([0, tr]) < oB.t_bekle - 1e-9);
        n_rep = n_rep + numel(tr);
        n_ok  = n_ok + sum([s.replan.ok]);
        refs_ok = refs_ok && numel(s.refs) == 1 + sum([s.replan.ok]);
    end
end
fprintf('4) %d replans in total, %d accepted; replans with t_rem <= 3 s: %d; spacing < 2 s: %d; refs consistent: %d\n', ...
        n_rep, n_ok, viol_son, viol_gap, refs_ok);
assert(viol_son == 0 && viol_gap == 0 && refs_ok, 'replanning rules violated');

% forced rejection: every plan rejected -> identical to version A
f_rej = fullfile(cache, 'zorla_red.mat');
if exist(f_rej, 'file') && ~yeniden
    tmp = load(f_rej, 'sR');  sR = tmp.sR;
else
    oR = ayarlar_B('periodic');  oR.kabul_tol = struct('nu', 0);
    sR = mpc_simule_B(ref, lin, params_plan, S(2).params_real, ref.x(:, 1) + S(2).dx0, ctrl, model, oR);
    save(f_rej, 'sR');
end
sA2 = mpc_simule(ref, S(2).params_real, ref.x(:, 1) + S(2).dx0, 'mpc', ctrl, lin);
dR = max(abs(sR.x - sA2.x), [], 'all');
fprintf('   forced rejection (scenario 2, periodic, tol.nu = 0): %d replans, %d accepted, max|x - x_A| = %.3e\n', ...
        numel(sR.replan), sum([sR.replan.ok]), dR);
assert(~isempty(sR.replan) && ~any([sR.replan.ok]) && dR == 0, 'rejected plans changed the flight');

%% ---- 5) metrics table: open loop, A, B periodic, B event ----
a4 = load(fullfile(out, 'asama4.mat'), 'sims');
rows = struct('senaryo', {}, 'yontem', {}, 'M', {});
for i = 1:4
    rows(end+1) = struct('senaryo', S(i).ad, 'yontem', 'acik_dongu', 'M', mpc_olcutler(a4.sims{i, 1}, x_target, params)); %#ok<SAGROW>
    rows(end+1) = struct('senaryo', S(i).ad, 'yontem', 'MPC_A', 'M', mpc_olcutler(a4.sims{i, 2}, x_target, params)); %#ok<SAGROW>
    for m = 1:2
        s = simsB{i, m};
        M = mpc_olcutler(s, x_target, params);
        M.n_replan = sum([s.replan.ok]);
        if isempty(s.replan)
            M.t_replan_mean = NaN;  M.t_replan_max = NaN;
        else
            M.t_replan_mean = mean([s.replan.t_plan]);  M.t_replan_max = max([s.replan.t_plan]);
        end
        M.n_deneme = numel(s.replan);
        rows(end+1) = struct('senaryo', S(i).ad, 'yontem', ['B_' modes{m}], 'M', M); %#ok<SAGROW>
    end
end
T = olcut_tablosu(rows);
T.n_deneme = zeros(height(T), 1);
for r = 1:height(T)
    if isfield(rows(r).M, 'n_deneme'), T.n_deneme(r) = rows(r).M.n_deneme; end
end
T.t_ucus = zeros(height(T), 1);
for r = 1:height(T)
    k = ceil(r/4);  c = mod(r - 1, 4) + 1;
    if c == 1, T.t_ucus(r) = a4.sims{k, 1}.t(end);
    elseif c == 2, T.t_ucus(r) = a4.sims{k, 2}.t(end);
    else, T.t_ucus(r) = simsB{k, c - 2}.t(end);
    end
end
disp(T);
writetable(T, fullfile(out, 'asama6_olcutler.csv'));
save(fullfile(out, 'asama6.mat'), 'T', 'simsB', 'sR');

%% ---- figures ----
r_s = params.r_scale;
names = {'açık döngü', 'MPC (A)', 'B periyodik', 'B olay'};
f = figure('Visible', 'off', 'Position', [100 100 1000 700]);  theme(f, 'light');
tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
for i = 1:4
    nexttile; hold on;
    plot(ref.x(2,:)*r_s, ref.x(4,:)*r_s, 'k--', 'LineWidth', 1.2);
    plot(a4.sims{i,1}.x(2,:)*r_s, a4.sims{i,1}.x(4,:)*r_s, 'LineWidth', 1.0);
    plot(a4.sims{i,2}.x(2,:)*r_s, a4.sims{i,2}.x(4,:)*r_s, 'LineWidth', 1.0);
    for m = 1:2
        s = simsB{i, m};
        plot(s.x(2,:)*r_s, s.x(4,:)*r_s, 'LineWidth', 1.0);
    end
    grid on; xlabel('x [m]'); ylabel('h [m]'); title(strrep(S(i).ad, '_', ' '));
    ylim([-50, 520]);
    if i == 1, legend(['referans', names], 'Location', 'best'); end
end
set(findall(f, '-property', 'FontSize'), 'FontSize', 10);
exportgraphics(f, fullfile(fig, 'asama6_yorunge_xz.png'), 'BackgroundColor', 'white', 'Resolution', 150);
close(f);

f = figure('Visible', 'off', 'Position', [100 100 1000 700]);  theme(f, 'light');
tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
for i = 1:4
    nexttile;
    for m = 1:2
        s = simsB{i, m};
        semilogy(s.t(1:end-1), max(s.e, 1e-6), 'LineWidth', 1.1); hold on;
    end
    yline(ayarlar_B('event').e_esik, 'k:', 'LineWidth', 1.0);
    for m = 1:2
        s = simsB{i, m};
        for k = 1:numel(s.replan)
            if s.replan(k).ok, mk = 'o'; else, mk = 'x'; end
            semilogy(s.replan(k).t, 1e-5, mk, 'MarkerSize', 6, 'Color', [0.2 0.2 0.2] + 0.4*(m - 1));
        end
    end
    grid on; xlabel('t [s]'); ylabel('e = |\deltax / tol|'); title(strrep(S(i).ad, '_', ' '));
    if i == 1, legend('B periyodik', 'B olay', 'olay eşiği', 'Location', 'best'); end
end
set(findall(f, '-property', 'FontSize'), 'FontSize', 10);
exportgraphics(f, fullfile(fig, 'asama6_sapma_olcusu.png'), 'BackgroundColor', 'white', 'Resolution', 150);
close(f);

fprintf('TEST ASAMA 6: GECTI\n');
