%% TEST_NU_Y_ESIGI  Version B with the STC-counter defect tolerance relaxed to 1e-3.
%   Runs: 4 scenarios x (B periodic, B event) with the default ayarlar_B
%   (kabul_tol.nu_y = 1e-3), ground contact on. Open loop and A are taken
%   from the baseline (mpc/sonuclar/taban.mat, test_yere_temas.m).
%   (1) setting applied: every replan record has rap.tol.nu_y == 1e-3; every
%       accepted plan has cozucu_ok, nu < 1e-5, nu_y < 1e-3, violation < 1e-5
%   (2) old setting kept: scenario 2, B periodic with oB.kabul_tol = []
%       equals the baseline run (max|dx| = 0, 0/9 accepted)
%   (3) mechanism: scenario 2 (periodic and event), the plan at t = 2 s is accepted
%   (4) scenario 1: compared with the baseline (difference reported, not an error)
%   Output: mpc/sonuclar/nu_y_esigi_olcutler.csv, mpc/sonuclar/nu_y_esigi.mat.
%   Runs are cached in mpc/sonuclar/nu_y_esigi/; set yeniden = true to recompute.

if ~exist('yeniden', 'var'), yeniden = false; end
clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(here));
addpath(fileparts(here)); mpc_yol();
out = fullfile(root, 'mpc', 'sonuclar');
cache = fullfile(out, 'nu_y_esigi');
if ~exist(cache, 'dir'), mkdir(cache); end

[params, ~] = mpc_params(false);
params_plan = mpc_params(true);
plan0 = mpc_plan_yukle();
ref   = build_reference(plan0.X, plan0.U, plan0.sigma, params, 0.1);
model = track_model(params);
lin   = track_discretize(ref, model);
opts  = mpc_ayarlar(params);
ctrl  = mpc_kur(opts);
S = senaryolar(params);
x_target = plan0.X(:, end);

tb = load(fullfile(out, 'taban.mat'), 'T', 'sims');
modes = {'periodic', 'event'};
yontem = {'B_periodic', 'B_event'};
tol_nu_y = 1e-3;

%% ---- runs with the new default ----
sims = cell(4, 2);
for i = 1:4
    x0 = ref.x(:, 1) + S(i).dx0;
    for m = 1:2
        f_run = fullfile(cache, sprintf('%s_%s.mat', S(i).ad, modes{m}));
        if exist(f_run, 'file') && ~yeniden
            tmp = load(f_run, 'sim');  sims{i, m} = tmp.sim;
            fprintf('%s / B %s: loaded from cache\n', S(i).ad, modes{m});
        else
            fprintf('%s / B %s:\n', S(i).ad, modes{m});
            oB = ayarlar_B(modes{m});
            t0 = tic;
            sim = mpc_simule_B(ref, lin, params_plan, S(i).params_real, x0, ctrl, model, oB);
            sim.t_wall = toc(t0);
            save(f_run, 'sim');
            sims{i, m} = sim;
        end
    end
end

%% ---- (1) setting applied, accepted plans satisfy the tolerances ----
fprintf('\n(1) replan records of the new runs:\n');
ok1 = true;
for i = 1:4
    for m = 1:2
        R = sims{i, m}.replan;
        if isempty(R)
            fprintf('   %-20s %-11s no replanning\n', S(i).ad, yontem{m});
            continue;
        end
        rp = [R.rap];
        tols = [rp.tol];
        c_tol = all([tols.nu_y] == tol_nu_y);
        acc = [R.ok];
        c_acc = all([rp(acc).cozucu_ok]) && all([rp(acc).nu_max] < 1e-5) && ...
                all([rp(acc).nu_y] < tol_nu_y) && all([rp(acc).ihlal] < 1e-5);
        fprintf('   %-20s %-11s %d/%d accepted, all tol.nu_y == 1e-3: %d, accepted plans within tolerances: %d\n', ...
                S(i).ad, yontem{m}, sum(acc), numel(R), c_tol, c_acc);
        ok1 = ok1 && c_tol && c_acc;
    end
end

%% ---- (2) old setting reproduces the baseline (scenario 2, periodic) ----
f_old = fullfile(cache, '2_baslangic_hatasi_periodic_eski_tol.mat');
if exist(f_old, 'file') && ~yeniden
    tmp = load(f_old, 'sim');  s_old = tmp.sim;
    fprintf('\n2_baslangic_hatasi / B periodic, kabul_tol = []: loaded from cache\n');
else
    fprintf('\n2_baslangic_hatasi / B periodic, kabul_tol = []:\n');
    oB = ayarlar_B('periodic');
    oB.kabul_tol = [];
    x0 = ref.x(:, 1) + S(2).dx0;
    s_old = mpc_simule_B(ref, lin, params_plan, S(2).params_real, x0, ctrl, model, oB);
    sim = s_old;  save(f_old, 'sim');
end
s_tb = tb.sims{2, 3};
if isequal(size(s_old.x), size(s_tb.x))
    d2 = max(abs(s_old.x - s_tb.x), [], 'all');
else
    d2 = Inf;
end
n2 = sum([s_old.replan.ok]);
fprintf('(2) old setting vs baseline: max|dx| = %.3e, %d/%d accepted (baseline %d/%d)\n', ...
        d2, n2, numel(s_old.replan), sum([s_tb.replan.ok]), numel(s_tb.replan));
ok2 = d2 == 0 && n2 == 0 && numel(s_old.replan) == 9;

%% ---- (3) scenario 2: the plan at t = 2 s is accepted ----
fprintf('\n(3) scenario 2, replan at t = 2 s:\n');
ok3 = true;
for m = 1:2
    R = sims{2, m}.replan;
    j = find(abs([R.t] - 2) < 1e-9, 1);
    if isempty(j)
        fprintf('   %-11s no replan at t = 2 s\n', yontem{m});
        ok3 = false;
    else
        fprintf('   %-11s ok = %d, nu = %.2e, nu_y = %.2e, viol = %.1e\n', ...
                yontem{m}, R(j).ok, R(j).rap.nu_max, R(j).rap.nu_y, R(j).rap.ihlal);
        ok3 = ok3 && R(j).ok;
    end
end

%% ---- (4) scenario 1 vs baseline ----
fprintf('\n(4) scenario 1 vs baseline:\n');
d4 = nan(1, 2);
for m = 1:2
    s = sims{1, m};  o = tb.sims{1, 2 + m};
    if isequal(size(s.x), size(o.x))
        d4(m) = max(abs(s.x - o.x), [], 'all');
    else
        d4(m) = Inf;
    end
    fprintf('   %-11s max|dx| = %.3e, %d/%d accepted (baseline %d/%d)\n', yontem{m}, d4(m), ...
            sum([s.replan.ok]), numel(s.replan), sum([o.replan.ok]), numel(o.replan));
end
if any(d4 ~= 0)
    fprintf('   NOTE: scenario 1 differs from the baseline\n');
end

%% ---- metrics of the new runs ----
rows = struct('senaryo', {}, 'yontem', {}, 'M', {});
for i = 1:4
    for m = 1:2
        s = sims{i, m};
        M = mpc_olcutler(s, x_target, params);
        M.n_replan = sum([s.replan.ok]);
        if isempty(s.replan)
            M.t_replan_mean = NaN;  M.t_replan_max = NaN;
        else
            M.t_replan_mean = mean([s.replan.t_plan]);  M.t_replan_max = max([s.replan.t_plan]);
        end
        rows(end+1) = struct('senaryo', S(i).ad, 'yontem', yontem{m}, 'M', M); %#ok<SAGROW>
    end
end
T = olcut_tablosu(rows);
T.n_kabul = nan(height(T), 1);
T.n_deneme = nan(height(T), 1);
for r = 1:height(T)
    i = ceil(r/2);  m = mod(r - 1, 2) + 1;
    T.n_kabul(r) = sum([sims{i, m}.replan.ok]);
    T.n_deneme(r) = numel(sims{i, m}.replan);
end
writetable(T, fullfile(out, 'nu_y_esigi_olcutler.csv'));
save(fullfile(out, 'nu_y_esigi.mat'), 'T', 'sims', 's_old');

%% ---- comparison: A (baseline), B baseline -> new ----
Tb = tb.T;
fprintf('\nComparison (taban = baseline, nu_y tol 1e-4; yeni = nu_y tol 1e-3)\n');
fprintf('%-20s %-14s %7s %10s %9s %9s %9s %10s %8s %9s %8s %8s %8s\n', 'senaryo', 'yontem', 'kabul', ...
        'e_pos', 'e_vel', 'v_dikey', 'v_yatay', 'y_f', 'dT_max', 'gdot_max', 't_pl_ort', 't_pl_max', 't_son');
pr = @(sc, lab, x) fprintf('%-20s %-14s %7s %10.4f %9.4f %9.4f %9.4f %10.5f %8.4f %9.4f %8.2f %8.2f %8.4f\n', ...
        sc, lab, x.k, x.e_pos, x.e_vel, x.v_dikey, x.v_yatay, x.y_f, x.dT_max, x.gdot_max, ...
        x.t_replan_mean, x.t_replan_max, x.t_son);
kab = @(t) sprintf('%d/%d', t.n_kabul, t.n_deneme);
yf_kotu = false(4, 2);
for i = 1:4
    rA = Tb(Tb.senaryo == S(i).ad & Tb.yontem == "MPC_A", :);
    xA = table2struct(rA);  xA.k = '-';
    pr(S(i).ad, 'A taban', xA);
    for m = 1:2
        rB = Tb(Tb.senaryo == S(i).ad & Tb.yontem == yontem{m}, :);
        rN = T(T.senaryo == S(i).ad & T.yontem == yontem{m}, :);
        xB = table2struct(rB);  xB.k = kab(rB);
        xN = table2struct(rN);  xN.k = kab(rN);
        pr(S(i).ad, [yontem{m} ' taban'], xB);
        pr(S(i).ad, [yontem{m} ' yeni'], xN);
        yf_kotu(i, m) = rN.y_f > rA.y_f;
    end
end

%% ---- replan records, scenarios 2 and 4 ----
for i = [2 4]
    for m = 1:2
        R = sims{i, m}.replan;
        fprintf('\n%s / %s replans:\n', S(i).ad, yontem{m});
        fprintf('   %7s %5s %10s %10s %9s %4s %-9s %8s\n', 't', 'kabul', 'nu', 'nu_y', 'ihlal', 'tur', 'durma', 't_plan');
        for j = 1:numel(R)
            fprintf('   %7.2f %5d %10.2e %10.2e %9.1e %4d %-9s %8.2f\n', R(j).t, R(j).ok, R(j).rap.nu_max, ...
                    R(j).rap.nu_y, R(j).rap.ihlal, R(j).n_tur, R(j).durma, R(j).t_plan);
        end
    end
end

%% ---- decision point: y_f worse than version A (baseline) ----
fprintf('\nDecision point: y_f(new B) > y_f(A, baseline):\n');
for i = 1:4
    fprintf('   %-20s periodic %d, event %d\n', S(i).ad, yf_kotu(i, 1), yf_kotu(i, 2));
end
if any(yf_kotu, 'all')
    fprintf('   WARNING: y_f worse than version A in at least one scenario\n');
end

fprintf('\nAcceptance: (1) %d  (2) %d  (3) %d   (4) scenario 1 identical: %d\n', ok1, ok2, ok3, all(d4 == 0));
assert(ok1, '(1) setting not applied or accepted plan outside tolerances');
assert(ok2, '(2) old setting does not reproduce the baseline');
assert(ok3, '(3) scenario 2: plan at t = 2 s not accepted');
fprintf('TEST NU_Y ESIGI: GECTI\n');
