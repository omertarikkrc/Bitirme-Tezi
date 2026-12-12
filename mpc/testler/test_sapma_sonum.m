%% TEST_SAPMA_SONUM  Version B with the deviation-fading warm start ('sapma_sonum').
%   Unit tests (scenario 2, t = 2 s, measured state from the baseline A run,
%   initial reference plan):
%   (B1) 'sapma_sonum' guess: X(:,1) == x_simdi, X(1:14,K) equals the
%        'referans' guess, |norm(q_k) - 1| < 1e-12 for k = 2..K
%   (B2) dynamic defect of the guess (integrate_multiple, planner params):
%        max|nu| (states 1-14) of 'sapma_sonum' smaller than of 'referans'
%   Runs: 4 scenarios x (B periodic, B event), oB.sicak_yontem = 'sapma_sonum',
%   default acceptance (nu_y 1e-3), ground contact on.
%   (1) unit tests B1 and B2 pass
%   (2) old method kept: scenario 2, B periodic, 'referans' equals the
%       nu_y-threshold run (nu_y_esigi/2_baslangic_hatasi_periodic.mat)
%   (3) every accepted plan: cozucu_ok, nu < 1e-5, nu_y < 1e-3, violation < 1e-5
%   (4) scenario 1 vs the nu_y-threshold runs (difference reported, not an error)
%   Output: mpc/sonuclar/sapma_sonum_olcutler.csv, mpc/sonuclar/sapma_sonum.mat.
%   Runs are cached in mpc/sonuclar/sapma_sonum/; set yeniden = true to recompute.

if ~exist('yeniden', 'var'), yeniden = false; end
clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(here));
addpath(fileparts(here)); mpc_yol();
out = fullfile(root, 'mpc', 'sonuclar');
cache = fullfile(out, 'sapma_sonum');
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
K = params_plan.K;

tb = load(fullfile(out, 'taban.mat'), 'T', 'sims');
ny = load(fullfile(out, 'nu_y_esigi.mat'), 'T', 'sims');
modes = {'periodic', 'event'};
yontem = {'B_periodic', 'B_event'};
tol_nu_y = 1e-3;

%% ---- unit tests: scenario 2, t = 2 s ----
sA = tb.sims{2, 2};                                  % version A, scenario 2
iA = find(abs(sA.t - 2) < 1e-9, 1);
jr = find(abs(ref.t - 2) < 1e-9, 1);
x_m = sA.x(:, iA);
g_ref = sicak_baslangic(ref, ref.t(jr), x_m, K, params_plan, 'referans');
g_sap = sicak_baslangic(ref, ref.t(jr), x_m, K, params_plan, 'sapma_sonum');
g_def = sicak_baslangic(ref, ref.t(jr), x_m, K, params_plan);
fprintf('Unit tests: scenario 2, t = %.2f s (A run step %d, reference step %d)\n', sA.t(iA), iA, jr);
fprintf('   default method == ''referans'': %d\n', isequal(g_def, g_ref));

% Exact checks consistent with the y rule (X(15,1) = 0 in both methods) and
% with the normalization at node K (the old plan's q_K is not exactly unit):
%   node 1: X(1:14,1) == x_simdi(1:14), X(15,1) == 0, X(:,1) == referans X(:,1)
%   node K: non-quaternion states == referans, q_K == q_ref,K / norm(q_ref,K)
qn = vecnorm(g_sap.X(8:11, 2:K));
qK = g_ref.X(8:11, K);
iq = [1:7, 12:14];
b1a = isequal(g_sap.X(1:14, 1), x_m(1:14)) && g_sap.X(15, 1) == 0 && isequal(g_sap.X(:, 1), g_ref.X(:, 1));
b1b = isequal(g_sap.X(iq, K), g_ref.X(iq, K)) && isequal(g_sap.X(8:11, K), qK/norm(qK));
b1c = max(abs(qn - 1)) < 1e-12;
fprintf('(B1) node 1: X(1:14,1) == x_simdi, X(15,1) == 0 (x_simdi(15) = %.3e): %d\n', x_m(15), b1a);
fprintf('     node K: == referans except normalized q: %d (max|X(1:14,K) - referans| = %.3e, referans |q_K| - 1 = %.3e)\n', ...
        b1b, max(abs(g_sap.X(1:14, K) - g_ref.X(1:14, K))), norm(qK) - 1);
fprintf('     max|norm(q_k) - 1|, k = 2..K: %.3e\n', max(abs(qn - 1)));
fprintf('     same tn, U, sigma as referans: %d\n', ...
        isequal(g_sap.t_nodes, g_ref.t_nodes) && isequal(g_sap.U, g_ref.U) && isequal(g_sap.sigma, g_ref.sigma));
okB1 = b1a && b1b && b1c;

% planner params with the time parameters of the replanning (as scp_planla)
p = params_plan;
t_kalan = sum(g_ref.sigma);
p.t_f = t_kalan;  p.t_scp = t_kalan/(K - 1);
p.min_sigma = 0.5*p.t_scp;  p.max_sigma = 10*p.t_scp;
Xn_r = integrate_multiple(g_ref.X, g_ref.U, g_ref.sigma, p);
Xn_s = integrate_multiple(g_sap.X, g_sap.U, g_sap.sigma, p);
nu_r = g_ref.X(1:14, 2:end) - Xn_r(1:14, :);          % as plan_kabul: X - integrate_multiple
nu_s = g_sap.X(1:14, 2:end) - Xn_s(1:14, :);
mx_r = max(abs(nu_r), [], 'all');  mx_s = max(abs(nu_s), [], 'all');
sm_r = sum(abs(nu_r), 'all');      sm_s = sum(abs(nu_s), 'all');
fprintf('(B2) guess defect (states 1-14):  referans max|nu| = %.3e, sum|nu| = %.3e\n', mx_r, sm_r);
fprintf('                                   sapma_sonum max|nu| = %.3e, sum|nu| = %.3e\n', mx_s, sm_s);
fprintf('     per interval max|nu|:\n     %4s %12s %12s %8s\n', 'k', 'referans', 'sapma_sonum', 'sigma');
ki_r = max(abs(nu_r), [], 1);  ki_s = max(abs(nu_s), [], 1);
for k = 1:K-1
    fprintf('     %4d %12.3e %12.3e %8.4f\n', k, ki_r(k), ki_s(k), g_ref.sigma(k));
end
okB2 = mx_s < mx_r;
unit = struct('x_m', x_m, 'g_ref', g_ref, 'g_sap', g_sap, 'nu_r', nu_r, 'nu_s', nu_s, ...
              'mx_r', mx_r, 'mx_s', mx_s, 'sm_r', sm_r, 'sm_s', sm_s);
ok1 = okB1 && okB2;
fprintf('(1) unit tests: B1 %d, B2 %d\n', okB1, okB2);
assert(ok1, '(1) unit tests failed');

%% ---- runs with the deviation-fading warm start ----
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
            oB.sicak_yontem = 'sapma_sonum';
            t0 = tic;
            sim = mpc_simule_B(ref, lin, params_plan, S(i).params_real, x0, ctrl, model, oB);
            sim.t_wall = toc(t0);
            save(f_run, 'sim');
            sims{i, m} = sim;
        end
    end
end

%% ---- (2) old method reproduces the nu_y-threshold run (scenario 2, periodic) ----
f_old = fullfile(cache, '2_baslangic_hatasi_periodic_referans.mat');
if exist(f_old, 'file') && ~yeniden
    tmp = load(f_old, 'sim');  s_old = tmp.sim;
    fprintf('\n2_baslangic_hatasi / B periodic, sicak_yontem = referans: loaded from cache\n');
else
    fprintf('\n2_baslangic_hatasi / B periodic, sicak_yontem = referans:\n');
    oB = ayarlar_B('periodic');
    oB.sicak_yontem = 'referans';
    x0 = ref.x(:, 1) + S(2).dx0;
    s_old = mpc_simule_B(ref, lin, params_plan, S(2).params_real, x0, ctrl, model, oB);
    sim = s_old;  save(f_old, 'sim');
end
tmp = load(fullfile(out, 'nu_y_esigi', '2_baslangic_hatasi_periodic.mat'), 'sim');
s_ny = tmp.sim;
if isequal(size(s_old.x), size(s_ny.x))
    d2 = max(abs(s_old.x - s_ny.x), [], 'all');
else
    d2 = Inf;
end
fprintf('(2) referans vs nu_y-threshold run: max|dx| = %.3e, %d/%d accepted (nu_y run %d/%d)\n', ...
        d2, sum([s_old.replan.ok]), numel(s_old.replan), sum([s_ny.replan.ok]), numel(s_ny.replan));
ok2 = d2 == 0 && sum([s_old.replan.ok]) == sum([s_ny.replan.ok]) && ...
      numel(s_old.replan) == numel(s_ny.replan);

%% ---- (3) accepted plans satisfy the tolerances ----
fprintf('\n(3) replan records of the new runs:\n');
ok3 = true;
for i = 1:4
    for m = 1:2
        R = sims{i, m}.replan;
        if isempty(R)
            fprintf('   %-20s %-11s no replanning\n', S(i).ad, yontem{m});
            continue;
        end
        rp = [R.rap];
        acc = [R.ok];
        c_acc = all([rp(acc).cozucu_ok]) && all([rp(acc).nu_max] < 1e-5) && ...
                all([rp(acc).nu_y] < tol_nu_y) && all([rp(acc).ihlal] < 1e-5);
        fprintf('   %-20s %-11s %d/%d accepted, accepted plans within tolerances: %d\n', ...
                S(i).ad, yontem{m}, sum(acc), numel(R), c_acc);
        ok3 = ok3 && c_acc;
    end
end

%% ---- (4) scenario 1 vs the nu_y-threshold runs ----
fprintf('\n(4) scenario 1 vs nu_y-threshold runs:\n');
d4 = nan(1, 2);
for m = 1:2
    s = sims{1, m};  o = ny.sims{1, m};
    if isequal(size(s.x), size(o.x))
        d4(m) = max(abs(s.x - o.x), [], 'all');
    else
        d4(m) = Inf;
    end
    fprintf('   %-11s max|dx| = %.3e, %d/%d accepted (nu_y run %d/%d)\n', yontem{m}, d4(m), ...
            sum([s.replan.ok]), numel(s.replan), sum([o.replan.ok]), numel(o.replan));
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
writetable(T, fullfile(out, 'sapma_sonum_olcutler.csv'));
save(fullfile(out, 'sapma_sonum.mat'), 'T', 'sims', 's_old', 'unit');

%% ---- comparison: A (baseline), B nu_y threshold -> deviation fading ----
Tb = tb.T;  Tn = ny.T;
fprintf('\nComparison (nu_y = nu_y threshold 1e-3, referans warm start; sapma = sapma_sonum warm start)\n');
fprintf('%-20s %-18s %7s %10s %9s %9s %9s %10s %8s %9s %8s %8s %8s\n', 'senaryo', 'yontem', 'kabul', ...
        'e_pos', 'e_vel', 'v_dikey', 'v_yatay', 'y_f', 'dT_max', 'gdot_max', 't_pl_ort', 't_pl_max', 't_son');
pr = @(sc, lab, x) fprintf('%-20s %-18s %7s %10.4f %9.4f %9.4f %9.4f %10.5f %8.4f %9.4f %8.2f %8.2f %8.4f\n', ...
        sc, lab, x.k, x.e_pos, x.e_vel, x.v_dikey, x.v_yatay, x.y_f, x.dT_max, x.gdot_max, ...
        x.t_replan_mean, x.t_replan_max, x.t_son);
kab = @(t) sprintf('%d/%d', t.n_kabul, t.n_deneme);
kotu = false(4, 2);  iyi = false(4, 2);
for i = 1:4
    rA = Tb(Tb.senaryo == S(i).ad & Tb.yontem == "MPC_A", :);
    xA = table2struct(rA);  xA.k = '-';
    pr(S(i).ad, 'A taban', xA);
    for m = 1:2
        rB = Tn(Tn.senaryo == S(i).ad & Tn.yontem == yontem{m}, :);
        rN = T(T.senaryo == S(i).ad & T.yontem == yontem{m}, :);
        xB = table2struct(rB);  xB.k = kab(rB);
        xN = table2struct(rN);  xN.k = kab(rN);
        pr(S(i).ad, [yontem{m} ' nu_y'], xB);
        pr(S(i).ad, [yontem{m} ' sapma'], xN);
        iyi(i, m) = rN.n_kabul > rB.n_kabul && rN.e_pos < rB.e_pos;
        kotu(i, m) = rN.e_pos > rB.e_pos;
    end
end

%% ---- replan records, scenarios 2, 3 and 4: nu_y run and new run ----
for i = 2:4
    for m = 1:2
        lab = {'nu_y (referans)', 'sapma_sonum'};
        RR = {ny.sims{i, m}.replan, sims{i, m}.replan};
        for c = 1:2
            R = RR{c};
            fprintf('\n%s / %s replans, %s:\n', S(i).ad, yontem{m}, lab{c});
            fprintf('   %7s %5s %10s %10s %9s %4s %-9s %8s\n', 't', 'kabul', 'nu', 'nu_y', 'ihlal', 'tur', 'durma', 't_plan');
            for j = 1:numel(R)
                fprintf('   %7.2f %5d %10.2e %10.2e %9.1e %4d %-9s %8.2f\n', R(j).t, R(j).ok, R(j).rap.nu_max, ...
                        R(j).rap.nu_y, R(j).rap.ihlal, R(j).n_tur, R(j).durma, R(j).t_plan);
            end
        end
    end
end

%% ---- rejections by physical defect nu ----
fprintf('\nRejections with nu >= 1e-5 (nu_y run -> sapma_sonum):\n');
for i = 1:4
    for m = 1:2
        n_o = 0;  n_n = 0;
        if ~isempty(ny.sims{i, m}.replan)
            R = ny.sims{i, m}.replan;  rp = [R.rap];  n_o = sum(~[R.ok] & [rp.nu_max] >= 1e-5);
        end
        if ~isempty(sims{i, m}.replan)
            R = sims{i, m}.replan;  rp = [R.rap];  n_n = sum(~[R.ok] & [rp.nu_max] >= 1e-5);
        end
        fprintf('   %-20s %-11s %d -> %d\n', S(i).ad, yontem{m}, n_o, n_n);
    end
end

%% ---- decision point ----
fprintf('\nDecision point: improved (more accepted and smaller e_pos than the nu_y run):\n');
for i = 1:4
    fprintf('   %-20s periodic %d, event %d   (e_pos worse: periodic %d, event %d)\n', ...
            S(i).ad, iyi(i, 1), iyi(i, 2), kotu(i, 1), kotu(i, 2));
end
if ~any(iyi(3:4, :), 'all')
    fprintf('   WARNING: no improvement in scenarios 3 and 4\n');
end
if any(kotu(2, :))
    fprintf('   WARNING: scenario 2 worse than the nu_y run\n');
end

fprintf('\nAcceptance: (1) %d  (2) %d  (3) %d   (4) scenario 1 identical: %d\n', ok1, ok2, ok3, all(d4 == 0));
assert(ok2, '(2) referans warm start does not reproduce the nu_y-threshold run');
assert(ok3, '(3) accepted plan outside tolerances');
fprintf('TEST SAPMA SONUM: GECTI\n');
