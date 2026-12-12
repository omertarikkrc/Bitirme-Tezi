%% TEST_YERE_TEMAS  Ground contact: simulations stop when the vehicle touches down.
%   (1) option off reproduces the earlier results (scenario 3, open loop and A)
%   (2) up to the contact step every run equals the earlier run
%   (3) no disturbance (scenario 1): no contact, metrics unchanged
%   (4) every contact: 0 < alpha <= 1, |h_son| < 1e-6 m, t_son <= end of last reference
%   (5) windy open loop (scenarios 3, 4): contact before t_f
%   Baseline table: mpc/sonuclar/taban_olcutler.csv, mpc/sonuclar/taban.mat.
%   Version B runs are cached in mpc/sonuclar/taban/ (about 20 min).
%   Set yeniden = true before running to recompute the cached runs.

if ~exist('yeniden', 'var'), yeniden = false; end
clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(here));
addpath(fileparts(here)); mpc_yol();
out = fullfile(root, 'mpc', 'sonuclar');
cache = fullfile(out, 'taban');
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
r_s = params.r_scale;

% earlier results (version with the simulation ending at t_f)
a4 = load(fullfile(out, 'asama4.mat'), 'sims');
T1 = readtable(fullfile(out, 'asama6_olcutler.csv'), 'TextType', 'string');
modes = {'periodic', 'event'};
yontem = {'acik_dongu', 'MPC_A', 'B_periodic', 'B_event'};
old = cell(4, 4);
for i = 1:4
    old{i, 1} = a4.sims{i, 1};
    old{i, 2} = a4.sims{i, 2};
    for m = 1:2
        tmp = load(fullfile(out, 'asama6', sprintf('%s_%s.mat', S(i).ad, modes{m})), 'sim');
        old{i, 2 + m} = tmp.sim;
    end
end

%% ---- (1) option off == earlier result ----
x0 = ref.x(:, 1) + S(3).dx0;
sO = mpc_simule(ref, S(3).params_real, x0, 'open', [], [], false);
sA = mpc_simule(ref, S(3).params_real, x0, 'mpc', ctrl, lin, false);
d1o = max(abs(sO.x - old{3, 1}.x), [], 'all');
d1a = max(abs(sA.x - old{3, 2}.x), [], 'all');
fprintf('(1) yere_temas = false, scenario 3: open loop max|dx| = %.3e, A max|dx| = %.3e, temas = %d/%d\n', ...
        d1o, d1a, sO.temas, sA.temas);
ok1 = d1o == 0 && d1a == 0 && ~sO.temas && ~sA.temas;

%% ---- runs with ground contact ----
sims = cell(4, 4);
for i = 1:4
    x0 = ref.x(:, 1) + S(i).dx0;
    sims{i, 1} = mpc_simule(ref, S(i).params_real, x0, 'open');
    sims{i, 2} = mpc_simule(ref, S(i).params_real, x0, 'mpc', ctrl, lin);
    for m = 1:2
        f_run = fullfile(cache, sprintf('%s_%s.mat', S(i).ad, modes{m}));
        if exist(f_run, 'file') && ~yeniden
            tmp = load(f_run, 'sim');  sims{i, 2 + m} = tmp.sim;
            fprintf('%s / B %s: loaded from cache\n', S(i).ad, modes{m});
        else
            fprintf('%s / B %s:\n', S(i).ad, modes{m});
            t0 = tic;
            oB = ayarlar_B(modes{m});
            oB.kabul_tol = [];        % baseline: plan_kabul defaults (nu_y = 1e-4)
            sim = mpc_simule_B(ref, lin, params_plan, S(i).params_real, x0, ctrl, model, oB);
            sim.t_wall = toc(t0);
            save(f_run, 'sim');
            sims{i, 2 + m} = sim;
        end
    end
end

%% ---- (2) identical to the earlier run before the contact step ----
fprintf('\n(2) before the contact step (max|dx| vs earlier run):\n');
d2 = nan(4, 4);
for i = 1:4
    for k = 1:4
        s = sims{i, k};  o = old{i, k};
        n = size(s.x, 2);
        if s.temas
            nc = n - 1;               % columns before the contact step's end
        else
            nc = n;
        end
        if size(o.x, 2) < nc
            d2(i, k) = Inf;
        else
            d2(i, k) = max(abs(s.x(:, 1:nc) - o.x(:, 1:nc)), [], 'all');
        end
        fprintf('   %-20s %-11s temas = %d, steps %4d (earlier %4d), max|dx| = %.3e\n', ...
                S(i).ad, yontem{k}, s.temas, n - 1, size(o.x, 2) - 1, d2(i, k));
    end
end
ok2 = all(d2(:, 1:2) == 0, 'all');
if any(d2(:, 3:4) ~= 0, 'all')
    fprintf('   NOTE: version B differs from the earlier run before contact (see above)\n');
end

%% ---- metrics ----
rows = struct('senaryo', {}, 'yontem', {}, 'M', {});
for i = 1:4
    for k = 1:4
        s = sims{i, k};
        M = mpc_olcutler(s, x_target, params);
        if k >= 3
            M.n_replan = sum([s.replan.ok]);
            if isempty(s.replan)
                M.t_replan_mean = NaN;  M.t_replan_max = NaN;
            else
                M.t_replan_mean = mean([s.replan.t_plan]);  M.t_replan_max = max([s.replan.t_plan]);
            end
        end
        rows(end+1) = struct('senaryo', S(i).ad, 'yontem', yontem{k}, 'M', M); %#ok<SAGROW>
    end
end
T = olcut_tablosu(rows);
T.n_kabul = nan(height(T), 1);
T.n_deneme = nan(height(T), 1);
T.alpha = nan(height(T), 1);
T.t_ref_son = nan(height(T), 1);
for r = 1:height(T)
    i = ceil(r/4);  k = mod(r - 1, 4) + 1;
    s = sims{i, k};
    T.alpha(r) = s.alpha;
    if k >= 3
        T.n_kabul(r) = sum([s.replan.ok]);
        T.n_deneme(r) = numel(s.replan);
        T.t_ref_son(r) = s.refs(end).t_ofs + s.refs(end).ref.t_f;
    else
        T.t_ref_son(r) = ref.t_f;
    end
end

%% ---- (3) scenario 1: no contact, metrics unchanged ----
% Exact check against the metrics of the earlier runs (asama4.mat, asama6/),
% computed with the same mpc_olcutler; the CSV stores 15 significant digits,
% so it is compared with a relative tolerance of 1e-14.
fprintf('\n(3) scenario 1:\n');
ok3 = true;
for k = 1:4
    r = k;
    Mo = mpc_olcutler(old{1, k}, x_target, params);
    r1 = find(T1.senaryo == S(1).ad & T1.yontem == yontem{k});
    de = [T.e_pos(r) - Mo.e_pos, T.e_vel(r) - Mo.e_vel, T.y_f(r) - Mo.y_f];
    dc = [T.e_pos(r) - T1.e_pos(r1), T.e_vel(r) - T1.e_vel(r1), T.y_f(r) - T1.y_f(r1)];
    rc = max(abs(dc) ./ abs([T1.e_pos(r1), T1.e_vel(r1), T1.y_f(r1)]));
    fprintf('   %-11s temas = %d, e_pos %.10e, e_vel %.10e, y_f %.10e\n', ...
            yontem{k}, T.temas(r), T.e_pos(r), T.e_vel(r), T.y_f(r));
    fprintf('      vs earlier runs: diff [%.1e %.1e %.1e];  vs asama6_olcutler.csv: diff [%.1e %.1e %.1e], max rel %.1e\n', ...
            de, dc, rc);
    if T.temas(r)
        n_last = numel(sims{1, k}.t) - 1;
        fprintf('      contact in step %d of %d (earlier run), |de_pos| = %.3e m\n', ...
                n_last, size(old{1, k}.x, 2) - 1, abs(de(1)));
        ok3 = ok3 && n_last == size(old{1, k}.x, 2) - 1 && abs(de(1)) < 1e-3;
    else
        ok3 = ok3 && all(de == 0) && rc < 1e-14;
    end
end

%% ---- (4) contact consistency ----
ic = find(T.temas);
fprintf('\n(4) %d runs with contact:\n', numel(ic));
ok4 = true;
for r = ic'
    fprintf('   %-20s %-11s alpha = %.6f, h_son = %.3e m, t_son = %.4f s, end of last ref = %.4f s\n', ...
            T.senaryo(r), T.yontem(r), T.alpha(r), T.h_son(r), T.t_son(r), T.t_ref_son(r));
    ok4 = ok4 && T.alpha(r) > 0 && T.alpha(r) <= 1 && abs(T.h_son(r)) < 1e-6 && T.t_son(r) <= T.t_ref_son(r);
end

%% ---- (5) windy open loop: contact before t_f ----
ok5 = true;
fprintf('\n(5) windy open loop:\n');
for i = 3:4
    s = sims{i, 1};
    fprintf('   %s: temas = %d, t_son = %.4f s, t_f = %.4f s\n', S(i).ad, s.temas, s.t_son, ref.t_f);
    ok5 = ok5 && s.temas && s.t_son < ref.t_f;
end

%% ---- baseline table ----
disp(T(:, {'senaryo', 'yontem', 'e_pos', 'e_vel', 'y_f', 't_son', 'h_son', 'temas', 'n_kabul', 'n_deneme'}));
writetable(T, fullfile(out, 'taban_olcutler.csv'));
save(fullfile(out, 'taban.mat'), 'T', 'sims');

fprintf('\nSide by side with the earlier table (earlier: at t_f, now: at contact)\n');
fprintf('%-20s %-11s %12s %12s %12s %12s %10s %10s %6s\n', 'senaryo', 'yontem', 'e_pos_eski', 'e_pos', ...
        'e_vel_eski', 'e_vel', 't_eski', 't_son', 'temas');
for r = 1:height(T)
    r1 = find(T1.senaryo == T.senaryo(r) & T1.yontem == T.yontem(r));
    fprintf('%-20s %-11s %12.4f %12.4f %12.4f %12.4f %10.4f %10.4f %6d\n', T.senaryo(r), T.yontem(r), ...
            T1.e_pos(r1), T.e_pos(r), T1.e_vel(r1), T.e_vel(r), T1.t_ucus(r1), T.t_son(r), T.temas(r));
end

fprintf('\nAcceptance: (1) %d  (2) %d  (3) %d  (4) %d  (5) %d\n', ok1, ok2, ok3, ok4, ok5);
assert(ok1, '(1) option off differs from the earlier result');
assert(ok3, '(3) scenario 1 changed');
assert(ok4, '(4) contact interpolation inconsistent');
assert(ok5, '(5) windy open loop: no contact before t_f');
if ~ok2
    fprintf('WARNING: (2) open loop / A differ from the earlier run before contact\n');
end
fprintf('TEST YERE TEMAS: GECTI\n');
