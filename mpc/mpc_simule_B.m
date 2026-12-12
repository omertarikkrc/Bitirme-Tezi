function sim = mpc_simule_B(ref, lin, params_plan, params_real, x0, ctrl, model, oB)
% MPC_SIMULE_B  Version B: tracking MPC with replanning.
%   sim = MPC_SIMULE_B(ref, lin, params_plan, params_real, x0, ctrl, model, oB)
%   ref, lin    : reference and LTV model of the initial plan
%   params_plan : scaled planner params with CasADi functions (no wind)
%   params_real : scaled params of the real system (may contain wind_I)
%   x0          : 15x1 true initial state (scaled)
%   ctrl        : tracking MPC (mpc_kur), model: track_model
%   oB          : settings (ayarlar_B); oB.replan_mode = 'none' gives version A;
%                 oB.yere_temas (default true): stop at ground contact as in
%                 mpc_simule (linear interpolation inside the step, temas_ara);
%                 oB.sicak_yontem (default 'referans'): warm start method of
%                 sicak_baslangic ('referans' | 'sapma_sonum')
%
%   Each step j of the current reference (local time ref.t(j), global time
%   t_ofs + ref.t(j)):
%     1. measure dx = x - x_ref; e = |dx ./ tol_x| (= sqrt(dx'*Q*dx))
%     2. replanning test ('periodic': every T_periyot s; 'event': e > e_esik
%        for t_tut s); never within t_bekle s of the last plan nor in the last
%        t_son s of the current plan
%     3. replanning: warm start from the rest of the current plan, scp_planla,
%        plan_kabul; if accepted, rebuild reference (from the measured state)
%        and LTV model and restart at local step 1; otherwise keep the old plan
%     4. MPC step and real-system step (plant_step) as in mpc_simule
%
%   sim.t, sim.x, sim.du, sim.u_cart, sim.t_solve, sim.ok, sim.e (per step),
%   sim.replan (struct array: t, t_rem, ok, t_plan, t_disc, n_tur, durma, rap),
%   sim.n_fail, sim.refs (references used, with their global offset),
%   sim.temas, sim.t_son [s], sim.alpha (as in mpc_simule)

    opts = ctrl.opts;
    mode = oB.replan_mode;
    K = params_plan.K;
    yere_temas = ~isfield(oB, 'yere_temas') || oB.yere_temas;
    if isfield(oB, 'sicak_yontem') && ~isempty(oB.sicak_yontem)
        sicak_yontem = oB.sicak_yontem;
    else
        sicak_yontem = 'referans';
    end
    temas = false;
    alpha = NaN;

    t_ofs = 0;            % global time of the current reference's t = 0
    t_last = 0;           % global time of the last (re)plan (initial plan at 0)
    t_above = NaN;        % global time e went above the threshold
    x = x0;
    j = 1;

    n_max = 10*numel(ref.dt);
    T  = nan(1, n_max + 1);   X  = nan(15, n_max + 1);
    DU = nan(3, n_max);       UC = nan(3, n_max);
    TS = nan(1, n_max);       OK = true(1, n_max);   E = nan(1, n_max);
    T(1) = 0;  X(:, 1) = x;
    n = 0;
    replan = struct('t', {}, 't_rem', {}, 'ok', {}, 't_plan', {}, 't_disc', {}, 'n_tur', {}, ...
                    'durma', {}, 'rap', {});
    refs = struct('t_ofs', {0}, 'ref', {ref});
    u_prev = gimbal_sph2cart(ref.u(:, 1));

    while j <= numel(ref.dt)
        t_glob = t_ofs + ref.t(j);
        dx0 = x(1:14) - ref.x(1:14, j);
        e = norm(dx0 ./ opts.tol_x);

        % ---- replanning test ----
        do_replan = false;
        t_rem = ref.t_f - ref.t(j);
        allowed = ~strcmp(mode, 'none') && t_rem > oB.t_son + 1e-9 && ...
                  t_glob - t_last >= oB.t_bekle - 1e-9;
        if strcmp(mode, 'event')
            if e > oB.e_esik
                if isnan(t_above), t_above = t_glob; end
            else
                t_above = NaN;
            end
        end
        if allowed
            switch mode
                case 'periodic'
                    do_replan = t_glob - t_last >= oB.T_periyot - 1e-9;
                case 'event'
                    do_replan = ~isnan(t_above) && t_glob - t_above >= oB.t_tut - 1e-9;
            end
        end

        if do_replan
            t_last = t_glob;
            guess = sicak_baslangic(ref, ref.t(j), x, K, params_plan, sicak_yontem);
            [plan, info] = scp_planla(x, guess, params_plan, oB.tur);
            [ok_p, rap] = plan_kabul(plan, info, oB.kabul_tol);
            t_disc = NaN;
            if ok_p
                t0 = tic;
                ref = build_reference(plan.X_new, plan.U_new, plan.sigma_new, params_plan, opts.dt, x);
                lin = track_discretize(ref, model);
                t_disc = toc(t0);
                t_ofs = t_glob;
                j = 1;
                refs(end+1) = struct('t_ofs', t_ofs, 'ref', ref); %#ok<AGROW>
                dx0 = x(1:14) - ref.x(1:14, j);
                t_above = NaN;
            end
            replan(end+1) = struct('t', t_glob, 't_rem', t_rem, 'ok', ok_p, 't_plan', info.t_plan, ...
                't_disc', t_disc, 'n_tur', info.n_tur, 'durma', info.durma, 'rap', rap); %#ok<AGROW>
            if oB.verbose
                fprintf('   replan t = %6.2f s: ok = %d, %2d it (%s), %.1f s, t_f new = %.3f s, nu = %.2e, nu_y = %.2e, viol = %.1e, warn = %d\n', ...
                        t_glob, ok_p, info.n_tur, info.durma, info.t_plan, rap.t_f, rap.nu_max, rap.nu_y, rap.ihlal, info.cozucu_uyari);
            end
        end

        % ---- MPC and real-system step ----
        [du, info_m] = mpc_adim(ctrl, dx0, j, ref, lin, u_prev);
        x_a = x;
        x = plant_step(x, ref.t(j), ref.t(j + 1), ref, du, params_real);
        n = n + 1;
        T(n + 1) = t_ofs + ref.t(j + 1);
        X(:, n + 1) = x;
        DU(:, n) = du;
        UC(:, n) = gimbal_sph2cart(ref.u(:, j)) + du;
        TS(n) = info_m.t_solve;
        OK(n) = info_m.ok;
        E(n) = norm(dx0 ./ opts.tol_x);
        u_prev = UC(:, n);
        if yere_temas && x(4) <= 0
            [T(n + 1), X(:, n + 1), alpha] = temas_ara(T(n), x_a, T(n + 1), x);
            temas = true;
            break
        end
        j = j + 1;
    end

    sim.t = T(1:n + 1);
    sim.x = X(:, 1:n + 1);
    sim.du = DU(:, 1:n);
    sim.u_cart = UC(:, 1:n);
    sim.t_solve = TS(1:n);
    sim.ok = OK(1:n);
    sim.e = E(1:n);
    sim.n_fail = sum(~sim.ok);
    sim.replan = replan;
    sim.refs = refs;
    sim.mode = mode;
    sim.temas = temas;
    sim.t_son = sim.t(end);
    sim.alpha = alpha;
end
