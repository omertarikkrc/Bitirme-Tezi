function sim = mpc_simule(ref, params_real, x0, mode, ctrl, lin, yere_temas)
% MPC_SIMULE  Closed-loop (tracking MPC) or open-loop flight along a reference.
%   sim = MPC_SIMULE(ref, params_real, x0, 'open')
%   sim = MPC_SIMULE(ref, params_real, x0, 'mpc', ctrl, lin)
%   sim = MPC_SIMULE(ref, params_real, x0, mode, ctrl, lin, yere_temas)
%   ref         : reference (build_reference), scaled
%   params_real : scaled params of the REAL system (may contain wind)
%   x0          : 15x1 true initial state (scaled)
%   'open'      : plan input u_ref(t) applied without feedback
%   'mpc'       : u = u_ref(t) + du_k, du_k from mpc_adim (held over the step)
%   yere_temas  : stop at ground contact (default true; ctrl, lin may be [] in
%                 'open' mode). After each real-system step with altitude
%                 x(4) <= 0 the contact instant is found by linear
%                 interpolation inside the step (temas_ara) and the run ends
%                 there. false: always run to the end of the reference.
%
%   sim.t (1xN+1), sim.x (15xN+1) true states on the grid,
%   sim.du (3xN) applied corrections, sim.u_cart (3xN) applied Cartesian input
%   at the step start, sim.t_solve, sim.ok (1xN), sim.n_fail,
%   sim.temas (true if stopped at ground contact), sim.t_son (final time [s]),
%   sim.alpha (interpolation fraction of the contact step, NaN without contact)

    if nargin < 7 || isempty(yere_temas)
        yere_temas = true;
    end
    Nref = numel(ref.dt);
    x = x0;
    sim.t = ref.t;
    sim.x = zeros(15, Nref + 1);
    sim.x(:, 1) = x;
    sim.du = zeros(3, Nref);
    sim.u_cart = zeros(3, Nref);
    sim.t_solve = nan(1, Nref);
    sim.ok = true(1, Nref);
    sim.errorcode = zeros(1, Nref);

    temas = false;
    alpha = NaN;
    u_prev = gimbal_sph2cart(ref.u(:, 1));
    for j = 1:Nref
        du = zeros(3, 1);
        if strcmp(mode, 'mpc')
            dx0 = x(1:14) - ref.x(1:14, j);
            [du, info] = mpc_adim(ctrl, dx0, j, ref, lin, u_prev);
            sim.t_solve(j) = info.t_solve;
            sim.ok(j) = info.ok;
            sim.errorcode(j) = info.errorcode;
        end
        x_a = x;
        x = plant_step(x, ref.t(j), ref.t(j + 1), ref, du, params_real);
        sim.x(:, j + 1) = x;
        sim.du(:, j) = du;
        sim.u_cart(:, j) = gimbal_sph2cart(ref.u(:, j)) + du;
        u_prev = sim.u_cart(:, j);
        if yere_temas && x(4) <= 0
            [sim.t(j + 1), sim.x(:, j + 1), alpha] = temas_ara(ref.t(j), x_a, ref.t(j + 1), x);
            sim.t = sim.t(1:j + 1);
            sim.x = sim.x(:, 1:j + 1);
            sim.du = sim.du(:, 1:j);
            sim.u_cart = sim.u_cart(:, 1:j);
            sim.t_solve = sim.t_solve(1:j);
            sim.ok = sim.ok(1:j);
            sim.errorcode = sim.errorcode(1:j);
            temas = true;
            break
        end
    end
    sim.n_fail = sum(~sim.ok);
    sim.mode = mode;
    sim.temas = temas;
    sim.t_son = sim.t(end);
    sim.alpha = alpha;
end
