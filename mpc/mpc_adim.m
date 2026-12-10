function [du, info, zu] = mpc_adim(ctrl, dx0, j, ref, lin, u_prev)
% MPC_ADIM  One tracking-MPC solve at reference step j.
%   [du, info] = MPC_ADIM(ctrl, dx0, j, ref, lin, u_prev)
%   dx0    : 14x1 measured deviation x - x_ref(t_j) (scaled)
%   j      : current reference step (time ref.t(j))
%   ref    : reference (build_reference), lin: LTV model (track_discretize)
%   u_prev : 3x1 previous applied Cartesian input (only with rate limits)
%   du     : 3x1 first correction [dT; d_dx; d_dy] (scaled); zeros on failure
%   info   : .ok, .errorcode, .t_solve, .n_real (steps before the reference end)
%   zu     : 3xN normalized optimal input sequence (du_k = diag(tol_u)*zu(:,k))
%
%   Near the end of the flight the horizon is shortened to the remaining
%   reference steps n_real < N. The fixed-size problem is padded with
%   A = 0, B = 0 so the padded states are zero; since P = Q, the stage cost
%   at step n_real equals the terminal cost of the shortened horizon.

    opts = ctrl.opts;
    N    = opts.N;
    Nref = numel(ref.dt);
    n_real = min(N, Nref - j + 1);

    At = cell(1, N);  Bt = cell(1, N);
    lbT = zeros(1, N);  ubT = zeros(1, N);
    gref = zeros(2, N);  rmax = zeros(1, N);
    uref_n = zeros(3, N);

    for k = 1:N
        if k <= n_real
            jj = j + k - 1;
            At{k} = ctrl.Dx_inv*lin.A(:, :, jj)*ctrl.Dx;
            Bt{k} = ctrl.Dx_inv*lin.B(:, :, jj)*ctrl.Du;
            uc = gimbal_sph2cart(ref.u(:, jj));
            lbT(k) = (opts.T_min - uc(1))/opts.tol_u(1);
            ubT(k) = (opts.T_max - uc(1))/opts.tol_u(1);
            gref(:, k) = uc(2:3)/opts.tol_u(2);
            if ref.x(4, jj) < opts.h_low
                rmax(k) = opts.delta_low/opts.tol_u(2);
            else
                rmax(k) = opts.delta_max/opts.tol_u(2);
            end
            uref_n(:, k) = uc./opts.tol_u;
        else
            At{k} = zeros(14);
            Bt{k} = zeros(14, 3);
            lbT(k) = -1e3;  ubT(k) = 1e3;
            gref(:, k) = 0;  rmax(k) = 1e3;
            uref_n(:, k) = uref_n(:, max(k - 1, 1));
        end
    end

    par = [{ctrl.Dx_inv*dx0}, At, Bt, {lbT, ubT, gref, rmax}];
    if opts.rate_limits
        par = [par, {u_prev./opts.tol_u, uref_n}];
    end

    t0 = tic;
    [sol, errorcode] = ctrl.P(par);
    info.t_solve = toc(t0);
    info.errorcode = errorcode;
    info.n_real = n_real;

    zu = sol{1};
    if errorcode ~= 0 || any(~isfinite(zu(:, 1)))
        du = zeros(3, 1);
        info.ok = false;
    else
        du = ctrl.Du*zu(:, 1);
        info.ok = true;
    end
end
