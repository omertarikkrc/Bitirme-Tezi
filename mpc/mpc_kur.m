function ctrl = mpc_kur(opts)
% MPC_KUR  Build the tracking MPC once as a YALMIP optimizer (MOSEK, SOCP).
%   ctrl = MPC_KUR(opts), opts from mpc_ayarlar.
%
%   Decision variables are normalized by the Bryson tolerances:
%     dx = Dx*zx, du = Du*zu,  Dx = diag(tol_x), Du = diag(tol_u)
%   so the cost  sum dx'Q dx + du'R du + dx_N'P dx_N  (Q = Dx^-2, R = Du^-2, P = Q)
%   becomes  sum |zx_k|^2 + |zu_k|^2 + |zx_N|^2.
%
%   Parameters (updated every step, all normalized):
%     z0            14x1     initial deviation
%     At{k}, Bt{k}  14x14, 14x3  Dx^-1*A_k*Dx, Dx^-1*B_k*Du
%     lbT, ubT      1xN      thrust bounds on zu(1,k): (T_min - T_ref)/tol_T ...
%     gref          2xN      reference gimbal (dx, dy)/tol_g
%     rmax          1xN      gimbal circle radius /tol_g
%     [u_prev       3x1      previous applied input, normalized (rate limits only)]
%     [uref         3xN      reference input, normalized (rate limits only)]
%   Output: zu (3xN), zx (14xN+1)

    N  = opts.N;
    nx = 14;
    nu = 3;

    zx = sdpvar(nx, N + 1, 'full');
    zu = sdpvar(nu, N, 'full');

    z0   = sdpvar(nx, 1);
    At   = cell(1, N);
    Bt   = cell(1, N);
    for k = 1:N
        At{k} = sdpvar(nx, nx, 'full');
        Bt{k} = sdpvar(nx, nu, 'full');
    end
    lbT  = sdpvar(1, N);
    ubT  = sdpvar(1, N);
    gref = sdpvar(2, N, 'full');
    rmax = sdpvar(1, N);

    cons = [zx(:, 1) == z0];
    for k = 1:N
        cons = [cons, zx(:, k + 1) == At{k}*zx(:, k) + Bt{k}*zu(:, k)]; %#ok<AGROW>
        cons = [cons, lbT(k) <= zu(1, k) <= ubT(k)]; %#ok<AGROW>
        cons = [cons, norm(gref(:, k) + zu(2:3, k)) <= rmax(k)]; %#ok<AGROW>
    end

    par = [{z0}, At, Bt, {lbT, ubT, gref, rmax}];

    if opts.rate_limits
        % applied input u = u_ref + du; normalized: v = uref + zu (per channel)
        u_prev = sdpvar(nu, 1);
        uref   = sdpvar(nu, N, 'full');
        dTmax  = opts.Tdot_max*opts.dt/opts.tol_u(1);
        dgmax  = opts.gdot_max*opts.dt/opts.tol_u(2);
        v = uref + zu;
        v_prev = [u_prev, v(:, 1:N-1)];
        for k = 1:N
            cons = [cons, -dTmax <= v(1, k) - v_prev(1, k) <= dTmax]; %#ok<AGROW>
            cons = [cons, norm(v(2:3, k) - v_prev(2:3, k)) <= dgmax]; %#ok<AGROW>
        end
        par = [par, {u_prev, uref}];
    end

    cost = sum(zx(:).^2) + sum(zu(:).^2);   % P = Q: terminal term = last column of zx

    ops = sdpsettings('solver', 'mosek', 'verbose', opts.solver_verbose);
    if isfield(opts, 'mosek_tol') && ~isempty(opts.mosek_tol)
        ops = sdpsettings(ops, ...
            'mosek.MSK_DPAR_INTPNT_CO_TOL_REL_GAP', opts.mosek_tol, ...
            'mosek.MSK_DPAR_INTPNT_CO_TOL_PFEAS',   opts.mosek_tol, ...
            'mosek.MSK_DPAR_INTPNT_CO_TOL_DFEAS',   opts.mosek_tol);
    end
    ctrl.P    = optimizer(cons, cost, ops, par, {zu, zx});
    ctrl.opts = opts;
    ctrl.Dx   = diag(opts.tol_x);
    ctrl.Du   = diag(opts.tol_u);
    ctrl.Dx_inv = diag(1./opts.tol_x);
    ctrl.Du_inv = diag(1./opts.tol_u);
end
