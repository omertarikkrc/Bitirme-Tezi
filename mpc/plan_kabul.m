function [ok, rap] = plan_kabul(plan, info, tol)
% PLAN_KABUL  Acceptance check of a new plan from scp_planla.
%   [ok, rap] = PLAN_KABUL(plan, info, tol)
%   plan : scp_planla output (X_new, U_new, sigma_new)
%   info : scp_planla info (info.params is the planning params, with x_init)
%   tol  : .nu   max nonlinear defect |X - integrate_multiple| of the
%                physical states 1-14 (scaled), default 1e-5
%          .nu_y max defect of the STC state y (15), default beta_ctcs (1e-4):
%                y only counts constraint violation; CTCS already limits its
%                growth per interval to beta_ctcs
%          .cons max constraint violation (scaled units), default 1e-5
%                (MOSEK equality accuracy of the subproblem is ~5e-6)
%   Accept if: the solver reported no problem, all values finite,
%   the nonlinear defect nu is small and no constraint of rl_cons_fcn is violated.

    p = info.params;
    if nargin < 3 || isempty(tol)
        tol = struct();
    end
    if ~isfield(tol, 'nu'),   tol.nu   = 1e-5;        end
    if ~isfield(tol, 'nu_y'), tol.nu_y = p.beta_ctcs; end
    if ~isfield(tol, 'cons'), tol.cons = 1e-5;        end
    X = plan.X_new;  U = plan.U_new;  s = plan.sigma_new;
    K = p.K;  n_x = p.n_x;

    rap.finite = all(isfinite([X(:); U(:); s(:)]));
    rap.cozucu_ok = info.cozucu_uyari == 0;

    if rap.finite
        X_nl = X;
        X_nl(:, 2:end) = integrate_multiple(X, U, s, p);
        nu = X - X_nl;
        rap.nu_max = max(abs(nu(1:n_x-1, :)), [], 'all');
        rap.nu_y   = max(abs(nu(n_x, :)));
    else
        rap.nu_max = Inf;
        rap.nu_y   = Inf;
    end

    v = [];
    v(end+1) = max(p.min_sigma - s);                               % sigma bounds
    v(end+1) = max(s - p.max_sigma);
    v(end+1) = max(abs(X(:, 1) - p.x_init));                       % initial state
    v(end+1) = max(abs(X(2:n_x-1, K) - p.x_final(2:n_x-1)));       % final state
    v(end+1) = max(X(n_x, 2:K) - X(n_x, 1:K-1) - p.beta_ctcs);     % CTCS
    v(end+1) = max(p.m_dry - X(1, :));                             % dry mass
    v(end+1) = max(U(1, :) - p.T_max);                             % thrust
    v(end+1) = max(p.T_min_aft - U(1, :));
    v(end+1) = max(abs(U(2, :)) - p.delta_engine_max*pi/180);      % gimbal
    v(end+1) = max(abs(U(4, :)) - p.delta_boresight_max*pi/180);   % boresight
    rap.ihlal_hepsi = v;
    rap.ihlal = max([v, 0]);

    rap.converged = info.converged;
    rap.t_f = sum(s);
    ok = rap.finite && rap.cozucu_ok && rap.nu_max < tol.nu && rap.nu_y < tol.nu_y && ...
         rap.ihlal < tol.cons;
    rap.tol = tol;
    rap.ok = ok;
end
