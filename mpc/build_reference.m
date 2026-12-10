function ref = build_reference(X, U, sigma, params, dt, x0)
% BUILD_REFERENCE  Fine reference trajectory from an SCP plan.
%   ref = BUILD_REFERENCE(X, U, sigma, params, dt) builds the tracking
%   reference on a fixed grid t_j = j*dt (the last step may be shorter).
%   ref = BUILD_REFERENCE(..., x0) starts the flight from x0 instead of X(:,1).
%   All quantities are in SCALED units (as the planner); time in seconds.
%
%   u_ref(t): first-order hold (linear) between plan nodes.
%   x_ref(t): the plan flown from x0 with RK4 (single shooting). A dt step
%             that crosses a node time is split at the node (FOH kink).
%
%   Fields of ref:
%     t (1 x N+1), dt (1 x N)   grid times and step lengths
%     x (n_x x N+1)             reference state on the grid
%     u (n_u x N+1)             reference input on the grid
%     t_nodes (1 x K), X_nodes, U_nodes, sigma   the plan
%     x_at_nodes (n_x x K)      flown state at the node times
%     t_f                       final time

    if nargin < 5 || isempty(dt)
        dt = 0.1;
    end
    if nargin < 6 || isempty(x0)
        x0 = X(:, 1);
    end

    n_sub   = 11;                          % RK4 points per piece (10 steps, <= 0.01 s)
    t_nodes = [0, cumsum(sigma(1, :))];
    t_f     = t_nodes(end);
    K       = numel(t_nodes);

    % --- grid: j*dt, last step shorter (drop a tiny tail below 1e-9 s) ---
    t_grid = 0:dt:t_f;
    if t_f - t_grid(end) > 1e-9
        t_grid = [t_grid, t_f];
    else
        t_grid(end) = t_f;
    end
    N = numel(t_grid) - 1;

    x_ref = zeros(params.n_x, N + 1);
    x_ref(:, 1) = x0;
    x_at_nodes = zeros(params.n_x, K);
    x_at_nodes(:, 1) = x0;

    x = x0;
    for j = 1:N
        ta = t_grid(j);
        tb = t_grid(j + 1);
        % node times strictly inside (ta, tb] split the step
        inner = t_nodes(t_nodes > ta + 1e-12 & t_nodes < tb - 1e-12);
        cuts  = [ta, inner, tb];
        for c = 1:numel(cuts) - 1
            t0 = cuts(c);
            t1 = cuts(c + 1);
            u0 = ref_interp_u(t_nodes, U, t0, 'right');
            u1 = ref_interp_u(t_nodes, U, t1, 'left');
            y  = rk4(@dxdt, x, t1 - t0, n_sub, t0, t1 - t0, u0, u1, params);
            x  = y(:, end);
            % store the state at a node time
            k_hit = find(abs(t_nodes - t1) < 1e-9, 1);
            if ~isempty(k_hit)
                x_at_nodes(:, k_hit) = x;
            end
        end
        x_ref(:, j + 1) = x;
    end

    u_ref = zeros(params.n_u, N + 1);
    for j = 1:N + 1
        u_ref(:, j) = ref_interp_u(t_nodes, U, t_grid(j), 'right');
    end

    ref.t          = t_grid;
    ref.dt         = diff(t_grid);
    ref.x          = x_ref;
    ref.u          = u_ref;
    ref.t_nodes    = t_nodes;
    ref.X_nodes    = X;
    ref.U_nodes    = U;
    ref.sigma      = sigma;
    ref.x_at_nodes = x_at_nodes;
    ref.t_f        = t_f;
end
