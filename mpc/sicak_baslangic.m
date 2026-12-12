function ilk_tahmin = sicak_baslangic(ref, t_simdi, x_simdi, K, params, yontem)
% SICAK_BASLANGIC  Warm start for replanning from the rest of the current plan.
%   ilk_tahmin = SICAK_BASLANGIC(ref, t_simdi, x_simdi, K, params)
%   ilk_tahmin = SICAK_BASLANGIC(ref, t_simdi, x_simdi, K, params, yontem)
%   ref     : current reference (build_reference), time local to its plan
%   t_simdi : current time on the same clock as ref.t (a grid time)
%   x_simdi : 15x1 measured state (scaled)
%   K       : number of nodes (15)
%   params  : scaled params (for the RK4 flight of the old plan)
%   yontem  : 'referans' (default, Faz 1 method) | 'sapma_sonum'
%
%   Node times follow the old plan so that the FOH input profile is kept:
%     1. nodes = [t_simdi, old plan nodes after t_simdi]
%     2. if the first (partial) interval is shorter than the new min_sigma
%        (0.5*t_kalan/(K-1)), the next old node is dropped
%     3. the longest interval is split at its midpoint until there are K nodes
%        (FOH is linear inside an old interval, so splitting keeps u(t))
%   X: the old plan flown from x_ref (exact RK4 with u_ref, as build_reference)
%      to each node time. U: FOH of the old plan at the node times.
%   The first node is the measured state; y is re-based to start at 0.
%
%   yontem = 'referans': X(:, k) = X_old(:, k) for k >= 2 (jump at node 2).
%   yontem = 'sapma_sonum': the measured deviation fades out along the nodes
%   (node times, U and sigma as in 'referans'):
%     dx0       = x_simdi(1:14) - X_old(1:14, 1)
%     s_k       = (tn(k) - tn(1)) / (tn(K) - tn(1))      (0 at node 1, 1 at node K)
%     X(1:14,k) = X_old(1:14, k) + (1 - s_k)*dx0
%     X(8:11,k) normalized to unit length for k = 2..K
%   In both methods X(:, 1) = x_simdi exactly and y (state 15) is handled the
%   same way (re-based to the old plan's value at tn(1), X(15, 1) = 0).

    if nargin < 6 || isempty(yontem)
        yontem = 'referans';
    end
    if ~any(strcmp(yontem, {'referans', 'sapma_sonum'}))
        error('sicak_baslangic: unknown method ''%s''', yontem);
    end

    t_f     = ref.t_f;
    t_kalan = t_f - t_simdi;
    min_s   = 0.5*t_kalan/(K - 1);

    t_old = ref.t_nodes;
    tn = [t_simdi, t_old(t_old > t_simdi + 1e-9)];
    if numel(tn) > 2 && tn(2) - tn(1) < min_s
        tn(2) = [];
    end
    while numel(tn) > K                          % (only if K changed) merge shortest
        [~, i] = min(diff(tn(1:end-1)));
        tn(i + 1) = [];
    end
    while numel(tn) < K
        [~, i] = max(diff(tn));
        tn = [tn(1:i), 0.5*(tn(i) + tn(i + 1)), tn(i+1:end)];
    end

    % --- states: old plan flown from the reference grid to each node time ---
    X = zeros(15, K);
    for k = 1:K
        j = find(ref.t <= tn(k) + 1e-12, 1, 'last');
        if abs(ref.t(j) - tn(k)) < 1e-12
            X(:, k) = ref.x(:, j);
        else
            X(:, k) = plant_step(ref.x(:, j), ref.t(j), tn(k), ref, zeros(3, 1), params);
        end
    end
    X(15, :) = max(X(15, :) - X(15, 1), 0);
    if strcmp(yontem, 'sapma_sonum')
        dx0 = x_simdi(1:14) - X(1:14, 1);
        dx0 = dx0(:);
        s_k = (tn - tn(1)) / (tn(K) - tn(1));
        X(1:14, :) = X(1:14, :) + dx0*(1 - s_k);
        for k = 2:K
            X(8:11, k) = X(8:11, k) / norm(X(8:11, k));
        end
    end
    X(:, 1) = x_simdi(:);
    X(15, 1) = 0;

    U = zeros(size(ref.U_nodes, 1), K);
    for k = 1:K
        U(:, k) = ref_interp_u(ref.t_nodes, ref.U_nodes, tn(k), 'right');
    end

    ilk_tahmin.X     = X;
    ilk_tahmin.U     = U;
    ilk_tahmin.sigma = diff(tn);
    ilk_tahmin.t_nodes = tn;
end
