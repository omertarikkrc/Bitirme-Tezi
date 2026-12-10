function u = ref_interp_u(t_nodes, U, t, side)
% REF_INTERP_U  First-order-hold input of a plan at time t.
%   u = REF_INTERP_U(t_nodes, U, t) linearly interpolates the node inputs U
%   (n_u x K) at time t (clamped to [t_nodes(1), t_nodes(end)]).
%   FOH is continuous, so 'side' ('left'/'right') only matters for the
%   segment index chosen exactly at a node; the value is the same.

    if nargin < 4
        side = 'right';
    end
    K = numel(t_nodes);
    t = min(max(t, t_nodes(1)), t_nodes(end));

    if strcmp(side, 'left')
        k = find(t_nodes < t, 1, 'last');       % segment ending at or after t
        if isempty(k), k = 1; end
    else
        k = find(t_nodes <= t, 1, 'last');      % segment starting at or before t
        if k == K, k = K - 1; end
    end
    s = (t - t_nodes(k)) / (t_nodes(k + 1) - t_nodes(k));
    u = U(:, k) + s*(U(:, k + 1) - U(:, k));
end
