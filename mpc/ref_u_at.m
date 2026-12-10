function u = ref_u_at(ref, t)
% REF_U_AT  Reference input u_ref(t) of a reference struct (FOH between plan nodes).
%   u = REF_U_AT(ref, t) accepts a scalar or a row vector of times.
    u = zeros(size(ref.U_nodes, 1), numel(t));
    for i = 1:numel(t)
        u(:, i) = ref_interp_u(ref.t_nodes, ref.U_nodes, t(i), 'right');
    end
end
