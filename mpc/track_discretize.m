function lin = track_discretize(ref, model, j_list)
% TRACK_DISCRETIZE  Discrete LTV model of the tracker along the reference.
%   lin = TRACK_DISCRETIZE(ref, model) for all reference steps,
%   lin = TRACK_DISCRETIZE(ref, model, j_list) only for the steps j_list.
%
%   For step j ([t_j, t_j+1], length ref.dt(j)):
%     dx_{j+1} = A(:,:,j)*dx_j + B(:,:,j)*du_j      (du held constant: ZOH)
%   Same variational-equation approach as utils/dVdt + calculate_discretization:
%     x'   = f(x, u_ref(t))
%     Phi' = A(t)*Phi,         Phi(t_j) = I
%     G'   = A(t)*G + B(t),    G(t_j)   = 0          (ZOH: B_k = Bm + Bp)
%   integrated with RK4 from x_ref(t_j). A node time inside the step splits it
%   (the FOH input has a kink there), as in build_reference.
%   u_ref(t) is the planner FOH input mapped to Cartesian gimbal angles.
%
%   lin.A (14x14xN), lin.B (14x3xN), lin.x_end (14xN): flown end state of each
%   step (equals ref.x(1:14, j+1) up to integration error).

    n_sub = 6;                                   % RK4 points per piece (5 steps)
    N = numel(ref.dt);
    if nargin < 3 || isempty(j_list)
        j_list = 1:N;
    end
    nx = model.n_x;
    nu = model.n_u;

    lin.A = nan(nx, nx, N);
    lin.B = nan(nx, nu, N);
    lin.x_end = nan(nx, N);

    for j = j_list
        ta = ref.t(j);
        tb = ref.t(j + 1);
        inner = ref.t_nodes(ref.t_nodes > ta + 1e-12 & ref.t_nodes < tb - 1e-12);
        cuts  = [ta, inner, tb];

        x   = ref.x(1:14, j);
        Phi = eye(nx);
        G   = zeros(nx, nu);
        for c = 1:numel(cuts) - 1
            t0 = cuts(c);
            h  = (cuts(c + 1) - t0) / (n_sub - 1);
            for i = 1:n_sub - 1
                t = t0 + (i - 1)*h;
                [k1x, k1P, k1G] = var_rhs(x,              Phi,              G,              t,         ref, model, 'right');
                [k2x, k2P, k2G] = var_rhs(x + 0.5*h*k1x,  Phi + 0.5*h*k1P,  G + 0.5*h*k1G,  t + 0.5*h, ref, model, 'right');
                [k3x, k3P, k3G] = var_rhs(x + 0.5*h*k2x,  Phi + 0.5*h*k2P,  G + 0.5*h*k2G,  t + 0.5*h, ref, model, 'right');
                [k4x, k4P, k4G] = var_rhs(x + h*k3x,      Phi + h*k3P,      G + h*k3G,      t + h,     ref, model, 'left');
                x   = x   + h/6*(k1x + 2*k2x + 2*k3x + k4x);
                Phi = Phi + h/6*(k1P + 2*k2P + 2*k3P + k4P);
                G   = G   + h/6*(k1G + 2*k2G + 2*k3G + k4G);
            end
        end
        lin.A(:, :, j) = Phi;
        lin.B(:, :, j) = G;
        lin.x_end(:, j) = x;
    end
end


function [dx, dPhi, dG] = var_rhs(x, Phi, G, t, ref, model, side)
% Right-hand side of the state + variational equations at time t.
    u5 = ref_interp_u(ref.t_nodes, ref.U_nodes, t, side);
    uc = gimbal_sph2cart(u5);
    A  = full(model.A_func(x, uc));
    B  = full(model.B_func(x, uc));
    dx   = full(model.f_func(x, uc));
    dPhi = A*Phi;
    dG   = A*G + B;
end
