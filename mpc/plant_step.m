function x = plant_step(x, ta, tb, ref, du, params)
% PLANT_STEP  Advance the real system (utils/dynamics.m, 15 states) over [ta, tb].
%   x = PLANT_STEP(x, ta, tb, ref, du, params)
%   Applied input: u(t) = u_ref(t) + du in Cartesian gimbal coordinates,
%   du = [dT; d_dx; d_dy] held constant over the step (ZOH). The result is
%   converted to (delta_e, phi_e) for dynamics.m; camera angles come from u_ref.
%   RK4 with the input evaluated at each stage time. A node time inside the
%   step splits it (FOH kink). Each piece uses n_sub RK4 points as in
%   build_reference, so du = 0 reproduces the reference flight.

    n_sub = 11;                                  % RK4 points per piece (10 steps)
    inner = ref.t_nodes(ref.t_nodes > ta + 1e-12 & ref.t_nodes < tb - 1e-12);
    cuts  = [ta, inner, tb];
    for c = 1:numel(cuts) - 1
        t0 = cuts(c);
        h  = (cuts(c + 1) - t0) / (n_sub - 1);
        for i = 1:n_sub - 1
            t  = t0 + (i - 1)*h;
            k1 = dynamics(x,            u_applied(t,         ref, du, 'right'), params);
            k2 = dynamics(x + 0.5*h*k1, u_applied(t + 0.5*h, ref, du, 'right'), params);
            k3 = dynamics(x + 0.5*h*k2, u_applied(t + 0.5*h, ref, du, 'right'), params);
            k4 = dynamics(x + h*k3,     u_applied(t + h,     ref, du, 'left'),  params);
            x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
        end
    end
end


function u = u_applied(t, ref, du, side)
% Real-system input at time t: reference FOH input plus the held correction.
    u5 = ref_interp_u(ref.t_nodes, ref.U_nodes, t, side);
    if all(du == 0)
        u = u5;                                  % exact reference input
    else
        u = gimbal_cart2sph(gimbal_sph2cart(u5) + du, u5(4:5));
    end
end
