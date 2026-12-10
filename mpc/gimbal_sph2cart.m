function uc = gimbal_sph2cart(u)
% GIMBAL_SPH2CART  Planner input -> tracker input.
%   uc = GIMBAL_SPH2CART(u), u: 5 x n [T; delta_e; phi_e; delta_b; phi_b]
%   uc: 3 x n [T; dx; dy] with dx = delta_e*cos(phi_e), dy = delta_e*sin(phi_e).
    uc = [u(1, :);
          u(2, :).*cos(u(3, :));
          u(2, :).*sin(u(3, :))];
end
