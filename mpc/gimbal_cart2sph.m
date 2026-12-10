function u = gimbal_cart2sph(uc, u_cam)
% GIMBAL_CART2SPH  Tracker input -> planner/real-system input.
%   u = GIMBAL_CART2SPH(uc, u_cam)
%   uc    : 3 x n [T; dx; dy]
%   u_cam : 2 x n [delta_b; phi_b] (camera angles, passed through)
%   u     : 5 x n [T; delta_e; phi_e; delta_b; phi_b] with
%           delta_e = sqrt(dx^2 + dy^2) >= 0, phi_e = atan2(dy, dx).
%   The thrust vector of dynamics.m is identical for (delta_e, phi_e) and
%   (-delta_e, phi_e + pi), so the sign convention does not change the physics.
    d   = sqrt(uc(2, :).^2 + uc(3, :).^2);
    phi = atan2(uc(3, :), uc(2, :));
    u = [uc(1, :); d; phi; u_cam];
end
