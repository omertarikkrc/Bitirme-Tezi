function [t_c, x_c, alpha] = temas_ara(t_a, x_a, t_b, x_b)
% TEMAS_ARA  Ground-contact instant inside one simulation step.
%   [t_c, x_c, alpha] = TEMAS_ARA(t_a, x_a, t_b, x_b)
%   t_a, x_a : time and 15x1 state at the step start (altitude x_a(4) > 0)
%   t_b, x_b : time and 15x1 state at the step end   (altitude x_b(4) <= 0)
%   Linear interpolation of the altitude h = x(4) (r_z, scaled):
%     alpha = h_a / (h_a - h_b)   (0 < alpha <= 1)
%     t_c   = t_a + alpha*(t_b - t_a)
%     x_c   = x_a + alpha*(x_b - x_a)   (all 15 states)

    h_a = x_a(4);
    h_b = x_b(4);
    alpha = h_a / (h_a - h_b);
    t_c = t_a + alpha*(t_b - t_a);
    x_c = x_a + alpha*(x_b - x_a);
end
