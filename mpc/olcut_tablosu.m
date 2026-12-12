function T = olcut_tablosu(rows)
% OLCUT_TABLOSU  Metrics table from a struct array of rows.
%   T = OLCUT_TABLOSU(rows), rows(i).senaryo, rows(i).yontem, rows(i).M
%   (M from mpc_olcutler, optional M.n_replan, M.t_replan_mean, M.t_replan_max;
%   M.t_son, M.h_son, M.temas, M.v_dikey, M.v_yatay: NaN / false when missing).
    n = numel(rows);
    senaryo = strings(n, 1);  yontem = strings(n, 1);
    e_pos = zeros(n, 1);  e_vel = e_pos;  y_f = e_pos;  m_f = e_pos;  fuel = e_pos;
    dT_max = e_pos;  gdot_max = e_pos;  t_mean = e_pos;  t_max = e_pos;  n_fail = e_pos;
    n_replan = e_pos;  t_replan_mean = nan(n, 1);  t_replan_max = nan(n, 1);
    t_son = nan(n, 1);  h_son = nan(n, 1);  temas = false(n, 1);
    v_dikey = nan(n, 1);  v_yatay = nan(n, 1);
    for i = 1:n
        M = rows(i).M;
        senaryo(i) = rows(i).senaryo;  yontem(i) = rows(i).yontem;
        e_pos(i) = M.e_pos;  e_vel(i) = M.e_vel;  y_f(i) = M.y_f;
        m_f(i) = M.m_f;  fuel(i) = M.fuel;  dT_max(i) = M.dT_max;
        gdot_max(i) = M.gdot_max;  t_mean(i) = M.t_mean;  t_max(i) = M.t_max;
        n_fail(i) = M.n_fail;
        if isfield(M, 'n_replan'),      n_replan(i) = M.n_replan; end
        if isfield(M, 't_replan_mean'), t_replan_mean(i) = M.t_replan_mean; end
        if isfield(M, 't_replan_max'),  t_replan_max(i) = M.t_replan_max; end
        if isfield(M, 't_son'), t_son(i) = M.t_son; end
        if isfield(M, 'h_son'), h_son(i) = M.h_son; end
        if isfield(M, 'temas'), temas(i) = M.temas; end
        if isfield(M, 'v_dikey'), v_dikey(i) = M.v_dikey; end
        if isfield(M, 'v_yatay'), v_yatay(i) = M.v_yatay; end
    end
    T = table(senaryo, yontem, e_pos, e_vel, y_f, m_f, fuel, dT_max, gdot_max, ...
              t_mean, t_max, n_fail, n_replan, t_replan_mean, t_replan_max, ...
              t_son, h_son, temas, v_dikey, v_yatay);
end
