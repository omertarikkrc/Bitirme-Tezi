function oB = ayarlar_B(replan_mode)
% AYARLAR_B  Settings of version B (replanning + tracker).
%   oB = AYARLAR_B(replan_mode), replan_mode = 'none' | 'periodic' | 'event'
    if nargin < 1
        replan_mode = 'none';
    end
    oB.replan_mode = replan_mode;
    oB.T_periyot   = 2.0;     % [s] periodic replanning interval
    oB.e_esik      = 5.0;     % event threshold on e = sqrt(dx'*Q*dx) (Bryson units)
    oB.t_tut       = 0.5;     % [s] e must stay above the threshold this long
    oB.t_bekle     = 2.0;     % [s] minimum time between two (re)plans
    oB.t_son       = 3.0;     % [s] no replanning in the last t_son seconds of the plan
    oB.tur         = 30;      % SCP iteration limit per replanning
    % plan_kabul tolerances; missing fields get the plan_kabul defaults
    % (nu = 1e-5, cons = 1e-5). STC-counter defect tolerance relaxed to 1e-3.
    % Earlier setting: oB.kabul_tol = [] -> plan_kabul defaults,
    % nu_y = beta_ctcs = 1e-4 (Faz 1 and the IP-1 baseline).
    oB.kabul_tol   = struct('nu_y', 1e-3);
    % warm start of a replanning (sicak_baslangic): 'referans' (Faz 1 method,
    % rest of the old plan) | 'sapma_sonum' (measured deviation faded out
    % linearly in time along the nodes)
    oB.sicak_yontem = 'referans';
    oB.yere_temas  = true;    % stop the simulation at ground contact (x(4) <= 0)
    oB.verbose     = true;
end
