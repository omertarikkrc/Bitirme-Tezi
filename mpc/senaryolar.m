function S = senaryolar(params, dr0, dv0, wind)
% SENARYOLAR  The four disturbance scenarios (MPC_PLAN.md section 4).
%   S = SENARYOLAR(params) with default sizes, or
%   S = SENARYOLAR(params, dr0, dv0, wind) with physical values
%       dr0 [m] 3x1, dv0 [m/s] 3x1 initial position/velocity error,
%       wind [m/s] 3x1 constant wind in the inertial frame.
%   S(i).ad, S(i).dx0 (15x1 scaled initial-state error),
%   S(i).params_real (scaled params of the real system, with wind_I).

    if nargin < 2 || isempty(dr0),  dr0  = [10; -10; 5];  end
    if nargin < 3 || isempty(dv0),  dv0  = [1; -1; -1];   end
    if nargin < 4 || isempty(wind), wind = [10; 0; 0];    end

    r_s = params.r_scale;
    e0 = zeros(15, 1);
    e0(2:4) = dr0/r_s;
    e0(5:7) = dv0/r_s;

    names = {'1_bozucu_yok', '2_baslangic_hatasi', '3_ruzgar', '4_ikisi'};
    has_e = [false, true, false, true];
    has_w = [false, false, true, true];
    for i = 1:4
        S(i).ad  = names{i}; %#ok<AGROW>
        S(i).dx0 = e0*has_e(i); %#ok<AGROW>
        p = params;
        p.wind_I = wind/r_s*has_w(i);
        S(i).params_real = p; %#ok<AGROW>
        S(i).dr0 = dr0*has_e(i); %#ok<AGROW>
        S(i).dv0 = dv0*has_e(i); %#ok<AGROW>
        S(i).wind = wind*has_w(i); %#ok<AGROW>
    end
end
