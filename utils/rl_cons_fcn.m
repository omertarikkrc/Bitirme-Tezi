function vehicle_cons = rl_cons_fcn(X, U, sigma, X_last, U_last, sigma_last, params, npy)
% RL_CONS_FCN  Araç kısıtları.
%   X, U, sigma YALMIP değişkenleri (sdpvar) olmalı; çıktı bir YALMIP kısıt listesi.
%   X_last, U_last, sigma_last, npy kullanılmıyor; Python ile aynı imza için duruyor.

    n_x = params.n_x;
    K   = params.K;

    % boş liste tanımlanıyor buna girecek [liste, yeni_kısıt] ile büyütcez
    vehicle_cons = [];

    % --- aralık süreleri --- zamanı min yap denildiğinde zamanı sıfır ya
    % da - yapmasın diye var. min ve max zaman aralığı eklendi.
    if params.free_final_time
        if params.time_dil
            if params.add_minmax_sig %sigmaya alt üst sınır eklensin mi ? true
                vehicle_cons = [vehicle_cons, ...
                    sigma(1, :) >= params.min_sigma, ...
                    sigma(1, :) <= params.max_sigma];
            end
        end
    end

    % --- sınır şartları ---
    vehicle_cons = [vehicle_cons, X(:, 1) == params.x_init]; % başlangıç koşulu                    % başlangıç: hepsi
    vehicle_cons = [vehicle_cons, X(2:n_x-1, K) == params.x_final(2:n_x-1)];    % bitiş: kütle ve y (ihlal sayaç)hariç bunlar önceden belli değil.

    % --- CTCS: bir aralıkta y en fazla beta_ctcs artabilir ---
%ihlallerin bir sonraki adıma geçerkenki artışı sınırlı olsun çok az olsun.
    vehicle_cons = [vehicle_cons, X(n_x, 2:K) - X(n_x, 1:K-1) <= params.beta_ctcs];

    % --- durum kısıtı ---
    %her düğümde kuru kütleden fazla olsun kütle
    vehicle_cons = [vehicle_cons, X(1, :) >= params.m_dry];

    % --- kontrol kısıtları ---
    vehicle_cons = [vehicle_cons, ...
        U(1, :) <= params.T_max, ... % % T ≤ 6.6 MN
        params.T_min_aft <= U(1, :), ...   % T ≥ 0.88 MN
        %gimbal açısı sınırlarda olsun
        -params.delta_engine_max*pi/180 <= U(2, :), ... %
        U(2, :) <= params.delta_engine_max*pi/180, ...
        %line of sight sınırlarda olsun
        U(4, :) <= params.delta_boresight_max*pi/180, ...
        -params.delta_boresight_max*pi/180 <= U(4, :)];
end

