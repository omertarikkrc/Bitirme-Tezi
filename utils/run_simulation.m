function results = run_simulation(prox_results, params)
% RUN_SIMULATION  Son planın kontrolleriyle roketi baştan sona ince adımlarla uçurur (Python hücre 28, RUN).
%   Tek atış: x_init'ten başlar, düğümlerde sıfırlanmaz. Çıktılar ÖLÇEKLİ birimlerde.
%   results.x_all (15 x N+1), u_all (5 x N+1), times_all (1 x N+1): her sütun bir an
%   results.x_nodes, u_nodes, sigma, times_nodes: SCP'nin planı (düğümler)

    X     = prox_results.X_new;
    U     = prox_results.U_new;
    sigma = prox_results.sigma_new;

    if params.free_final_time
        params.t_f = sum(sigma);                   % yerel kopya; dışarıdaki params değişmez
    end
    if params.time_dil
        sigma_k = sigma(1, :);
    else
        sigma_k = ones(1, params.K - 1) * params.t_f / (params.K - 1);
    end
    times_nodes = [0, cumsum(sigma_k)];

    % --- her aralığın alt adım sayısı ve toplam ---
    N_dt_k = ceil(sigma_k / (params.t_scp / params.N_dt));    % ör. σ = 1.6 s → 11 alt adım
    N      = sum(N_dt_k);

    x_all     = zeros(params.n_x, N + 1);
    u_all     = zeros(params.n_u, N + 1);
    times_all = zeros(1, N + 1);

    x_next     = X(:, 1);                          % başlangıç: x_init
    x_all(:, 1) = x_next;
    j = 1;                                         % alt adım sayacı

    for idx = 1:params.K - 1
        delta_sigma = sigma_k(idx) / N_dt_k(idx);  % alt adımın süresi
        for t_in = linspace(0, sigma_k(idx) - delta_sigma, N_dt_k(idx))
            t_curr = times_nodes(idx) + t_in;      % uçuştaki zaman

            if strcmp(params.inp_param, 'ZOH')
                u_0 = U(:, idx);
                u_1 = U(:, idx);
            else                                   % FOH: alt adımın başı ve sonundaki kontrol
                beta_1 = t_in / sigma_k(idx);
                beta_2 = (t_in + delta_sigma) / sigma_k(idx);
                u_0 = U(:, idx) + beta_1*(U(:, idx+1) - U(:, idx));
                u_1 = U(:, idx) + beta_2*(U(:, idx+1) - U(:, idx));
            end

            x_next = integrate_dynamics(x_next, u_0, u_1, params, delta_sigma, t_curr);

            times_all(j)    = t_curr;              % alt adımın başlangıç zamanı
            u_all(:, j)     = u_0;                 % alt adımın başındaki kontrol
            x_all(:, j + 1) = x_next;              % alt adımın sonundaki durum
            j = j + 1;
        end
    end
    times_all(end) = times_nodes(end);             % son an: uçuşun bitişi
    u_all(:, end)  = u_1;                          % son kontrol (Python: u_all_s[:, -1])

    results.times_all   = times_all;
    results.times_nodes = times_nodes;
    results.x_all       = x_all;
    results.u_all       = u_all;
    results.x_nodes     = X;
    results.u_nodes     = U;
    results.sigma       = sigma;
end