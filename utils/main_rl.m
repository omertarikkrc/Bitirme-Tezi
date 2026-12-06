%% main_rl.m  Ana betik
clear; clc; format long g

% --- hazırlık  ---
params = rl_params_fcn(); % parametleri yüklüyoruz.
params = initialize_trajectory(params); % lk tahminler
params = rl_scale_params(params); %parametleri başlagıca göre ölçekle
params = rl_dynamics(params); % burda 
params.vehicle_cost_fcn = @rl_cost_fcn; %function handle ataması
params.vehicle_cons_fcn = @rl_cons_fcn; %function handle atanamsı

% --- 1. çalıştırma: 85 tur, sabit güven bölgesi ağırlığı ---
prox_results = prox_linear(params);

% --- 2. çalıştırma (warm start): 15 tur, Algorithm 1 ---
params_w = params;
params_w.ite           = 15;
params_w.adaptive_step = true;
params_w.X_last     = prox_results.X_new;
params_w.U_last     = prox_results.U_new;
params_w.sigma_last = prox_results.sigma_new;
prox_results_w = prox_linear(params_w);

% --- özet (fiziksel birimlerle) ---
fprintf('\n1. çalıştırma: toplam süre %.4f s, son kütle %.2f kg\n', ...
        sum(prox_results.sigma_new),   prox_results.X_new(1, end)*params.m_scale);
fprintf('2. çalıştırma: toplam süre %.4f s, son kütle %.2f kg\n', ...
        sum(prox_results_w.sigma_new), prox_results_w.X_new(1, end)*params.m_scale);


%% --- Adım 11: sonucu ince adımlarla uçur ve çiz ---
results_sc  = run_simulation(prox_results_w, params);       % ölçekli
params_phys = rl_params_fcn();                              % fiziksel birimlerle params (sınırlar için)
results     = rl_unscale_results(results_sc, params_phys);
fprintf('Simülasyon sonu: r = [%.4f %.4f %.4f] m, v = [%.4f %.4f %.4f] m/s, m = %.2f kg\n', ...
        results.x_all(2:4, end), results.x_all(5:7, end), results.x_all(1, end));
rl_plot(results, params_phys);