%% hazırlık

params = rl_params_fcn();
params = initialize_trajectory(params);
params = rl_scale_params(params);
params = rl_dynamics(params);
params.vehicle_cost_fcn = @rl_cost_fcn;
params.vehicle_cons_fcn = @rl_cons_fcn;

%% 1. Başlangıç: ilk tahminin maliyeti.
X_last     =   params.X_last;         % kabul edilmiş son plan: başta ilk tahmin (params'ın içinde)
U_last     = params.U_last;
sigma_last = params.sigma_last;
w_tr       = params.w_ptr;        % proximal terim ağırlığının başlangıç değeri (params'ta hangi isimle?)
last_cost  = [];         
converged  = false;       % başlangıçda böyle verdik yakınmadı


%% nerde ne kadar süre harcadık onu görmek için. ileride lazım olabilir MPC entegre edersem veya gerçek zamanlı sistem için olabilir.

cost_dict = struct();                              % boş struct
cost_dict = dict_append(cost_dict, 'Ite',    0);   % iterasyon sayısı başlangıçta 0
%iterasyon ne kadar sürdü
cost_dict = dict_append(cost_dict, 'T_Ite',  0);   % iterasyon süresi
%ayrıklaştırmanın ne kadar sürdüğü
cost_dict = dict_append(cost_dict, 'T_Disc', 0);   % (calculate_discretization) süresi
%mosek ne kadar sürede çözdüğünün süresi
cost_dict = dict_append(cost_dict, 'T_SubP', 0);   % MOSEK'in (solve_convex_problem) zamanı
% claude abi önerisi performans analizi için 
%%

% ilk tahminin performansı

% X_nl_ nonlinear durum vektörü bunu init trajectory de lineer değişecek şekilde tanımlamıştık.

X_nl_           = X_last;   

% tahmini ilk nodedan sonrasını integre et ve yaz
X_nl_(:, 2:end) = integrate_multiple(X_last, U_last, sigma_last, params); % ilk tahmini RK4 ile ilerletiyoz
% 2:end ilk node başlangıç durumu tanımlamıştık.


% nl_nu_new_ : nl (gerçek) + nu (ν, boşluk) + new (yeni plan) + _      → gerçek boşluklar = plan − gerçek varış
nl_nu_new_      = X_last - X_nl_;                                         % planlanan durum  node node ile integre edilmiş gerçek durum arasındaki fark.



%cost hesaplıyoz ilk atılan yerden.
cost_dict = scp_non_linear_cost(X_last, U_last, sigma_last, X_last, U_last, sigma_last,nl_nu_new_, nl_nu_new_, w_tr, params, cost_dict);
last_cost = cost_dict.nlc(end);                                           % ilk tahminin gerçek maliyeti




cost_dict = dict_append(cost_dict, 'D_NL', 0);
cost_dict = dict_append(cost_dict, ___,    0);    % vaat edilen iyileşme sütunu
cost_dict = dict_append(cost_dict, ___,    0);    % rho sütunu
cost_dict = dict_append(cost_dict, ___,    ___);  % tasma ağırlığı sütunu ve değeri
cost_dict = dict_append(cost_dict, ___,    ___);  % not sütunu ve değeri

% --- kontrol ---



format long g


last_cost
cost_dict





