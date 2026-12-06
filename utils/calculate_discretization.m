function params_z = calculate_discretization(X, U, sigma, params)
% CALCULATE_DISCRETIZATION  Her aralık için doğrusal atış haritasını hesaplar:
%   x_{k+1} ≈ A_bar(:,:,k)*x_k + B_bar(:,:,k)*u_k + C_bar(:,:,k)*u_{k+1}
%             + S_bar(:,k)*sigma_k + z_bar(:,k)
%   Python CT-cSTC hücre 19, calculate_discretization fonksiyonunun karşılığı.
%   Python aralıkları vmap ile aynı anda hesaplar; burada for döngüsü var
%   (aralıklar birbirinden bağımsız, sıra önemsiz).
%   Çıktılar 3B dizi:
%     A_bar  n_x × n_x × (K-1)
%     B_bar, C_bar  n_x × n_u × (K-1)
%     f_bar, S_bar, z_bar  n_x × (K-1)

    n_x = params.n_x;
    n_u = params.n_u;
    K   = params.K;

    i0 = params.i0;  i1 = params.i1;  i2 = params.i2;  i3 = params.i3;
    i4 = params.i4;  i5 = params.i5;  i6 = params.i6;

    % --- boş matrisler hazırla ---
    f_bar = zeros(n_x, K-1); % 15 x 14
    A_bar = zeros(n_x, n_x, K-1);  % 15 x 15 x 14
    B_bar = zeros(n_x, n_u, K-1);   % 15 x 5 x 14
    C_bar = zeros(n_x, n_u, K-1);  % 15 x 5 x 14
    S_bar = zeros(n_x, K-1);       % 15 x 14
    z_bar = zeros(n_x, K-1);      % 15 x 14

    for k = 1:K-1 % her bir aralık için 
        % --- 1. bu aralığın girdileri ---
        x_k = X(:, k); % aralık başındaki durum
        u0  = U(:, k); % aralık başındaki kontrol
        u1  = U(:, k+1); % aralık sonundaki kontrol

        % --- 2. zaman ayarları (Python'daki k 0'dan başlar, bizde k-1) ---
        if params.free_final_time
            if params.time_dil % bu case için girilecek döngü
                t_scp   = 1;
                tt      = cumsum([0, sigma(1, :)]);
                tt_k    = tt(k);
                sigma_k = sigma(1, k);
            else
                t_scp   = 1/(K - 1);
                tt_k    = (k - 1)*sigma/(K - 1);
                sigma_k = sigma;
            end
        else
            t_scp   = params.t_scp;
            tt_k    = (k - 1)*t_scp;
            sigma_k = 1;
        end

        % --- 3. boş tren: x_k, Phi = I, gerisi sıfır
        V0 = [x_k; reshape(eye(n_x), [], 1); zeros(i6 - i2, 1)];
        %     15     225 (Φ = I)              180 sıfır (Bm, Bp, S, z)

        % --- 4. V yi rk4 e ver çalıştır, sadece son durağı al ---
        V = rk4(@dVdt, V0, t_scp, params.rk4_steps_J, u0, u1, sigma_k, tt_k, params);
        %rk4 çıktısını al  420×20 V(:, end): sadece son sütun, yani τ = 1, aralığın sonu.
        V = V(:, end);

        % --- 5. vagonları rafa diz ---
        f_bar(:, k)    = V(i0+1:i1);
        A_bar(:, :, k) = reshape(V(i1+1:i2), n_x, n_x);
        B_bar(:, :, k) = reshape(V(i2+1:i3), n_x, n_u);
        C_bar(:, :, k) = reshape(V(i3+1:i4), n_x, n_u);
        S_bar(:, k)    = V(i4+1:i5);
        z_bar(:, k)    = V(i5+1:i6);
    end

    % --- 6. Python'daki params_z sözlüğünün karşılığı ---
    params_z.f_bar = f_bar;
    params_z.A_bar = A_bar;
    params_z.B_bar = B_bar;
    params_z.C_bar = C_bar;
    params_z.S_bar = S_bar;
    params_z.z_bar = z_bar;
end
%her aralık k için:
   % planı al (x_k, u_k, u_{k+1}, σ_k)
   % → V0 = [x_k; I; 0]
   % → rk4 ile τ: 0 → 1 dVdt'yi 76 kez çağırarak 19 adım 4x cağrı k1-k4
  
   % → sondaki V'yi bloklara ayır
   % → A_bar(:,:,k), B_bar(:,:,k), C_bar(:,:,k), S_bar(:,k), z_bar(:,k), f_bar(:,k)

   