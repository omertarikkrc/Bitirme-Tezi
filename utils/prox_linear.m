function cost_dict = prox_linear(params)
%   params : hazır ve ölçekli params; vehicle_cost_fcn ve vehicle_cons_fcn
%   bağlanmış olmalı yani case değişirse sadece main_rl de değişcek.
%   cost_dict : her turun kaydı + son kabul edilen plan (X_new, U_new, sigma_new)

    X_last     = params.X_last;
    U_last     = params.U_last;
    sigma_last = params.sigma_last;
    w_tr       = params.w_ptr;          % güven bölgesi ağırlığı (başlangıç 4096)
    converged  = false;

    %% ===== Parça A: başlangıç kaydı =====
    cost_dict = struct();
    cost_dict = dict_append(cost_dict, 'Ite',    0);
    cost_dict = dict_append(cost_dict, 'T_Ite',  0);
    cost_dict = dict_append(cost_dict, 'T_Disc', 0);
    cost_dict = dict_append(cost_dict, 'T_SubP', 0);

    % ilk tahminin gerçek maliyeti: J(x_0, u_0, sigma_0)
    % X_nl_ : nl (nonlinear = gerçek) + _ (başlangıç) ; nl_nu_new_ : gerçek boşluk (plan − RK4)
    X_nl_ = X_last;
    X_nl_(:, 2:end) = integrate_multiple(X_last, U_last, sigma_last, params);
    nl_nu_new_ = X_last - X_nl_;
    cost_dict = scp_non_linear_cost(X_last, U_last, sigma_last, X_last, U_last, sigma_last, ...
                                    nl_nu_new_, nl_nu_new_, w_tr, params, cost_dict);
    last_cost = cost_dict.nlc(end);     % bir önceki planın gerçek maliyeti

    cost_dict = dict_append(cost_dict, 'D_NL', 0);
    cost_dict = dict_append(cost_dict, 'D_L',  0);
    cost_dict = dict_append(cost_dict, 'Rho',  0);
    cost_dict = dict_append(cost_dict, 'W_TR', w_tr);
    cost_dict = dict_append(cost_dict, 'Note', 'Start');
    print_ite(cost_dict);

    %% ===== Parça B: dış döngü + ayrıklaştırma =====
    for ite = 1:params.ite
        t0_ite  = tic;
        t0_disc = tic;
        params_z = calculate_discretization(X_last, U_last, sigma_last, params);   % eski plan etrafında doğrusal model
        params.A_bar = params_z.A_bar;
        params.B_bar = params_z.B_bar;
        params.C_bar = params_z.C_bar;
        params.S_bar = params_z.S_bar;
        params.z_bar = params_z.z_bar;
        t_disc = toc(t0_disc);

        %% ===== Parça C: iç döngü =====
        while true
            t0_cvx = tic;
            [X_new, U_new, sigma_new, nu_new] = solve_convex_problem(X_last, U_last, sigma_last, w_tr, params);
            t_sub = toc(t0_cvx);

            % yeni planı RK4 ile uçur → gerçek boşluk
            X_nl = X_new;
            X_nl(:, 2:end) = integrate_multiple(X_new, U_new, sigma_new, params);
            nl_nu_new = X_new - X_nl;

            % maliyet değerlendirmesi: lc (beklenen), nlc (gerçek)
            cost_dict = scp_non_linear_cost(X_new, U_new, sigma_new, X_last, U_last, sigma_last, ...
                                            nu_new, nl_nu_new, w_tr, params, cost_dict);

            delta_J = last_cost - cost_dict.nlc(end);    % gerçek iyileşme
            delta_L = last_cost - cost_dict.lc(end);     % beklenen iyileşme
            rho     = delta_J / delta_L;                 % doğruluk oranı ρ

            %% ===== Parça D: karar =====
            if ~params.adaptive_step
                % sabit ağırlık: her çözümü kabul et
                X_last = X_new;  U_last = U_new;  sigma_last = sigma_new;
                last_cost = cost_dict.nlc(end);
                note = 'Constant weight';
                break
            end

            % --- Algorithm 1 (adaptif ağırlık) ---
            if delta_L < -1e-6
                % beklenen iyileşme negatif: ağırlığı artır, planı kabul etme
                fprintf('%s\n', repmat('x', 1, 82));
                fprintf('%s\n', [repmat('x', 1, 26) ' Predicted change is negative ' repmat('x', 1, 26)]);
                fprintf('%s\n', repmat('x', 1, 82));
                fprintf('delta_L %g\n', delta_L);
                fprintf('w_tr %g\n', w_tr);
                w_tr = w_tr*2.0;
                note = '!!!';
                break
            end

            if delta_L < params.ptr_term || w_tr >= 1e6
                % beklenen iyileşme çok küçük: yakınsadı
                converged = true;
                fprintf('delta_L %g\n', delta_L);
                note = 'Conv';
                break
            end

            if rho <= params.r0
                % doğrusal model çok yanılmış: reddet, ağırlığı artır, aynı modelle tekrar çöz
                w_tr = w_tr*2;
                note = 'Rjct';
                cost_dict = log_row(cost_dict, ite, toc(t0_ite), t_disc, t_sub, delta_J, delta_L, rho, w_tr, note);
                print_ite(cost_dict);
            else
                % kabul et
                X_last = X_new;  U_last = U_new;  sigma_last = sigma_new;
                last_cost = cost_dict.nlc(end);

                if rho < params.r1
                    w_tr = w_tr*2.0;                              % zayıf: adımı küçült
                    note = 'Decr';
                elseif params.r2 <= rho
                    w_tr = max(w_tr/2.0, params.w_ptr_min);       % çok iyi: adımı büyüt
                    note = 'Incr';
                else
                    note = 'Go';                                  % iyi: aynı devam
                end
                break
            end
        end

        %% ===== Parça E: kayıt ve yazdırma =====
        if converged
            fprintf('Converged after %d iterations.\n', ite);
            break
        else
            cost_dict = log_row(cost_dict, ite, toc(t0_ite), t_disc, t_sub, delta_J, delta_L, rho, w_tr, note);
            print_ite(cost_dict);
        end
    end

    if ~converged
        fprintf('Maximum number of iterations reached without convergence.\n');
    end

    % son kabul edilen plan
    cost_dict.X_new     = X_last;
    cost_dict.U_new     = U_last;
    cost_dict.sigma_new = sigma_last;
end


function d = log_row(d, ite, t_ite, t_disc, t_sub, delta_J, delta_L, rho, w_tr, note)
% LOG_ROW  Bir turun satırını deftere ekler (Python'da aynı 9 satır iki yerde tekrar ediyor).
    d = dict_append(d, 'Ite',    ite);
    d = dict_append(d, 'T_Ite',  t_ite);
    d = dict_append(d, 'T_Disc', t_disc);
    d = dict_append(d, 'T_SubP', t_sub);
    d = dict_append(d, 'D_NL',   delta_J);
    d = dict_append(d, 'D_L',    delta_L);
    d = dict_append(d, 'Rho',    rho);
    d = dict_append(d, 'W_TR',   w_tr);
    d = dict_append(d, 'Note',   note);
end