function [plan, info] = scp_planla(x_simdi, ilk_tahmin, params, tur_sayisi)
% SCP_PLANLA  Planlama akışı (main_rl'den taşındı): şimdiki durumdan yere kadar plan.
%   [plan, info] = SCP_PLANLA(x_simdi, ilk_tahmin, params, tur_sayisi)
%   x_simdi    : 15x1 şimdiki durum (ölçekli); y (15.) planlayıcı için 0 yapılır
%   ilk_tahmin : .X (15xK), .U (5xK), .sigma (1xK-1) ilk tahmin (ölçekli)
%   params     : hazır ve ölçekli params (rl_dynamics, maliyet/kısıt tutamakları bağlı)
%   tur_sayisi : [85 15] -> main_rl akışı: 85 tur sabit ağırlık + 15 tur
%                           uyarlamalı (Algorithm 1) sıcak başlangıç
%                n (skaler) -> tek aşama, uyarlamalı, en fazla n tur ve pratik
%                           durma kuralları:
%                           - kabul edilen turda |gerçek maliyet iyileşmesi| <
%                             params.scp_dJ_rel * gerçek maliyet (varsayılan 1e-3)
%                           - arka arkaya params.scp_n_stall (varsayılan 3) tur '!!!'
%                             (beklenen iyileşme negatif: ilerleme yok)
%   plan : son prox_linear kaydı (X_new, U_new, sigma_new, ...)
%   info : .params (zaman parametreleri güncellenmiş), .t_plan [s],
%          .converged, .durma ('alg1' | 'dJ' | 'stall' | 'max' | 'iki_asama'),
%          .n_tur, .ilk_asama (iki aşamalı akışta 1. aşama),
%          .cozucu_uyari (MOSEK uyarısı sayısı), .log (yazdırılan metin)
%
%   Zaman parametreleri ilk tahminden bir kez güncellenir:
%     t_kalan = sum(sigma), t_f = t_kalan, t_scp = t_kalan/(K-1),
%     min_sigma = 0.5*t_scp, max_sigma = 10*t_scp
%   İlk plan için (sigma = 14 x 1.5 s) bunlar orijinal değerleri (21, 1.5, 0.75, 15) verir.

    t0 = tic;

    % --- zaman parametreleri ---
    t_kalan = sum(ilk_tahmin.sigma);
    params.t_f       = t_kalan;
    params.t_scp     = t_kalan/(params.K - 1);
    params.min_sigma = 0.5*params.t_scp;
    params.max_sigma = 10*params.t_scp;

    % --- başlangıç durumu ve ilk tahmin ---
    x0 = x_simdi(:);
    x0(params.n_x) = 0;                     % STC sayacı yeni planda sıfırdan başlar
    params.x_init     = x0;
    params.X_last     = ilk_tahmin.X;
    params.X_last(:, 1) = x0;
    params.U_last     = ilk_tahmin.U;
    params.sigma_last = ilk_tahmin.sigma;

    info.ilk_asama = [];
    log_txt = '';

    if numel(tur_sayisi) == 2
        % --- main_rl akışı: 1. çalıştırma sabit ağırlık, 2. çalıştırma Algorithm 1 ---
        params.ite           = tur_sayisi(1);
        params.adaptive_step = false;
        [txt, prox_results] = evalc_prox(params);
        log_txt = [log_txt, txt];

        params_w = params;
        params_w.ite           = tur_sayisi(2);
        params_w.adaptive_step = true;
        params_w.X_last     = prox_results.X_new;
        params_w.U_last     = prox_results.U_new;
        params_w.sigma_last = prox_results.sigma_new;
        [txt, plan] = evalc_prox(params_w);
        log_txt = [log_txt, txt];

        info.ilk_asama = prox_results;
        info.converged = contains(txt, 'Converged');
        info.durma     = 'iki_asama';
        info.n_tur     = sum(tur_sayisi);
    else
        % --- tek aşama, uyarlamalı, tur tur (pratik durma kuralı için) ---
        % prox_linear ite = 1 ile çağrılır; son plan ve güven bölgesi ağırlığı
        % bir sonraki çağrıya aktarılır (prox_linear'ın kendi döngüsüyle aynı).
        dJ_rel  = 1e-3;
        n_stall = 3;
        if isfield(params, 'scp_dJ_rel'),  dJ_rel  = params.scp_dJ_rel;  end
        if isfield(params, 'scp_n_stall'), n_stall = params.scp_n_stall; end
        p = params;
        p.ite           = 1;
        p.adaptive_step = true;
        info.converged = false;
        info.durma = 'max';
        n = 0;
        stall = 0;
        plan = [];
        while n < tur_sayisi
            n = n + 1;
            [txt, res] = evalc_prox(p);
            log_txt = [log_txt, txt]; %#ok<AGROW>
            plan = res;
            last_note = res.Note{end};
            if any(strcmp(last_note, {'Start', 'Rjct'}))
                info.converged = true;           % Algorithm 1 yakınsadı (beklenen iyileşme küçük)
                info.durma = 'alg1';
                break
            end
            % sonraki tur: son kabul edilen plan ve güncel güven bölgesi ağırlığı
            p.X_last     = res.X_new;
            p.U_last     = res.U_new;
            p.sigma_last = res.sigma_new;
            p.w_ptr      = res.W_TR(end);
            if strcmp(last_note, '!!!')
                stall = stall + 1;
                if stall >= n_stall
                    info.converged = true;       % ilerleme yok: son kabul edilen plan
                    info.durma = 'stall';
                    break
                end
            else
                stall = 0;
                if abs(res.D_NL(end)) < dJ_rel*abs(res.nlc(end))
                    info.converged = true;       % pratik durma: gerçek iyileşme çok küçük
                    info.durma = 'dJ';
                    break
                end
            end
        end
        info.n_tur = n;
    end

    info.params       = params;
    info.t_plan       = toc(t0);
    info.cozucu_uyari = numel(strfind(log_txt, 'Problem status'));
    info.log          = log_txt;
end


function [txt, res] = evalc_prox(p)
% prox_linear'ı çalıştırır, ekrana yazdıklarını metin olarak döndürür.
    res = [];
    txt = evalc('res = prox_linear(p);');
end
