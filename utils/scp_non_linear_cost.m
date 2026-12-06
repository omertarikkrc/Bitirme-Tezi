function cost_dict = scp_non_linear_cost(X_new, U_new, sigma_new, X_last, U_last, sigma_last, nu_new, nl_nu_new, w_tr, params, cost_dict)
% SCP_NON_LINEAR_COST  Doğrusal (MOSEK'in vaat ettiği) ve gerçek (RK4) maliyet.
%   10. adımda rho = gerçek iyileşme / vaat edilen iyileşme hesabı için kullanılır.
%   Sonuçlar cost_dict'e eklenir: ptr_cost, lcd, nlcd, lc, nlc.


    % farkları aldık
    dx = X_new - X_last;  % plan ne kadar değişti (durum)
    du = U_new - U_last;  % (kontrol)


    % eğer iniş süre değişkense gir
    if params.free_final_time
        ds = (sigma_new - sigma_last) / params.t_f * params.w_ds;
        %ds her bir aralıktaki zamanı bir önceki tahmindeki zaman
        %aralığından çıkar total süreye bölerek boyutsuz hale getir ve bir
        %kat sayı ile çarparak da ölçekle

        if params.time_dil % zaman aralıkları farklı ise tümünün normunu al karesini al türevlenebilir olması için 
            cp_sum = norm(ds(1, :))^2;
        else% zaman aralıkları sabitse zaten direk karesini al
            cp_sum = abs(ds)^2;
        end
    else
        cp_sum = 0;
    end



    % güven bölgesi cezası : sütun normlarının kareleri toplamı
    %dx 15x15, du 5x15

    % farkların uzunluğunun karesini al  ve zaman farkını da alıp  hepsini topla 
    %ptr_cost = w_tr · ( Σ dx² + Σ du² + Σ ds² )
   
    ptr_cost = w_tr * (sum(vecnorm(dx).^2) + sum(vecnorm(du).^2) + sum(cp_sum));



    % hayali itici cezası: doğrusal (nu) ve nonlineer (nl_nu)
    % bütün nu yu sutuna çevirip her bir terimin mutlak değerini topluyoz
    % 1- norm yani ve tek bir değer elde etmek istiyoz.15x14 matris 210 terimli oluyor
    %|ν₁| + |ν₂| + … +|ν₂₁₀|.
    
    
    lcd  = params.w_con_dyn * norm(nu_new(:), 1);    % % 1e4 · Σ|ν|     mosek- doğrusal modele göre
    
    nlcd = params.w_con_dyn * norm(nl_nu_new(:), 1); % 1e4 · Σ|nl_ν|   mosek -gerçek (RK4) non lineer model

    % araç maliyeti % buralar düzenlenecek rl_cost_fcn ve rl_cons_fcn ekle.
    % ana döngüde params.vehicle_cost_fcn = @rl_cost_fcn; 
   
    lin_vehicle_cost = params.vehicle_cost_fcn(X_new, U_new, sigma_new, X_last, U_last, sigma_last, nu_new, params, true);
    %rl_cost_fcn ye gönderilecek maliyet hesapalacak şu an süreyi
    %kısıtlıyoz sürenin maliyetini rlcostfcn ye bakabilirsin.
    [n_lin_vehicle_cost, cost_dict] = params.vehicle_cost_fcn(X_new, U_new, sigma_new, X_new, U_new, sigma_new, nl_nu_new, params, true, cost_dict);
    % kayıt


%ptr_cost mosek sonucunun plana yakın olmasını sağlaan bir maliyet gerçek
%nl uçuş ile alakası yok. planın kalitersi ile alakası yok.
    
 
%lin_cost=  1e4·Σ|ν|+ araç maliyeti   150·Σσ/21+ ptr_cost 
    lin_cost   = lcd  + lin_vehicle_cost + ptr_cost;% lineer cost  beklenen maliyet mosek amaç

%non-lin_cost=  1e4·Σ|nl_ν|+ araç maliyeti   150·Σσ/21
    n_lin_cost = nlcd + n_lin_vehicle_cost;         %nonlineer cost gerçek maliyet


    cost_dict = dict_append(cost_dict, 'ptr_cost', ptr_cost);
    cost_dict = dict_append(cost_dict, 'lcd',      lcd);
    cost_dict = dict_append(cost_dict, 'nlcd',     nlcd);
    cost_dict = dict_append(cost_dict, 'lc',       lin_cost);
    cost_dict = dict_append(cost_dict, 'nlc',      n_lin_cost);
end