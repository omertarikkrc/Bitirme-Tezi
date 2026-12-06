function rl_plot(results, params)
% RL_PLOT  Sonuç grafikleri (Python hücre 45, rl_plot; sadeleştirilmiş).
%   results: rl_unscale_results'tan (fiziksel birimler)
%   params : FİZİKSEL birimlerle params (rl_params_fcn()), sınır çizgileri için
%   Renkler: mavi = durum, kırmızı = kontrol, siyah nokta = düğüm,
%            yeşil/mor kesikli = üst/alt sınır, dikey kesikli = tetiklerin başladığı an

    t  = results.times_all;    x  = results.x_all;    u  = results.u_all;
    tn = results.times_nodes;  xn = results.x_nodes;  un = results.u_nodes;
    T_end = t(end);

    % --- çizilecek büyüklükler ---
    spd    = vecnorm(x(5:7, :));                                         % hız [m/s]
    spd_n  = vecnorm(xn(5:7, :));
    tilt   = acosd(clamp1(1 - 2*(x(9, :).^2  + x(10, :).^2)));           % eğim [deg] (adım 3b)
    tilt_n = acosd(clamp1(1 - 2*(xn(9, :).^2 + xn(10, :).^2)));
    omg    = rad2deg(vecnorm(x(12:14, :)));                              % açısal hız [deg/s]
    omg_n  = rad2deg(vecnorm(xn(12:14, :)));
    gs     = 90 - atan2d(x(4, :),  1e-8 + vecnorm(x(2:3, :)));           % süzülme açısı [deg]
    gs_n   = 90 - atan2d(xn(4, :), 1e-8 + vecnorm(xn(2:3, :)));
    gs(end) = NaN;   gs_n(end) = NaN;           % inişte yatay mesafe ~0, açı anlamsız (Python da atıyor)
    psi    = los_angle(x, u);                                            % görüş hattı açısı [deg]
    psi_n  = los_angle(xn, un);
    psi(end) = NaN;  psi_n(end) = NaN;

    % --- tetiklerin başladığı anlar ---
    i_h  = find(x(4, :) <= params.alt_stc_trig, 1);        % h <= 100 m
    i_hl = find(x(4, :) <= params.alt_stc_trig_los, 1);    % h <= 200 m
    i_v  = find(spd <= params.spd_stc_trig, 1);            % hız <= 35 m/s
    t_h = t(i_h);  t_hl = t(i_hl);  t_v = t(i_v);
    fprintf('1. irtifa tetiği (h <= %g m):   t = %.4f s\n', params.alt_stc_trig, t_h);
    fprintf('2. irtifa tetiği (h <= %g m):   t = %.4f s\n', params.alt_stc_trig_los, t_hl);
    fprintf('hız tetiği (|v| <= %g m/s):     t = %.4f s, irtifa = %.2f m\n', params.spd_stc_trig, t_v, x(4, i_v));

    % --- renkler ---
    c_up = [0 0.5 0];        c_lo = [0.5 0 0.5];      c_h = [1 0 0];
    c_hl = [1 0.65 0];       c_v  = [0.13 0.70 0.67]; c_th = [0.72 0.53 0.04];
    c_vt = [0.87 0.72 0.53];

    %% ===== Şekil 1: zaman grafikleri =====
    figure('Name', 'Sonuçlar', 'Color', 'w', 'Position', [80 80 1300 750]);
    tiledlayout(3, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

    % (1) itki
    nexttile; hold on; grid on;
    plot(t, u(1, :)/1e3, 'r', 'LineWidth', 1.2);
    seg(0, t_v, params.T_max/1e3, c_up);          seg(0, t_v, params.T_min/1e3, c_lo);
    seg(t_v, T_end, params.T_max_aft/1e3, c_up);  seg(t_v, T_end, params.T_min_aft/1e3, c_lo);
    xline(t_v, '--', 'Color', c_v);
    xlim([0 T_end]);  ylabel('İtki, T [kN]');

    % (2) hız
    nexttile; hold on; grid on;
    plot(t, spd, 'b', 'LineWidth', 1.2);  plot(tn, spd_n, 'k.', 'MarkerSize', 14);
    yline(params.spd_stc_trig, '--', 'Color', c_vt);
    seg(t_h, T_end, params.spd_stc_cons, c_up);
    xline(t_v, '--', 'Color', c_v);  xline(t_h, '--', 'Color', c_h);
    xlim([0 T_end]);  ylim([0 max(spd) + 5]);  ylabel('Hız, ||v|| [m/s]');

    % (3) eğim
    nexttile; hold on; grid on;
    plot(t, tilt, 'b', 'LineWidth', 1.2);  plot(tn, tilt_n, 'k.', 'MarkerSize', 14);
    seg(0, t_h, params.theta_max, c_up);
    yline(params.theta_stc_trig, '--', 'Color', c_th);
    seg(t_h, T_end, params.theta_stc_cons, c_up);
    xline(t_v, '--', 'Color', c_v);  xline(t_h, '--', 'Color', c_h);
    xlim([0 T_end]);  ylim([0 max(params.theta_stc_cons, max(tilt) + 5)]);  ylabel('Eğim, \theta [deg]');

    % (4) motor gimbal açısı
    nexttile; hold on; grid on;
    plot(t, rad2deg(u(2, :)), 'r', 'LineWidth', 1.2);
    seg(0, t_h,  params.delta_engine_max, c_up);   seg(0, t_h, -params.delta_engine_max, c_lo);
    seg(t_h, T_end,  params.delta_stc_cons, c_up); seg(t_h, T_end, -params.delta_stc_cons, c_lo);
    xline(t_h, '--', 'Color', c_h);
    xlim([0 T_end]);  ylim([-1 1]*(params.delta_engine_max + 2));  ylabel('Gimbal açısı, \delta_e [deg]');

    % (5) açısal hız
    nexttile; hold on; grid on;
    plot(t, omg, 'b', 'LineWidth', 1.2);  plot(tn, omg_n, 'k.', 'MarkerSize', 14);
    seg(0, t_h, rad2deg(params.w_B_max), c_up);
    seg(t_h, T_end, params.omega_stc_cons, c_up);
    xline(t_h, '--', 'Color', c_h);
    xlim([0 T_end]);  ylim([0 max(omg) + 15]);  ylabel('Açısal hız, ||\omega|| [deg/s]');

    % (6) süzülme açısı
    nexttile; hold on; grid on;
    plot(t, gs, 'b', 'LineWidth', 1.2);  plot(tn, gs_n, 'k.', 'MarkerSize', 14);
    seg(0, t_h, 90 - params.gs_max, c_up);
    seg(t_h, T_end, 90 - params.gs_stc_cons, c_up);
    xline(t_h, '--', 'Color', c_h);
    xlim([0 T_end]);  ylim([0 max(90 - params.gs_stc_cons, max(gs) + 7)]);  ylabel('Süzülme açısı, \gamma [deg]');

    % (7) görüş hattı (kamera) açısı
    nexttile; hold on; grid on;
    plot(t, rad2deg(u(4, :)), 'r', 'LineWidth', 1.2);
    yline( params.delta_boresight_max, '--', 'Color', c_up);
    yline(-params.delta_boresight_max, '--', 'Color', c_lo);
    xlim([0 T_end]);  ylim([-1 1]*(params.delta_boresight_max + 2));
    ylabel('Kamera açısı, \delta_b [deg]');  xlabel('Zaman [s]');

    % (8) kütle
    nexttile; hold on; grid on;
    plot(t, x(1, :)/1e3, 'b', 'LineWidth', 1.2);  plot(tn, xn(1, :)/1e3, 'k.', 'MarkerSize', 14);
    yline(params.m_dry/1e3, '--', 'Color', c_lo);
    xlim([0 T_end]);  ylim([params.m_dry/1e3 - 1, params.m_wet/1e3 + 1]);
    ylabel('Kütle, m [10^3 kg]');  xlabel('Zaman [s]');

    % (9) görüş hattı açısı ψ (iniş noktası kamera konisinde mi?)
    nexttile; hold on; grid on;
    plot(t, psi, 'b', 'LineWidth', 1.2);  plot(tn, psi_n, 'k.', 'MarkerSize', 14);
    seg(t_hl, T_end, params.los_stc_cons, c_up);
    xline(t_hl, '--', 'Color', c_hl);
    xlim([0 T_end]);  ylim([0 80]);  ylabel('Görüş hattı açısı, \psi [deg]');  xlabel('Zaman [s]');

    %% ===== Şekil 2: 3B yörünge =====
    figure('Name', 'Yörünge', 'Color', 'w', 'Position', [150 120 900 800]);
    r = x(2:4, :);
    % hızla renklendirilmiş çizgi (surface ile renkli çizgi hilesi)
    surface([r(1, :); r(1, :)], [r(2, :); r(2, :)], [r(3, :); r(3, :)], [spd; spd], ...
            'FaceColor', 'none', 'EdgeColor', 'interp', 'LineWidth', 3);
    hold on;  grid on;  view(3);
    colormap(jet);  cb = colorbar;  cb.Label.String = 'Hız, ||v|| [m/s]';

    plot3(r(1, :), r(2, :), zeros(1, size(r, 2)), 'Color', [0.6 0.6 0.6]);        % zemine izdüşüm
    plot3(xn(2, :), xn(3, :), xn(4, :), 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 4);   % düğümler
    plot3(x(2, i_hl), x(3, i_hl), x(4, i_hl), '^', 'Color', c_hl, 'MarkerFaceColor', c_hl, 'MarkerSize', 9);
    plot3(x(2, i_h),  x(3, i_h),  x(4, i_h),  '^', 'Color', c_h,  'MarkerFaceColor', c_h,  'MarkerSize', 9);
    plot3(x(2, i_v),  x(3, i_v),  x(4, i_v),  '^', 'Color', c_v,  'MarkerFaceColor', c_v,  'MarkerSize', 9);

    % düğümlerde roketin gövdesi (gri) ve egzozu (kırmızı, itkinin tersine)
    L = 40;                                        % çizimdeki gövde uzunluğu [m] (gerçek ölçek değil)
    for k = 1:size(xn, 2)
        C_IB = CBI_fcn(xn(8:11, k))';              % roket → yer
        nose = C_IB*[0; 0; 1];                     % burun yönü
        p    = xn(2:4, k);
        body = [p - 0.5*L*nose, p + 0.5*L*nose];
        plot3(body(1, :), body(2, :), body(3, :), '-', 'Color', [0.35 0.35 0.35], 'LineWidth', 5);
        de = un(2, k);  pe = un(3, k);
        T_dir = C_IB*[sin(de)*cos(pe); sin(de)*sin(pe); cos(de)];   % itki yönü (yere göre)
        tail  = p - 0.5*L*nose;                                      % motor ucu
        flame = [tail, tail - 0.4*L*T_dir];
        plot3(flame(1, :), flame(2, :), flame(3, :), 'r-', 'LineWidth', 2);
    end
    plot3(0, 0, 0, 'kp', 'MarkerSize', 14, 'MarkerFaceColor', 'y');              % iniş noktası

    xlabel('x [m]');  ylabel('y [m]');  zlabel('İrtifa, z [m]');
    axis equal;  view(-50, 20);
    title('Yörünge (üçgenler: hız tetiği, 200 m ve 100 m tetikleri)');
end


function seg(t0, t1, val, c)
% SEG  [t0, t1] aralığında yatay kesikli sınır çizgisi
    plot([t0 t1], [val val], '--', 'Color', c, 'LineWidth', 1.2);
end

function y = clamp1(y)
% CLAMP1  acosd için [-1, 1]'e kırp (yuvarlama yüzünden 1.0000000001 karmaşık sayı verir)
    y = min(max(y, -1), 1);
end

function psi = los_angle(x, u)
% LOS_ANGLE  Kameranın baktığı yön ile "roketten iniş noktasına" yönü arasındaki açı [deg]
%   (dynamics.m'deki LOS kuralıyla aynı geometri)
    n = size(x, 2);
    psi = zeros(1, n);
    for k = 1:n
        db = u(4, k);  pb = u(5, k);
        los_B = -[sin(db)*cos(pb); sin(db)*sin(pb); cos(db)];     % kamera yönü (gövdeye göre)
        los_I = CBI_fcn(x(8:11, k))' * los_B;                      % yere göre
        d = -x(2:4, k);                                            % roketten iniş noktasına
        psi(k) = acosd(clamp1(dot(d, los_I) / (1e-8 + norm(d)*norm(los_I))));
    end
end