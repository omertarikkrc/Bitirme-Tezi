%% rapor_sekilleri.m  Rapor için grafikler ve sayılar
% Çalıştırma: bu dosyayı MATLAB'da açıp Run (F5). Nereden çalıştırıldığı fark etmez.
% Girdi : ../utils/sonuc_85.mat (prox_results), ../utils/sonuc_warm.mat (prox_results_w)
% Çıktı : figures/fig_trajectory.pdf, fig_histories.pdf, fig_convergence.pdf
%         ve komut penceresinde rapordaki bütün sayılar (BÖLÜM 1-6)
% İpucu : çıktıyı dosyaya almak için önce  diary('rapor_sayilari.txt')  sonra  diary off

clear; clc; format long g
here   = fileparts(mfilename('fullpath'));
utils  = fullfile(here, '..', 'utils');
figdir = fullfile(here, 'figures');
addpath(utils);
if ~exist(figdir, 'dir'), mkdir(figdir); end

%% 1. Parametreler ve sonuçlar (main_rl.m ile aynı hazırlık)
params      = rl_params_fcn();
params      = initialize_trajectory(params);
params      = rl_scale_params(params);        % ölçekli (simülasyon için)
params_phys = rl_params_fcn();                % fiziksel (sınırlar için)
S1  = load(fullfile(utils, 'sonuc_85.mat'),   'prox_results');
S2  = load(fullfile(utils, 'sonuc_warm.mat'), 'prox_results_w');
pr1 = S1.prox_results;                        % 1. aşama: 85 tur, sabit ağırlık
pr2 = S2.prox_results_w;                      % 2. aşama: 15 tur, uyarlanabilir

%% 2. İnce adımlı simülasyon (main_rl.m Adım 11 ile aynı)
res_sc = run_simulation(pr2, params);         % ölçekli
res    = rl_unscale_results(res_sc, params_phys);
t  = res.times_all;    x  = res.x_all;    u  = res.u_all;
tn = res.times_nodes;  xn = res.x_nodes;  un = res.u_nodes;
tf = tn(end);

%% 3. Çizilen büyüklükler (fiziksel birimler)
h    = x(4, :);                                      % irtifa [m]
rh   = vecnorm(x(2:3, :));                           % hedefe yatay mesafe [m]
spd  = vecnorm(x(5:7, :));                           % hız [m/s]
tilt = acosd(clamp1(1 - 2*(x(9, :).^2 + x(10, :).^2)));   % eğim [deg]
omg  = rad2deg(vecnorm(x(12:14, :)));                % açısal hız [deg/s]
gs   = atan2d(rh, h);                                % konide dikeyden açı [deg]
T    = u(1, :)/1e6;                                  % itki [MN]
de   = rad2deg(u(2, :));                             % gimbal açısı [deg]
db   = rad2deg(u(4, :));                             % kamera açısı [deg]
los  = los_angle(x, u);                              % görüş hattı açısı [deg]

hn    = xn(4, :);   rhn = vecnorm(xn(2:3, :));   spdn = vecnorm(xn(5:7, :));
tiltn = acosd(clamp1(1 - 2*(xn(9, :).^2 + xn(10, :).^2)));
Tn    = un(1, :)/1e6;   den = rad2deg(un(2, :));

% kodun kullandığı sınırlar (paylarla)
p = params_phys;
lim.T_wide  = [p.alpha_T_min*p.T_min, p.T_max]/1e6;          % 2.69-6.6 MN
lim.T_narr  = [p.T_min_aft, p.T_max_aft]/1e6;                % 0.88-2.2 MN
lim.spd     = p.alpha_spd_stc_cons*p.spd_stc_cons;           % 19 m/s
lim.omg     = p.alpha_omega_stc_cons*p.omega_stc_cons;       % 2.475 deg/s
lim.tilt    = p.alpha_theta_stc_cons*p.theta_stc_cons;       % 4.6 deg
lim.gim     = p.delta_stc_cons;                              % 1 deg
lim.los     = p.alpha_los_stc_cons*p.los_stc_cons;           % 4.9 deg
lim.cone    = 90 - p.alpha_gs_stc_cons*p.gs_stc_cons;        % 11.8 deg (koddaki)
h1  = p.alt_stc_trig;                                        % 100 m
h1a = p.alt_stc_trig*p.alpha_alt_stc_trig;                   % 110 m
h2  = p.alt_stc_trig_los;                                    % 200 m
h2a = p.alt_stc_trig_los*p.alpha_alt_alt_stc_trig_los;       % 220 m
h0  = p.alt_stc_trig_los_gs_done;                            % 2 m

slow = (spd < p.spd_stc_trig) & (tilt < p.theta_stc_trig);   % yavaş VE dik
t_slow = t(find(slow, 1));
t_h2a = t(find(h <= h2a, 1));   t_h2 = t(find(h <= h2, 1));
t_h1a = t(find(h <= h1a, 1));   t_h1 = t(find(h <= h1, 1));
t_h0  = t(find(h <= h0, 1));

%% 4. Rapordaki sayılar
fprintf('\n===== BÖLÜM 1: Planlayıcı sonuçları (Tablo: MATLAB sütunu) =====\n');
fprintf('1. aşama: t_f = %.4f s, son kütle = %.2f kg\n', sum(pr1.sigma_new), pr1.X_new(1, end)*params.m_scale);
fprintf('2. aşama: t_f = %.4f s, son kütle = %.2f kg\n', sum(pr2.sigma_new), pr2.X_new(1, end)*params.m_scale);

fprintf('\n===== BÖLÜM 2: Simülasyon (Results, yörünge paragrafı) =====\n');
fprintf('uçuş süresi %.4f s, son kütle %.2f kg, harcanan yakıt %.1f kg\n', tf, x(1, end), p.m_wet - x(1, end));
fprintf('iniş: hedefe uzaklık %.4f mm, hız [%.5f %.5f %.5f] m/s\n', 1e3*norm(x(2:4, end)), x(5:7, end));
mm = zeros(1, numel(tn));
for k = 1:numel(tn)
    j = find(abs(t - tn(k)) < 1e-9, 1);
    mm(k) = norm(x(2:4, j) - xn(2:4, k));
end
fprintf('simülasyon ile düğümler arasındaki en büyük konum farkı %.4f mm\n', 1e3*max(mm));
[vmax, iv] = max(spd);
fprintf('en büyük hız %.2f m/s, t = %.2f s\n', vmax, t(iv));
it5 = find(tilt >= 5, 1, 'last');
fprintf('eğim %.2f s''den sonra hep 5 deg altında\n', t(it5 + 1));
fprintf('\n  düğüm   t [s]   h [m]  yatay [m]  hız [m/s]  eğim [deg]  itki [MN]  gimbal [deg]\n');
for k = 1:numel(tn)
    fprintf('  %4d  %6.2f  %6.1f  %8.1f  %8.2f  %9.2f  %8.3f  %10.2f\n', ...
            k, tn(k), hn(k), rhn(k), spdn(k), tiltn(k), Tn(k), den(k));
end

fprintf('\n===== BÖLÜM 3: Tetiklerin devreye girdiği anlar =====\n');
fprintf('yavaş ve dik (hız < 35 m/s ve eğim < 60 deg): t = %.2f s, irtifa %.1f m\n', t_slow, h(find(slow, 1)));
fprintf('h <= 220 m: %.2f s   h <= 200 m: %.2f s\n', t_h2a, t_h2);
fprintf('h <= 110 m: %.2f s   h <= 100 m: %.2f s   h <= 2 m: %.2f s\n', t_h1a, t_h1, t_h0);

fprintf('\n===== BÖLÜM 4: Kısıt tablosu (en büyük değerler) =====\n');
a100 = h <= h1;  a110 = h <= h1a;  cone = (h <= h1) & (h >= h0);  losm = (h <= h2a) & (h >= h0);
fprintf('itki (her zaman)            %.3f .. %.3f MN\n', min(T), max(T));
fprintf('gimbal (her zaman)          %.2f deg\n', max(abs(de)));
fprintf('kamera açısı (her zaman)    %.2f deg\n', max(abs(db)));
fprintf('açısal hız (her zaman)      %.2f deg/s\n', max(omg));
fprintf('glideslope (her zaman)      %.2f deg (dikeyden)\n', max(gs(h > 0.5)));
fprintf('eğim (100 m altı)           %.2f deg   sınır %.2f\n', max(tilt(a100)), lim.tilt);
fprintf('dar koni (2-100 m)          %.2f deg   sınır %.2f\n', max(gs(cone)), lim.cone);
fprintf('gimbal (100 m altı)         %.3f deg   sınır %.2f\n', max(abs(de(a100))), lim.gim);
fprintf('hız (110 m altı)            %.2f m/s   sınır %.2f\n', max(spd(a110)), lim.spd);
fprintf('açısal hız (110 m altı)     %.3f deg/s sınır %.3f\n', max(omg(a110)), lim.omg);
fprintf('görüş hattı (2-220 m)       %.2f deg   sınır %.2f\n', max(los(losm)), lim.los);
fprintf('itki, yavaş ve dik          %.3f .. %.3f MN  bant %.2f-%.2f\n', min(T(slow)), max(T(slow)), lim.T_narr);
fprintf('itki, hızlı veya eğik       %.3f .. %.3f MN  bant %.2f-%.2f\n', min(T(~slow)), max(T(~slow)), lim.T_wide);

fprintf('\n===== BÖLÜM 5: Aşımlar nerede (kod sınırı / makale sınırı) =====\n');
asim('gimbal > 1 deg (100 m altı)', t, h, abs(de), a100, lim.gim);
asim('hız > 19 m/s (110 m altı)', t, h, spd, a110, lim.spd);
asim('hız > 20 m/s (110 m altı)', t, h, spd, a110, p.spd_stc_cons);
asim('açısal hız > 2.475 (110 m altı)', t, h, omg, a110, lim.omg);
asim('açısal hız > 2.5 (110 m altı)', t, h, omg, a110, p.omega_stc_cons);
asim('görüş hattı > 4.9 deg (2-220 m)', t, h, los, losm, lim.los);
asim('görüş hattı > 5 deg (2-220 m)', t, h, los, losm, p.los_stc_cons);
asim('itki > 2.2 MN (yavaş ve dik)', t, h, T, slow, lim.T_narr(2));
asim('itki < 2.69 MN (hızlı veya eğik)', t, h, -T, ~slow, -lim.T_wide(1));
k = (~slow) & (T < lim.T_wide(1));
fprintf('  bu aralıkta hız %.2f .. %.2f m/s, eğim en çok %.1f deg\n', min(spd(k)), max(spd(k)), max(tilt(k)));
y  = res_sc.x_all(15, :);                     % ceza durumu (ölçekli)
yk = zeros(1, numel(tn));
for k = 1:numel(tn), yk(k) = y(find(abs(t - tn(k)) < 1e-9, 1)); end
dy = diff(yk);
fprintf('ceza durumu: aralık başına artış (beta = 1e-4):\n'); fprintf('  %.3e', dy); fprintf('\n');
fprintf('  beta''nın %%99''undan fazla artan aralık sayısı: %d / %d, toplam artış %.3e\n', ...
        sum(dy > 0.99e-4), numel(dy), yk(end) - yk(1));

fprintf('\n===== BÖLÜM 6: Yakınsama ve süre (Section VI) =====\n');
tf1 = pr1.sigma_cost*params.t_f/params.w_sigma;   % her turdaki uçuş süresi
tf2 = pr2.sigma_cost*params.t_f/params.w_sigma;
[tmax, imax] = max(tf1);
[tmin, imin] = min(tf1);
fprintf('uçuş süresi: başlangıç %.4f s, en küçük %.4f s (tur %d), en büyük %.4f s (tur %d), tur 85 = %.4f s\n', ...
        tf1(1), tmin, imin - 1, tmax, imax - 1, tf1(end));
fprintf('2. aşama: %.4f -> %.4f s (fark %.4f s)\n', tf2(1), tf2(end), tf2(1) - tf2(end));
fprintf('azalma hızı: 1. aşama %.4f s/tur (tur %d-85), 2. aşama %.4f s/tur\n', ...
        (tmax - tf1(end))/(85 - (imax - 1)), imax - 1, (tf2(1) - tf2(end))/15);
i01 = find(pr1.nlcd < 0.1, 1);
fprintf('doğrusal olmayan hata cezası: başta %.3e, ilk kez < 0.1 tur %d (%.3f), sonda %.3f\n', ...
        pr1.nlcd(1), i01 - 1, pr1.nlcd(i01), pr2.nlcd(end));
rho1 = pr1.Rho(2:end);
neg1 = find(rho1 < 0);
fprintf('1. aşamada negatif rho: %d tur (turlar: %s)\n', numel(neg1), mat2str(neg1));
up1 = find(diff(pr1.nlcd) > 0);  up1 = up1(up1 <= 50);      % hata cezasının arttığı turlar (Şekil 3b'deki tepeler)
fprintf('hata cezasının arttığı turlar (1-50): %s, negatif rho turlarıyla aynı mı: %d\n', ...
        mat2str(up1), isequal(up1(:), neg1(:)));
fprintf('2. aşamada rho: %.3f .. %.3f, notlar: %s\n', min(pr2.Rho(2:end)), max(pr2.Rho(2:end)), strjoin(reshape(cellstr(unique(pr2.Note(2:end))), 1, []), ', '));
fprintf('2. aşamada güven bölgesi ağırlığı: %s\n', mat2str(unique(pr2.W_TR)));
fprintf('tahmin edilen iyileşme (D_L) sonda: 1. aşama %.4f, 2. aşama %.4f; 2. aşamada %.4f .. %.4f\n', ...
        pr1.D_L(end), pr2.D_L(end), min(pr2.D_L(2:end)), max(pr2.D_L(2:end)));
fprintf('tur süresi ortalama: 1. aşama %.2f s (ayrıklaştırma %.2f, alt problem %.2f), 2. aşama %.2f s (ayrıklaştırma %.2f, alt problem %.2f)\n', ...
        mean(pr1.T_Ite(2:end)), mean(pr1.T_Disc(2:end)), mean(pr1.T_SubP(2:end)), ...
        mean(pr2.T_Ite(2:end)), mean(pr2.T_Disc(2:end)), mean(pr2.T_SubP(2:end)));
tsp = pr1.T_SubP(2:end);
fprintf('1. aşama alt problem süresi, 10 turluk ortalamalar, s:');
for k = 1:10:numel(tsp), fprintf(' %.2f', mean(tsp(k:min(k + 9, numel(tsp))))); end
fprintf('\n2. aşama alt problem süresi: %.2f .. %.2f s\n', min(pr2.T_SubP(2:end)), max(pr2.T_SubP(2:end)));
fprintf('toplam: %.1f s + %.1f s = %.1f s (%.2f dk)\n', sum(pr1.T_Ite(2:end)), sum(pr2.T_Ite(2:end)), ...
        sum(pr1.T_Ite(2:end)) + sum(pr2.T_Ite(2:end)), (sum(pr1.T_Ite(2:end)) + sum(pr2.T_Ite(2:end)))/60);

%% 5. Grafikler (şablon: Times New Roman, bütün yazılar aynı boyda ve en az 8 pt, eksen "Altitude, m" biçiminde, başlık yok)
BLUE = [0.145 0.490 0.878];  ORANGE = [0.957 0.447 0.188];  AQUA = [0 0.722 0.580];
INK = [0.10 0.10 0.10];  GRAY = [0.40 0.40 0.40];

% --- Şekil: zaman grafikleri ---
f1 = new_fig(6.5, 4.3);
tiledlayout(f1, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile; hold on; box on; grid on;                                  % a) irtifa
plot(t, h, 'Color', BLUE, 'LineWidth', 1.2);  nodes(tn, hn);
plot([0 tf], [h2a h2a], ':', 'Color', GRAY);  plot([0 tf], [h1a h1a], ':', 'Color', GRAY);
text(0.3, h2a + 25, '220 m', 'FontSize', fig_fs(), 'Color', GRAY);
text(0.3, h1a + 25, '110 m', 'FontSize', fig_fs(), 'Color', GRAY);
fin(ax, tf, [0 520], 'Altitude, m', 'a)');
ax = nexttile; hold on; box on; grid on;                                  % b) hız
plot(t, spd, 'Color', BLUE, 'LineWidth', 1.2);  nodes(tn, spdn);
plot([0 tf], [35 35], ':', 'Color', GRAY);  text(4.5, 39, 'trigger 35 m/s', 'FontSize', fig_fs(), 'Color', GRAY);
plot([t_h1a tf], [lim.spd lim.spd], '--', 'Color', INK);
fin(ax, tf, [0 65], 'Speed, m/s', 'b)');  trig(t_h1a, [0 65], '110 m', GRAY);
ax = nexttile; hold on; box on; grid on;                                  % c) eğim
plot(t, tilt, 'Color', BLUE, 'LineWidth', 1.2);  nodes(tn, tiltn);
plot([0 tf], [60 60], ':', 'Color', GRAY);  text(2.0, 65, 'trigger 60 deg', 'FontSize', fig_fs(), 'Color', GRAY);
plot([t_h1 tf], [lim.tilt lim.tilt], '--', 'Color', INK);
fin(ax, tf, [0 95], 'Tilt angle, deg', 'c)');  trig(t_h1, [0 95], '100 m', GRAY);
ax = nexttile; hold on; box on; grid on;                                  % d) itki
plot(t, T, 'Color', ORANGE, 'LineWidth', 1.2);  nodes(tn, Tn);
plot([0 t_slow], lim.T_wide([1 1]), '--', 'Color', INK);  plot([0 t_slow], lim.T_wide([2 2]), '--', 'Color', INK);
plot([t_slow tf], lim.T_narr([1 1]), '--', 'Color', INK);  plot([t_slow tf], lim.T_narr([2 2]), '--', 'Color', INK);
fin(ax, tf, [0 7.2], 'Thrust, MN', 'd)');  trig(t_slow, [0 7.2], 'slow and upright', GRAY, 'left');
ax = nexttile; hold on; box on; grid on;                                  % e) gimbal
plot(t, de, 'Color', ORANGE, 'LineWidth', 1.2);  nodes(tn, den);
plot([0 tf], [10 10], '--', 'Color', INK);  plot([0 tf], [-10 -10], '--', 'Color', INK);
plot([t_h1 tf], [lim.gim lim.gim], '--', 'Color', INK);  plot([t_h1 tf], -[lim.gim lim.gim], '--', 'Color', INK);
fin(ax, tf, [-12 12], 'Gimbal angle, deg', 'e)');  trig(t_h1, [-12 12], '100 m', GRAY);
ax = nexttile; hold on; box on; grid on;                                  % f) görüş hattı
m2 = h > h0;
plot(t(m2), los(m2), 'Color', ORANGE, 'LineWidth', 1.2);
plot([t_h2a t_h0], [lim.los lim.los], '--', 'Color', INK);
fin(ax, tf, [0 40], 'Line-of-sight angle, deg', 'f)');  trig(t_h2a, [0 40], '220 m', GRAY);
save_fig(f1, fullfile(figdir, 'fig_histories.pdf'));

% --- Şekil: yörünge ---
f2 = new_fig(6.5, 3.0);
tiledlayout(f2, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile; hold on; grid on;                                          % a) 3B görünüm
[TH, ZZ] = meshgrid(linspace(0, 2*pi, 25), linspace(0, 500, 3));
RR = ZZ*tand(35);
mesh(RR.*cos(TH), RR.*sin(TH), ZZ, 'FaceColor', 'none', 'EdgeColor', [0.88 0.88 0.88]);
plot3(x(2, :), x(3, :), x(4, :), 'Color', BLUE, 'LineWidth', 1.4);
plot3(xn(2, :), xn(3, :), xn(4, :), 'o', 'MarkerSize', 3.5, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', INK);
for k = 1:numel(tn)
    CIB = CBI_fcn(xn(8:11, k))';
    zb  = CIB*[0; 0; 1];                                  % gövde ekseni
    T_I = CIB*[sind(den(k))*cos(un(3, k)); sind(den(k))*sin(un(3, k)); cosd(den(k))];
    p0  = xn(2:4, k);  pb = p0 - 18*zb;  L = 14*un(1, k)/2.2e6;
    plot3([pb(1) p0(1) + 18*zb(1)], [pb(2) p0(2) + 18*zb(2)], [pb(3) p0(3) + 18*zb(3)], 'Color', INK, 'LineWidth', 1.6);
    plot3([pb(1) pb(1) - L*T_I(1)], [pb(2) pb(2) - L*T_I(2)], [pb(3) pb(3) - L*T_I(3)], 'Color', ORANGE, 'LineWidth', 1.2);
end
xlim([-300 300]); ylim([-300 300]); zlim([0 520]); view(-38, 18);
xticks([-200 0 200]); yticks([-200 0 200]); zticks([0 250 500]);
xlabel('Position x, m'); ylabel('Position y, m'); zlabel('Altitude, m');
tag(ax, 'a)');
ax = nexttile; hold on; box on; grid on;                                  % b) irtifa - yatay mesafe
hh = linspace(0, 520, 50);  hs = linspace(0, 100, 20);
p1 = plot(rh, h, 'Color', BLUE, 'LineWidth', 1.4);
plot(rhn, hn, 'o', 'MarkerSize', 3.5, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', INK);
p2 = plot(hh*tand(35), hh, '--', 'Color', INK);
p3 = plot(hs*tand(5), hs, '-', 'Color', AQUA, 'LineWidth', 1.1);
p4 = plot(hs*tand(lim.cone), hs, '-.', 'Color', AQUA, 'LineWidth', 1.1);
lgd2 = legend([p2 p3 p4], {'Glideslope, 35 deg', 'Narrow cone, 5 deg (paper)', ...
        sprintf('Narrow cone, %.1f deg (code)', lim.cone)}, 'Location', 'northwest', 'Box', 'off', 'FontSize', fig_fs(), 'FontName', 'Times New Roman');
try, lgd2.ItemTokenSize = [18 8]; catch, end                             % kısa çizgi örneği: yazı eğriye değmesin
xlim([0 300]); ylim([0 520]);
xlabel('Horizontal distance to target, m'); ylabel('Altitude, m');
tag(ax, 'b)', -0.10);
save_fig(f2, fullfile(figdir, 'fig_trajectory.pdf'));

% --- Şekil: yakınsama ---
f3 = new_fig(6.5, 2.5);
tiledlayout(f3, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
it1 = 0:numel(tf1) - 1;  it2 = 85 + (0:numel(tf2) - 1);
ax = nexttile; hold on; box on; grid on;                                  % a) uçuş süresi
plot(it1, tf1, 'Color', BLUE, 'LineWidth', 1.2);  plot(it2, tf2, 'Color', ORANGE, 'LineWidth', 1.2);
xlim([0 100]); xlabel('Iteration'); ylabel('Flight time, s'); tag(ax, 'a)');
ax = nexttile; hold on; box on; grid on;                                  % b) hata cezası: 1e4 * sum|plan - RK4|
semilogy(it1, pr1.nlcd, 'Color', BLUE, 'LineWidth', 1.2);  semilogy(it2, pr2.nlcd, 'Color', ORANGE, 'LineWidth', 1.2);
set(ax, 'YScale', 'log', 'YTick', 10.^(-2:2:8), 'YMinorGrid', 'off', 'YMinorTick', 'off');   % ara ızgara çizgileri kapalı
xlim([0 100]); ylim([1e-2 1e8]); xlabel('Iteration'); ylabel('Defect penalty'); tag(ax, 'b)');
lgd = legend({'Constant weight', 'Adaptive weight'}, 'Location', 'northeast', 'Box', 'off', ...   % sağ üst boş: eğrilere değmez
             'FontSize', fig_fs(), 'FontName', 'Times New Roman');
try, lgd.ItemTokenSize = [15 8]; catch, end                              % kısa çizgi örneği
ax = nexttile; hold on; box on; grid on;                                  % c) tahmin edilen iyileşme
semilogy(it1(2:end), abs(pr1.D_L(2:end)), 'Color', BLUE, 'LineWidth', 1.2);
semilogy(it2(2:end), abs(pr2.D_L(2:end)), 'Color', ORANGE, 'LineWidth', 1.2);
plot([85 100], [1e-4 1e-4], '--', 'Color', INK);                          % durma testi sadece 2. aşamada var
text(83, 1e-4, 'stopping threshold', 'HorizontalAlignment', 'right', 'VerticalAlignment', 'middle', 'FontSize', fig_fs(), 'Color', GRAY);
set(ax, 'YScale', 'log', 'YTick', 10.^(-4:4:8), 'YMinorGrid', 'off', 'YMinorTick', 'off');
xlim([0 100]); ylim([1e-5 1e8]); xlabel('Iteration'); ylabel('Predicted improvement'); tag(ax, 'c)');
save_fig(f3, fullfile(figdir, 'fig_convergence.pdf'), 10.5);   % log eksenlerdeki üsler de >= 8 pt olsun

fprintf('\nGrafikler kaydedildi: %s\n', figdir);

%% ---------------------------------------------------------------- yardımcı fonksiyonlar
function f = new_fig(w, hgt)
% NEW_FIG  Raporda basılacağı boyutta (inç) beyaz figür, Times New Roman yazı
    f = figure('Color', 'w', 'Units', 'inches', 'Position', [1 1 w hgt], ...
               'DefaultAxesFontName', 'Times New Roman', 'DefaultAxesFontSize', fig_fs(), ...
               'DefaultAxesLabelFontSizeMultiplier', 1, 'DefaultAxesTitleFontSizeMultiplier', 1, ...
               'DefaultTextFontName', 'Times New Roman', 'DefaultTextFontSize', fig_fs());
    try, theme(f, 'light'); catch, end      % R2025: koyu tema yerine açık tema
    ink = [0.15 0.15 0.15];
    set(f, 'DefaultAxesColor', 'w', 'DefaultAxesXColor', ink, 'DefaultAxesYColor', ink, ...
           'DefaultAxesZColor', ink, 'DefaultTextColor', 'k');
end

function v = fig_fs()
% FIG_FS  Şekillerdeki bütün yazıların boyu (pt). Şablon: yazılar aynı boyda ve en az 8 pt.
%   Şekiller rapora ~%5 büyütülerek girer, yazılar raporda ~10 pt olur.
    v = 9.5;
end

function save_fig(f, file, fs)
% SAVE_FIG  Bütün yazıları aynı boya (fs, varsayılan fig_fs) getirir, eksen araç
%   çubuklarını gizler ve beyaz arka planla vektörel PDF kaydeder. (tiledlayout küçük
%   panellerde yazıyı kendiliğinden küçültüyor; boyu burada elle vermek bunu engeller.)
%   Log eksenli şekilde fs = 10.5: MATLAB üsleri (10^4'teki 4) ~0.77 kat küçük yazıyor.
    if nargin < 3, fs = fig_fs(); end
    axs = findall(f, 'Type', 'axes');
    for k = 1:numel(axs)
        set(axs(k), 'FontSize', fs, 'LabelFontSizeMultiplier', 1, 'TitleFontSizeMultiplier', 1);
        try, axs(k).Toolbar.Visible = 'off'; catch, end
    end
    set(findall(f, 'Type', 'legend'), 'FontSize', fs);
    set(findall(f, 'Type', 'text'),   'FontSize', fs);
    drawnow;
    exportgraphics(f, file, 'ContentType', 'vector', 'BackgroundColor', 'white');
end

function nodes(tn, yn)
% NODES  Düğümleri beyaz içli siyah daire olarak çizer
    plot(tn, yn, 'o', 'MarkerSize', 3.5, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', [0.1 0.1 0.1]);
end

function fin(ax, tf, yl, ylab, lab)
% FIN  Eksen sınırları, etiketler ve alt köşedeki a), b) ... etiketi
    xlim(ax, [0 tf]);  ylim(ax, yl);
    xlabel(ax, 'Time, s');  ylabel(ax, ylab);
    tag(ax, lab);
end

function tag(ax, lab, xoff)
% TAG  Şablon kuralı: parça etiketi (a), b) ...) grafiğin altında, solda
    if nargin < 3, xoff = -0.20; end
    text(ax, xoff, -0.06, lab, 'Units', 'normalized', 'FontSize', fig_fs(), ...
         'VerticalAlignment', 'top', 'HorizontalAlignment', 'left');
end

function trig(tt, yl, lab, c, ha)
% TRIG  Tetiğin devreye girdiği an: dikey noktalı çizgi ve üstte etiket
    if nargin < 5, ha = 'center'; end
    plot([tt tt], yl, ':', 'Color', c, 'LineWidth', 0.9);
    text(tt, yl(2), lab, 'VerticalAlignment', 'bottom', 'HorizontalAlignment', ha, ...
         'FontSize', fig_fs(), 'Color', c);
end

function asim(name, t, h, val, mask, lim)
% ASIM  Bir sınırın aşıldığı zaman ve irtifa aralığını yazar
    idx = find(mask & val > lim);
    if isempty(idx)
        fprintf('%-34s aşım yok\n', name);  return
    end
    [vmax, j] = max(val(idx));
    fprintf('%-34s t = %.2f-%.2f s, h = %.1f-%.1f m, en kötü %.3f (t = %.2f s, h = %.1f m)\n', ...
            name, t(idx(1)), t(idx(end)), max(h(idx)), min(h(idx)), abs(vmax), t(idx(j)), h(idx(j)));
end

function y = clamp1(y)
% CLAMP1  acosd için [-1, 1]'e kırp
    y = min(max(y, -1), 1);
end

function psi = los_angle(x, u)
% LOS_ANGLE  Kamera yönü ile "roketten iniş noktasına" yönü arasındaki açı [deg] (rl_plot ile aynı)
    n = size(x, 2);
    psi = zeros(1, n);
    for k = 1:n
        db = u(4, k);  pb = u(5, k);
        los_B = -[sin(db)*cos(pb); sin(db)*sin(pb); cos(db)];
        los_I = CBI_fcn(x(8:11, k))' * los_B;
        d = -x(2:4, k);
        psi(k) = acosd(clamp1(dot(d, los_I) / (1e-8 + norm(d)*norm(los_I))));
    end
end
