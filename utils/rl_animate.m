function rl_animate(results, params, save_file, speed)
% RL_ANIMATE  İnişin 3B animasyonu (Python'daki rocket_landing.gif'in karşılığı, sadeleştirilmiş).
%   results  : rl_unscale_results çıktısı (fiziksel birimler)
%   params   : fiziksel birimlerle params (rl_params_fcn())
%   save_file: (isteğe bağlı) 'inis.mp4' ya da 'inis.gif'; boş/verilmezse sadece ekranda oynatır
%   speed    : (isteğe bağlı) oynatma hızı; 1 = gerçek zaman (varsayılan), 2 = iki kat hızlı

    if nargin < 3, save_file = ''; end
    if nargin < 4, speed = 1; end

    t = results.times_all;  x = results.x_all;  u = results.u_all;
    r = x(2:4, :);
    L = 40;                                        % çizimdeki gövde uzunluğu [m] (gerçek ölçek değil)

    % --- kayıt ayarı ---
    do_save = ~isempty(save_file);
    is_gif  = false;
    fps     = 30;                                  % saniyedeki kare sayısı
    if do_save
        [~, ~, ext] = fileparts(save_file);
        is_gif = strcmpi(ext, '.gif');
        if is_gif
            fps = 15;                              % GIF dosyası küçük kalsın
        else
            vw = VideoWriter(save_file, 'MPEG-4');
            vw.FrameRate = fps;
            open(vw);
        end
    end

    % --- kare zamanları: sabit aralıklı, ara değerler doğrusal ---
    t_frames = unique([0 : speed/fps : t(end), t(end)]);
    xi = interp1(t, x.', t_frames).';             % 15 x kare sayısı
    ui = interp1(t, u.', t_frames).';             % 5 x kare sayısı

    % --- sahne ---
    fig = figure('Name', 'İniş animasyonu', 'Color', 'w', 'Position', [150 100 900 800]);
    ax  = axes(fig);  hold(ax, 'on');  grid(ax, 'on');
    pad = 60;
    xlim(ax, [min(r(1, :)) - pad, max(r(1, :)) + pad]);
    ylim(ax, [min(r(2, :)) - pad, max(r(2, :)) + pad]);
    zlim(ax, [0, max(r(3, :)) + pad]);
    daspect(ax, [1 1 1]);  view(ax, -50, 20);
    xlabel(ax, 'x [m]');  ylabel(ax, 'y [m]');  zlabel(ax, 'İrtifa, z [m]');

    plot3(ax, r(1, :), r(2, :), r(3, :), ':', 'Color', [0.75 0.75 0.75]);       % yolun tamamı (soluk)
    plot3(ax, 0, 0, 0, 'kp', 'MarkerSize', 14, 'MarkerFaceColor', 'y');         % iniş noktası

    h_trail  = plot3(ax, NaN, NaN, NaN, 'b-', 'LineWidth', 2);                  % geçilen yol
    h_shadow = plot3(ax, NaN, NaN, NaN, '-', 'Color', [0.6 0.6 0.6]);            % zemindeki gölgesi
    h_body   = plot3(ax, NaN, NaN, NaN, '-', 'Color', [0.3 0.3 0.3], 'LineWidth', 6);
    h_flame  = plot3(ax, NaN, NaN, NaN, '-', 'Color', [1 0.35 0], 'LineWidth', 4);
    h_los    = plot3(ax, NaN, NaN, NaN, ':', 'Color', [1 0.65 0], 'LineWidth', 1.5);
    h_txt    = annotation(fig, 'textbox', [0.02 0.80 0.25 0.17], 'String', '', ...
                          'FitBoxToText', 'on', 'BackgroundColor', 'w', 'FontName', 'Consolas');

    % --- kareler ---
    t0 = tic;
    for k = 1:numel(t_frames)
        if ~ishandle(fig), break; end              % pencere kapatılırsa dur

        p    = xi(2:4, k);
        q    = xi(8:11, k);  q = q / norm(q);      % ara değer sonrası birim uzunluğa getir
        C_IB = CBI_fcn(q)';                        % roket → yer
        nose = C_IB*[0; 0; 1];
        tail = p - 0.5*L*nose;                     % motor ucu

        T  = ui(1, k);  de = ui(2, k);  pe = ui(3, k);
        T_dir = C_IB*[sin(de)*cos(pe); sin(de)*sin(pe); cos(de)];      % itki yönü (yere göre)
        db = ui(4, k);  pb = ui(5, k);
        los_I = -C_IB*[sin(db)*cos(pb); sin(db)*sin(pb); cos(db)];     % kameranın baktığı yön

        idx = t <= t_frames(k);
        setline(h_trail,  [r(:, idx), p]);
        setline(h_shadow, [r(1:2, idx), p(1:2); zeros(1, nnz(idx) + 1)]);
        setline(h_body,   [tail, p + 0.5*L*nose]);
        setline(h_flame,  [tail, tail - 0.7*L*(T/params.T_max)*T_dir]);   % uzunluk itkiyle orantılı
        setline(h_los,    [p, p + norm(p)*los_I]);                        % iniş noktası kadar uzun

        tilt = acosd(min(max(1 - 2*(q(2)^2 + q(3)^2), -1), 1));
        h_txt.String = {sprintf('t    = %6.2f s',    t_frames(k)), ...
                        sprintf('h    = %6.1f m',    p(3)), ...
                        sprintf('|v|  = %6.1f m/s',  norm(xi(5:7, k))), ...
                        sprintf('T    = %6.0f kN',   T/1e3), ...
                        sprintf('m    = %6.0f kg',   xi(1, k)), ...
                        sprintf('eğim = %6.1f°',     tilt)};
        drawnow;

        if do_save
            frame = getframe(fig);
            if is_gif
                [A, map] = rgb2ind(frame2im(frame), 256);
                if k == 1
                    imwrite(A, map, save_file, 'gif', 'LoopCount', Inf, 'DelayTime', 1/fps);
                else
                    imwrite(A, map, save_file, 'gif', 'WriteMode', 'append', 'DelayTime', 1/fps);
                end
            else
                writeVideo(vw, frame);
            end
        else
            while toc(t0) < t_frames(k)/speed      % ekranda gerçek zamana yetiş
                pause(0.001);
            end
        end
    end

    if do_save && ~is_gif
        close(vw);
    end
    if do_save
        fprintf('Animasyon kaydedildi: %s\n', save_file);
    end
end


function setline(h, P)
% SETLINE  Bir çizginin noktalarını güncelle (P: 3 x n)
    set(h, 'XData', P(1, :), 'YData', P(2, :), 'ZData', P(3, :));
end