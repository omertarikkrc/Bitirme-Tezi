function print_ite(d)
% PRINT_ITE  Kayıt defterinin (cost_dict) son satırını tablo olarak yazar (Python hücre 13).
%   Note'un son değeri 'Start' ise önce başlık satırını yazar.
%   Sayılar 2 basamağa yuvarlanır, en fazla 999999.99 gösterilir (Python'daki gibi).

    keys = fieldnames(d);
    w = max(cellfun(@length, keys)) + 4;            % sütun genişliği: en uzun alan adı + 4

    % --- başlık satırı (sadece ilk satırda) ---
    if strcmp(d.Note{end}, 'Start')
        line = '';
        for i = 1:numel(keys)
            line = [line, pad(keys{i}, w)];         %#ok<AGROW>
        end
        disp(line);
    end

    % --- değer satırı: her alanın son elemanı ---
    line = '';
    for i = 1:numel(keys)
        v = d.(keys{i});
        if iscell(v)
            s = v{end};                             % yazı (Note)
        else
            x = min(round(v(end), 2), 999999.99);   % 2 basamak, üst sınır 999999.99
            s = num2str(x);
        end
        line = [line, pad(s, w)];                   %#ok<AGROW>
    end
    disp(line);
end