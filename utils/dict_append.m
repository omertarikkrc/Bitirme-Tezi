function d = dict_append(d, key, value)
% DICT_APPEND  Python'daki dict_appendü d.(key) listesinin sonuna value ekler.
%   Sayılar satır vektöründe, yazılar (örneğin 'Note') hücre dizisinde tutulur.
    if ischar(value) || isstring(value)%char or string ise cell array yapar
        value = {char(value)};
    end

    if ~isfield(d, key)%key yoksa
        d.(key) = value;
    else
        d.(key) = [d.(key), value];
    end
end
%bu fonksiyonda hata alabillirim sadece sayı ve cell array alıyor 
%ikisini beraber almayabilir.