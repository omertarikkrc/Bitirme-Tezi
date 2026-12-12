# CLAUDE.md — Bitirme tezi: Hiyerarşik MPC ile dikey iniş

## Proje
- Tez: "Hierarchical MPC for Optimal Vertical Landing of Spacecraft" (İTÜ Uzay Mühendisliği).
- `utils/`: Uzun, Açıkmeşe & Carson (2025) CT-cSTC Python kodunun **doğrulanmış MATLAB portu**.
  Python ile ~%0,3 içinde eşleşir: t_f = 22.6547 s, m_f = 90 368 kg; tek atış simülasyonu hedefe 0,5 mm uzaklıkta, −5 m/s ile iner.
- Amaç: bu planlayıcıyı üst katman yapıp altına doğrusal zamanla değişen bir izleme MPC'si eklemek
  (Sürüm A: tek plan + izleyici; Sürüm B: yeniden planlama + izleyici).
- Doğrulanmış sürüm `port-v1` etiketinde. Çalışma dalı `mpc`.
- Tasarım kararları, aşamalar ve kabul testleri: **`MPC_PLAN.md`**. Bu dosyayla çelişen bir şey yapma.

## Ortam
- Windows 11, MATLAB R2025b Update 5. MATLAB'a MATLAB MCP sunucusu üzerinden eriş.
- YALMIP 20250626, MOSEK 11.2.4, CasADi 3.8.1 path'te.
- Kullanıcı yolu boşluk ve Türkçe karakter içerir (`C:\Users\Ömer Tarık\...`): yolları her zaman tırnakla yaz, mümkünse `fullfile` ve repo köküne göre göreli yol kullan.
- Tam planlayıcı koşusu (85 + 15 tur) dakikalar sürer. Gereksiz yere tekrar koşma; geliştirmede `utils/sonuc_warm.mat` içindeki `prox_results_w` (X_new, U_new, sigma_new) referans planını yükle.
- Büyük çıktı dosyalarını (`.mat`, video) commit'leme; `mpc/sonuclar/` altına kaydet ve `.gitignore`'a ekle.

## Klasörler
- `utils/` — doğrulanmış planlayıcı. **Değiştirme.** Yalnızca iki onaylı istisna var:
  1. `main_rl.m`'deki planlama akışını `scp_planla(...)` fonksiyonuna taşımak. Sonrasında `main_rl` aynı sonucu vermeli (t_f, m_f, son konum ve hız).
  2. `dynamics.m`'ye yalnızca gerçek sistemde kullanılan rüzgâr parametresi eklemek (varsayılan 0; planlayıcı rüzgârı görmez).
- `mpc/` — tüm yeni kod. Testler `mpc/testler/` altında, tekrar çalıştırılabilir script'ler olarak.
- `rapor/`, `html/`, `notlar/` ve kökteki şablon dosyaları — dokunma.

## Çalışma şekli (otonom)
Kullanıcı başında olmayabilir. Onay beklemeden ilerle:
1. `MPC_PLAN.md`'deki aşamaları sırayla uygula. Her aşamada: kısa plan → uygulama → kabul testlerini MATLAB'da çalıştır → testler geçince yerel commit → `mpc/RAPOR.md`'ye aşama bölümü yaz.
2. Bir aşamanın kabul testleri geçmeden sonrakine geçme. Üç ciddi denemeden sonra hâlâ geçmiyorsa o aşamada dur ve durumu raporla.
3. Küçük belirsizliklerde makul olanı seç, raporda "Varsayım" olarak yaz ve devam et.
4. **Dur ve raporla** (kendin karar verme):
   - `utils/`'te yukarıdaki iki istisna dışında değişiklik gerekiyorsa,
   - `MPC_PLAN.md`'deki bir tasarım kararından sapmak gerekiyorsa,
   - geri alınamaz bir işlem gerekiyorsa (dosya silme, git geçmişini değiştirme).
5. **Faz 2'de** her iş paketi (İP) ayrı bir promptla başlatılır. Bir iş paketi bitince (testler → commit → RAPOR.md) dur ve kısa bir özet ver; sonraki iş paketine kendiliğinden geçme.

### `mpc/RAPOR.md` aşama bölümü (Türkçe)
- Ne yapıldı, hangi dosyalar eklendi/değişti
- Her yeni fonksiyon için kısa açıklama: girdi/çıktı ve algoritmanın adımları
- Kararlar ve varsayımlar
- Test sonuçları: sayılar yalnızca MATLAB çıktısından
- Açık sorular (kullanıcı dönünce tek tek konuşulacak)

Satır satır kod açıklamasını kullanıcı dönünce, isterse yap; raporda tekrar etme.

## Kodlama kuralları
- Her fonksiyon ayrı `.m` dosyasında. Kod yorumları İngilizce. Adlandırmada `utils/` stiline uy.
- Sayıları ve figürleri yalnızca MATLAB çıktısından raporla. Tahmini ya da hesaplanmamış sayı yazma.
- `utils/`'e dokunan her değişiklikten sonra regresyon testi çalıştır: planlayıcı aynı sonucu vermeli.

## Git
- Yalnızca `mpc` dalında çalış. `main` dalına ve `port-v1` etiketine dokunma.
- Her aşamanın testleri geçince yerel commit at; mesajlar İngilizce.
- **Push etme**; push'u kullanıcı yapar.
- Geçmişi yeniden yazma yok: rebase, `reset --hard`, force push kullanma.
- Etiket ve commit mesajları yapılan işi anlatsın; GitHub'a sonradan bakan biri anlayabilmeli. "Faz", "İP", "D1", "aşama" gibi iç kodları git adlarında kullanma.

## İletişim
- Kullanıcıyla Türkçe konuş.
- Kullanıcı birden fazla soru sorarsa tek tek cevapla; her cevaptan önce soruyu yaz.
