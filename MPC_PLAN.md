# MPC_PLAN.md — Hiyerarşik MPC: tasarım kararları ve aşamalar

Bu dosya kullanıcıyla tartışılıp onaylanmış kararları içerir. "Karar" olarak yazılanlardan sapma; sapman gerekiyorsa dur ve `mpc/RAPOR.md`'ye yaz.
"Uygulama ayrıntısı" olarak yazılanlar deneme yanılmayla belirlenir:
1. Yaklaşık bir değerle başla.
2. Çalıştır ve sonuçlara bak.
3. Gerekirse değiştir.

Her denemeyi raporda "Varsayım" başlığı altında yaz: hangi değer denendi, sonuç ne oldu, neden değiştirildi.

## 1. Mimari
- **Üst katman (planlayıcı):** `utils/` içindeki CT-cSTC SCP planlayıcısı. K = 15 düğüm, serbest bitiş süresi (σ_k zaman genişletmesi), daralan ufuk (her zaman yere kadar planlar).
- **Alt katman (izleyici):** Doğrusal zamanla değişen izleme MPC'si. Plandan sapmayı (δx, δu) küçültür.
- **Sürüm A:** Tek plan (ilk plan) + izleyici.
- **Sürüm B:** Yeniden planlama + izleyici.
- **Açık döngü:** Planın girdisi geri besleme olmadan uygulanır. Kıyas için kullanılır.

## 2. Referans (Karar)
- `build_reference`: Plandan sabit 0,1 s ızgarada referans üretir.
  - `u_ref(t)`: Düğümler arasında FOH (doğrusal ara değer).
  - `x_ref(t)`: Plan, ilk düğümden başlayıp RK4 ile uçurularak elde edilir. Bir 0,1 s adımı düğüm zamanını geçiyorsa adım düğümde bölünür (FOH'un kırılma noktası). Son adım 0,1 s'den kısa olabilir.
- Referans plan: `utils/sonuc_warm.mat` → `prox_results_w` (X_new, U_new, sigma_new); t_f = 22.6547 s. Ölçekli/ölçeksiz birimlere dikkat et (`rl_scale_params`, `rl_unscale_results`).

## 3. Alt katman: izleme MPC'si (Karar)
- **Durum:** 14 durum: m, r(3), v(3), q(4), ω(3). STC ceza durumu y (15.) izleyiciye girmez; gerçek sistemde integre edilir ve ölçülür.
- **Kuaterniyon farkı:** Basit fark δq = q − q_ref.
- **Kontrol:** T, δx, δy. Gimbal açıları Kartezyen: δx = δe·cos φe, δy = δe·sin φe. İtki vektörü T_v = T·[(sin δ/δ)·δx; (sin δ/δ)·δy; cos δ], burada δ = √(δx² + δy²). δ → 0 limiti güvenli hesaplanmalı. Bu, küresel koordinatlardaki kutup tekilliğini (det J = T²·sin δe) ortadan kaldırır. U'daki diğer girdiler (kamera açıları) referanstan aynen geçer.
- **Doğrusal model:** `dynamics_track` (CasADi; Kartezyen gimbal ile 14 durumluk dinamik). Referans boyunca δx_{k+1} = A_k·δx_k + B_k·δu_k. Ayrıklaştırma `utils/calculate_discretization` ve `dVdt` ile aynı varyasyonel denklem yaklaşımıyla yapılır. δu ZOH (adım boyunca sabit) olduğu için B_k = B̄ + C̄.
- **Maliyet:** J = Σ_{k=0}^{N−1} (δx_kᵀ·Q·δx_k + δu_kᵀ·R·δu_k) + δx_Nᵀ·P·δx_N, P = Q.
- **Ağırlıklar:** Bryson kuralıyla q_i = 1 / (kabul edilebilir en büyük sapma)². Q ve R köşegen.

  | Büyüklük | Kabul edilebilir en büyük sapma (başlangıç) |
  |---|---|
  | m | 500 kg |
  | r (her eksen) | 1 m |
  | v (her eksen) | 0,5 m/s |
  | q (her bileşen) | 0,0175 (≈ 2° tutum hatası, \|δq\| ≈ θ/2) |
  | ω (her eksen) | 2 °/s |
  | δT | 0,1 MN |
  | δx, δy | 2° |

  Bu değerler fiziksel parametrelere göre kaba başlangıç değerleridir. Ölçekli birimlerde çalışıyorsan değerleri dönüştür.
  Sonuçlar açıkça kötüyse kaba düzeltme yapılabilir. Örnekler: salınım, sürekli kısıta dayanma, referansı izleyememe. Her değişikliği raporla. Sistematik ayarlama sonraki iş.
- **Ufuk:** Δt = 0,1 s, N = 15 (1,5 s).
  - *Uygulama ayrıntısı:* Uçuşun son 1,5 s'sinde ufuk referansın sonunu aşar. N'yi kısaltmak ya da son referansı sabit tutmak arasından birini seç ve raporla.
- **Kısıtlar:**
  - İtki bandı: T_min ≤ T_ref + δT ≤ T_max (`rl_params_fcn`'deki değerler).
  - Gimbal dairesi: (δx_ref + δx)² + (δy_ref + δy)² ≤ δmax². δmax = 10°; **referans irtifası 100 m'nin altındayken 1°**.
  - Durum kısıtı yok (v1).
  - Komut değişim hızı kısıtları (dT/dt ve gimbal açısal hızı) seçenek olarak yazılır, **varsayılan kapalı**.
- **Çözücü:** YALMIP `optimizer` + MOSEK (gimbal dairesi nedeniyle SOCP). Problem bir kez kurulur; her adımda yalnızca parametreler (δx_0, A_k, B_k, referans) güncellenir.
  - *Uygulama ayrıntısı:* Çözücü başarısız olursa δu = 0 (referans girdi) uygula ve kaydet.
- **Gerçek sistem:** `utils/dynamics.m` (15 durum, y dahil). Uygulanan girdi u(t) = u_ref(t) + δu_k olur; δu adım boyunca sabittir. Kartezyen gimbal (δx, δy), dynamics.m için küresele (δe, φe) çevrilir. İntegrasyon `run_simulation` gibi alt adımlarla RK4 ile yapılır. Ölçüm tam ve gürültüsüzdür (v1).

## 4. Bozucular ve senaryolar (Karar)
Dört senaryo:
1. Bozucu yok
2. Başlangıç konum ve hız hatası
3. Sabit yatay rüzgâr
4. İkisi birden

- Rüzgâr yalnızca gerçek sistemde etkir; planlayıcı ve izleyici rüzgârı bilmez. `dynamics.m`'ye varsayılanı 0 olan bir parametre olarak eklenir (`utils/` istisnası 2).
  - *Uygulama ayrıntısı:* dynamics.m'de aerodinamik terim varsa rüzgâr göreli hızla girer; yoksa sabit yatay bir ivme ya da kuvvet olarak eklenir. Seçimi raporla.
  - Başlangıç hata büyüklükleri ve rüzgâr şiddeti parametredir. Makul başlangıç değerleri seç ve raporla.
- **Kıyas:** Her senaryo için açık döngü, Sürüm A ve Sürüm B (periyodik ve olay tetiklemeli).
- **Ölçütler:**
  - İnişte konum hatası ve hız hatası (planın son durumuna göre)
  - y_final (STC ihlali)
  - Son kütle / harcanan yakıt
  - Komut sıçramaları: adım başına en büyük |ΔT| ve en büyük gimbal açısal hızı
  - MPC çözüm süresi (ortalama, en büyük)
  - Sürüm B'de yeniden planlama sayısı ve süreleri

## 5. Sürüm B: yeniden planlama (Karar)
- **`scp_planla(x_simdi, ilk_tahmin, params, tur_sayisi)`:** `main_rl`'deki planlama akışı bu fonksiyona taşınır (`utils/` istisnası 1). `main_rl` aynı sonucu vermeye devam etmeli. K = 15.
- **Sıcak başlangıç (`ilk_tahmin`):** Eski planın kalan kısmından üretilir.
  - X, ince referans x_ref'ten örneklenir; U, FOH ile alınır.
  - İlk düğüm ölçülen durumdur; y = 0.
- **Zaman parametrelerinin güncellenmesi** (`scp_planla` içinde):
  - t_kalan = sum(ilk_tahmin.sigma)
  - t_f ← t_kalan
  - t_scp ← t_kalan / 14
  - min_sigma ← 0,5·t_scp
  - max_sigma ← 10·t_scp

  İlk plan için bu, orijinal değerleri (21, 1.5, 0.75, 15) aynen vermeli. Bunu test et. Amaç: sabit min_sigma = 0,75 s, 14 aralıkta en az 10,5 s'lik plan dayatır ve uçuşun sonlarında yeniden planlamayı uçuşu uzatmaya zorlar.
- **SCP ayarı:** Tek aşama, uyarlamalı (Algorithm 1). Tur sınırı başta geniş (30); sonra azaltılacak.
  - Pratik durma kuralı: Gerçek maliyetteki iyileşme çok küçükse dur. *Eşik uygulama ayrıntısı.*
- **`replan_mode = 'none' | 'periodic' | 'event'`:**
  - `periodic`: 2 s'de bir.
  - `event`: Sapma ölçüsü e = √(δxᵀ·Q·δx) bir eşiği t_tut süresi boyunca aşarsa tetiklenir. İki yeniden planlama arasında en az t_bekle = 2 s olmalı. *Eşik ve t_tut başlangıç değerleri uygulama ayrıntısı; ayarlama sonra.*
- **Son 3 s'de yeniden planlama yok.**
- **Planlama süresi:** Simülasyon planlama bitene kadar bekler; gecikme modeli yok (v1). Planlama süresini yine de ölç ve kaydet.
- **Plan kabul kontrolü:** Çözücü başarılı, ν küçük ve kısıt ihlali yoksa yeni planı kabul et. Değilse eski planla devam et ve kaydet.
- Yeni plan kabul edilince referans (x_ref, u_ref) yeni plandan, ölçülen durumdan başlayarak yeniden üretilir.

## 6. Aşamalar ve kabul testleri
Her aşamada: uygula → testleri MATLAB'da çalıştır → geçince yerel commit → `mpc/RAPOR.md`'ye bölüm yaz.

### Aşama 0 — Hazırlık
- `mpc/`, `mpc/testler/`, `mpc/sonuclar/` klasörleri. `mpc/sonuclar/`'ı `.gitignore`'a ekle.
- Path kurulumu için bir yardımcı (ör. `mpc/mpc_yol.m`).
- **Test:** `sonuc_warm.mat` yüklenip `run_simulation` ile açık döngü uçurulunca bilinen sonuç elde edilir: t_f = 22.6547 s, son konum hatası ≈ 0,5 mm, son hız ≈ −5 m/s.

### Aşama 1 — Referans (`build_reference`)
- **Test:**
  - u_ref düğüm zamanlarında U düğümlerine eşit.
  - Izgara 0,1 s (son adım hariç).
  - x_ref son durumu, Aşama 0'daki açık döngü son durumuyla uyuşur.
  - x_ref düğüm zamanlarında X düğümlerine yakın (planın ν'si mertebesinde fark).

### Aşama 2 — Doğrusal model (`dynamics_track`, A_k, B_k)
- **Test:**
  - Aynı fiziksel itki vektörü için `dynamics_track` ile `dynamics.m`'nin ilk 14 bileşeni eşit (makine hassasiyeti mertebesi).
  - Doğrusallaştırma kontrolü: Küçük (δx_0, δu) için doğrusal tahmin ile doğrusal olmayan yayılım arasındaki fark ikinci mertebe. Pertürbasyon yarıya inince hata yaklaşık dörtte birine iner.
  - Gimbal ≈ 0 iken A_k ve B_k sonlu ve tam ranklı (tekillik yok).

### Aşama 3 — İzleme MPC'si, Sürüm A, bozucusuz
- **Test:**
  - Bozucu yokken kapalı döngü sonucu açık döngüye çok yakın: konum ve hız hatası açık döngü mertebesinde, δu ≈ 0.
  - Kısıtlar sağlanıyor. Çözücü hiç başarısız olmuyor.
  - Çözüm süreleri kaydediliyor.

### Aşama 4 — Bozucular, açık döngü ve Sürüm A kıyası
- `dynamics.m`'ye rüzgâr parametresi eklenir (`utils/` istisnası 2).
- **Test:**
  - Rüzgâr = 0 iken planlayıcı ve açık döngü sonuçları aynen korunur (regresyon).
  - Dört senaryo için açık döngü ve Sürüm A ölçüt tablosu ve figürleri üretilir.

### Aşama 5 — `scp_planla` düzenlemesi
- `utils/` istisnası 1.
- **Test:**
  - Regresyon: `main_rl` aynı t_f ve m_f'yi (22.6547 s, 90 368 kg) ve aynı son durumu verir.
  - İlk plan için zaman parametresi güncellemesi orijinal değerleri verir.
  - Uçuş ortasından yeniden planlama (ör. referansın t = 5 s'deki durumundan, sıcak başlangıçla) yakınsar; plan kabul kontrolünden geçer.
  - Toplam iniş süresi makul (orijinale yakın).

### Aşama 6 — Sürüm B
- **Test:**
  - `replan_mode = 'none'`, Sürüm A'yı aynen verir.
  - `periodic` ve `event` modları dört senaryoda çalışır.
  - Son 3 s kuralı ve kabul kontrolü işler.
  - Tüm modlar için ölçüt tablosu ve figürler üretilir.

## 7. Figürler ve çıktılar
- Figürler yalnızca MATLAB'da üretilir ve `mpc/sonuclar/figurler/` altına kaydedilir.
- Rapor için açık tema kullan: `theme(f,'light')` ve `exportgraphics(..., 'BackgroundColor', 'white')`. Yazı tipi en az 8 pt olmalı.
- Ölçüt tabloları `.mat` ve okunabilir metin (`.csv` veya `RAPOR.md` içinde tablo) olarak kaydedilir.

## 8. Bu çalışmanın kapsamı dışında (yapma, sonra konuşulacak)
- P'nin Riccati ile hesaplanması
- Q/R ayarlama planı
- Olay tetikleme eşiklerinin ayarlanması
- Komut hızı kısıtlarını varsayılan açmak
- Hesaplama gecikmesi modeli
- Hızlandırma (MATLAB Coder / CasADi C kodu)
- Planlayıcıda Kartezyen gimbal
- Literatür karşılaştırması
