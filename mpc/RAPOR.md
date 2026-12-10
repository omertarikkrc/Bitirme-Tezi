# Hiyerarşik MPC — çalışma raporu

Bu dosya `MPC_PLAN.md`'deki aşamaların uygulanma kaydıdır. Sayıların hepsi MATLAB çıktısından alınmıştır.
Testler `mpc/testler/` altındadır ve MATLAB'da `run(fullfile('mpc','testler','test_asamaN.m'))` ile repo kökünden tekrar çalıştırılabilir.

---

## Aşama 0 — Hazırlık

### Ne yapıldı
- `mpc/`, `mpc/testler/`, `mpc/sonuclar/` klasörleri açıldı. `.gitignore`'a `mpc/sonuclar/` eklendi.
- `CLAUDE.md` ve `MPC_PLAN.md` repoya eklendi.

### Yeni dosyalar
| Dosya | Açıklama |
|---|---|
| `mpc/mpc_yol.m` | Path kurulumu. |
| `mpc/mpc_params.m` | Ölçekli planlayıcı parametreleri (`main_rl` ile aynı sıra). |
| `mpc/mpc_plan_yukle.m` | Referans planı `utils/sonuc_warm.mat`'tan yükler. |
| `mpc/testler/test_asama0.m` | Aşama 0 kabul testi. |

### Fonksiyonlar
- **`root = mpc_yol()`** — `utils/`, `mpc/` ve `mpc/testler/`'i path'e ekler (üstte `mpc/testler`, sonra `mpc`, sonra `utils`). `mpc/sonuclar/` ve `mpc/sonuclar/figurler/`'i yoksa oluşturur. Repo kökünü döndürür.
- **`[params, params_phys] = mpc_params(with_casadi)`** — `main_rl`'deki hazırlığı tekrarlar: `rl_params_fcn` → `initialize_trajectory` → `rl_scale_params` → (istenirse `rl_dynamics`) → maliyet/kısıt fonksiyonu tutamakları. `params` ölçekli, `params_phys` fiziksel birimlerde.
- **`plan = mpc_plan_yukle()`** — `prox_results_w`'den X, U, σ'yı alır (ölçekli). `run_simulation`'a doğrudan verilebilsin diye `X_new`, `U_new`, `sigma_new` adlarını da tutar.

### Kararlar ve varsayımlar
- Varsayım: Açık döngü taban çizgisi `utils/run_simulation` ile aynen hesaplanır (tek atış, alt adımlar `N_dt = 10`, FOH). Sonuç `mpc/sonuclar/asama0_acik_dongu.mat`'a kaydedilir.
- Varsayım: Konum hatası testte < 1 mm, son hız testte [0, 0, −5] m/s'ye 0,05 m/s içinde olarak sınanır.

### Test sonuçları (`test_asama0.m`)
| Büyüklük | Değer |
|---|---|
| t_f | 22.6547 s |
| r_f | [0.000017, 0.000020, 0.000514] m |
| \|r_f − r_hedef\| | 0.5150 mm |
| v_f | [0.000179, 0.000134, −4.999982] m/s |
| m_f | 90368.18 kg |
| y_f | 8.469e-04 |

Sonuç: **geçti.**

### Açık sorular
- Yok.

---

## Aşama 1 — Referans (`build_reference`)

### Ne yapıldı
Plandan sabit 0,1 s ızgarada referans (x_ref, u_ref) üreten fonksiyon yazıldı.

### Yeni dosyalar
| Dosya | Açıklama |
|---|---|
| `mpc/build_reference.m` | İnce referansı üretir. |
| `mpc/ref_interp_u.m` | Plan düğümleri arasında FOH girdisi. |
| `mpc/ref_u_at.m` | Bir referans yapısından herhangi bir anda u_ref(t). |
| `mpc/testler/test_asama1.m` | Aşama 1 kabul testi. |

### Fonksiyonlar
- **`ref = build_reference(X, U, sigma, params, dt, x0)`**
  - Girdi: plan (ölçekli X, U, σ), `params`, ızgara adımı `dt` (varsayılan 0,1 s), başlangıç durumu `x0` (varsayılan X(:,1); Sürüm B'de ölçülen durum verilecek).
  - Adımlar:
    1. Düğüm zamanları t_k = [0, cumsum(σ)].
    2. Izgara t_j = j·dt; t_f bir dt katı değilse son adım kısa.
    3. Her ızgara adımı için içine düşen düğüm zamanları bulunur ve adım bu noktalarda parçalanır.
    4. Her parça `utils/rk4` + `utils/dxdt` ile, parçanın başı ve sonundaki FOH girdisiyle integre edilir (parça başına 10 RK4 adımı).
    5. Düğüm anına denk gelen durumlar `x_at_nodes`'a yazılır.
    6. u_ref ızgara noktalarında FOH ile hesaplanır.
  - Çıktı (`ref` yapısı): `t`, `dt`, `x` (15×N+1), `u` (5×N+1), `t_nodes`, `X_nodes`, `U_nodes`, `sigma`, `x_at_nodes`, `t_f`. Hepsi ölçekli birimlerde; zaman saniye.
- **`u = ref_interp_u(t_nodes, U, t, side)`** — t'yi düğüm aralığına kırpar, t'yi içeren aralığı bulur ve doğrusal ara değer verir. `side` yalnızca t tam bir düğümdeyken hangi aralığın seçileceğini belirler; FOH sürekli olduğu için değer aynıdır.
- **`u = ref_u_at(ref, t)`** — `ref_interp_u`'nun ref yapısı ve zaman vektörü için sarmalayıcısı.

### Kararlar ve varsayımlar
- Varsayım: MPC ve referans **ölçekli birimlerde** çalışır (planlayıcı ve `dynamics.m` ile aynı). Bryson ağırlıkları Aşama 3'te ölçekli birimlere çevrilecek.
- Varsayım: Referans integrasyonu parça başına 10 RK4 adımı (≤ 0,01 s) kullanır. Açık döngüyle farkın 1e-7 m mertebesinde olması bu çözünürlüğün yeterli olduğunu gösteriyor.
- Varsayım: STC durumu y (15.) de referansta integre edilir ama izleyiciye girmez.
- Varsayım (test 4 ölçütü): "ν mertebesinde" şu şekilde sınandı: 14 durumda max|x_ref(t_k) − X_k| / max|ν| < 20. ν burada çoklu atış kusurudur (`integrate_multiple`); tek atış kusurları biriktirdiği için oran 1'den büyük olur.

### Test sonuçları (`test_asama1.m`)
| Kontrol | Sonuç |
|---|---|
| Izgara | N = 227 adım; max \|dt − 0,1\| = 2.137e-15 s; son adım 0.0547 s |
| 1) max \|u_ref(t_k) − U_k\| | 3.469e-18 (ölçekli) |
| 3) x_ref(son) − açık döngü | \|dr\| = 1.581e-07 m, \|dv\| = 8.792e-08 m/s, \|dm\| = 1.554e-10 kg, \|dq\| = 1.368e-09, \|dω\| = 2.784e-10 rad/s |
| 3) x_ref(son) | r = [0.000017, 0.000020, 0.000514] m, v = [0.000179, 0.000134, −4.999982] m/s, m = 90368.18 kg |
| 4) max \|x_ref(t_k) − X_k\| (ölçekli, 15 durum) | 3.837e-05 (y'de); 14 durumda en büyüğü 3.395e-06 (q₃) |
| 4) fiziksel | max \|dr\| = 5.198e-04 m, max \|dv\| = 2.245e-04 m/s, max \|dm\| = 1.412e-03 kg |
| 4) plan kusurları | max \|ν\| = 3.238e-07, Σ\|ν\| = 5.327e-06; oran = 10.48 |
| Hesap süresi | 0.32 s |

Sonuç: **geçti.**

### Açık sorular
- Test 4'teki "ν mertebesinde" ölçütü (oran < 20) uygun mu?

---

## Aşama 2 — Doğrusal model (`dynamics_track`, A_k, B_k)

### Ne yapıldı
Kartezyen gimbal açılı 14 durumluk dinamik, CasADi Jacobian'ları, referans boyunca ayrık LTV modeli ve gerçek sistemi bir adım ilerleten simülatör adımı yazıldı.

### Yeni dosyalar
| Dosya | Açıklama |
|---|---|
| `mpc/dynamics_track.m` | 14 durumluk dinamik, girdi [T; δx; δy]. |
| `mpc/gimbal_sph2cart.m`, `mpc/gimbal_cart2sph.m` | Planlayıcı girdisi (T, δe, φe, δb, φb) ↔ izleyici girdisi (T, δx, δy). |
| `mpc/track_model.m` | CasADi f, A = ∂f/∂x, B = ∂f/∂u fonksiyonları. |
| `mpc/track_discretize.m` | Referans boyunca A_k, B_k. |
| `mpc/plant_step.m` | Gerçek sistemi (`dynamics.m`, 15 durum) bir MPC adımı ilerletir. |
| `mpc/testler/test_asama2.m` | Aşama 2 kabul testi. |

### Fonksiyonlar
- **`f = dynamics_track(x, u, params)`**
  - Girdi: x (14×1), u = [T; δx; δy]. Çıktı: ẋ (14×1).
  - `dynamics.m`'nin f(1:14) kısmının aynısıdır; yalnızca itki vektörü T·[(sin δ/δ)·δx; (sin δ/δ)·δy; cos δ] olarak yazılır.
  - sin δ/δ ve cos δ, δ² = δx² + δy² cinsinden δ¹² terimine kadar kuvvet serisiyle hesaplanır. Karekök olmadığı için δ = 0'da fonksiyon ve tüm türevleri tam ve sonludur. 10°'de kesme hatası < 1e-18, 30°'de < 1e-13.
  - Hem double hem `casadi.SX` ile çalışır.
- **`uc = gimbal_sph2cart(u)`** — δx = δe·cos φe, δy = δe·sin φe.
- **`u = gimbal_cart2sph(uc, u_cam)`** — δe = √(δx² + δy²) ≥ 0, φe = atan2(δy, δx); kamera açıları aynen geçer. `dynamics.m`'deki itki vektörü (δe, φe) ve (−δe, φe+π) için aynıdır; gimbal STC cezası da ±δe'de simetriktir. Bu yüzden işaret seçimi fiziği değiştirmez.
- **`model = track_model(params)`** — `dynamics_track`'i CasADi SX ile sembolik kurar; `f_func`, `A_func` (14×14), `B_func` (14×3) üretir.
- **`lin = track_discretize(ref, model, j_list)`**
  - Her referans adımı j için [t_j, t_{j+1}] üzerinde, `dVdt` ile aynı varyasyonel denklemleri integre eder:
    - ẋ = f(x, u_ref(t)),
    - Φ̇ = A(t)·Φ, Φ(t_j) = I,
    - Ġ = A(t)·G + B(t), G(t_j) = 0.
  - δu adım boyunca sabit (ZOH) olduğu için G = B̄ + C̄ birleşik halidir. A_k = Φ(t_{j+1}), B_k = G(t_{j+1}).
  - x_ref(t_j)'den başlar. u_ref(t), planlayıcının FOH girdisinin her RK4 ara noktasında Kartezyene çevrilmiş halidir. Düğüm zamanında adım bölünür; parça başına 5 RK4 adımı kullanılır.
  - Çıktı: `lin.A` (14×14×N), `lin.B` (14×3×N), `lin.x_end` (kontrol için adım sonu durumu).
  - Referanstan gelen sabit terim yoktur: x_ref(t_{j+1}) zaten x_ref(t_j)'nin u_ref ile akışıdır.
- **`x = plant_step(x, ta, tb, ref, du, params)`**
  - Gerçek sistemi [ta, tb] boyunca RK4 ile ilerletir (parça başına 10 adım, düğümde bölünür).
  - Uygulanan girdi: u(t) = u_ref(t) + δu, Kartezyen koordinatta. Sonuç `gimbal_cart2sph` ile `dynamics.m` girdisine çevrilir; kamera açıları u_ref'ten gelir.
  - δu = 0 iken girdi doğrudan u_ref(t) olur, yani referans uçuşu aynen tekrarlanır.

### Kararlar ve varsayımlar
- Varsayım: sin δ/δ ve cos δ için `if_else` yerine kuvvet serisi seçildi. `if_else`'te CasADi iki dalı da hesaplar; √δ²'nin δ = 0'daki türevi sonsuz olduğu için Jacobian'da NaN çıkabilirdi.
- Varsayım (test 1 ölçütü): Bileşen başına bağıl hata < 1e-13. v̇'de itki/m ile g neredeyse sadeleştiği için paydaya |g| eklendi. İlk denemede payda yalnızca |f_i|'ydi ve v̇_z'de 2.0e-13 çıktı; bu sayısal sadeleşmeden kaynaklanıyor, modelleme farkı değil.
- Varsayım (test 2): Pertürbasyon yönleri rastgele (rng(1)) ve Bryson toleranslarına göre normalize edildi (‖δx/tol‖ = ‖δu/tol‖ = 1). ε = 1, 1/2, 1/4, 1/8 ile ölçeklendi. Doğrusal olmayan fark `plant_step` ile hesaplandı; δ = 0 nominal yayılımı çıkarıldığı için integrasyon hatası ölçüme girmiyor.
- Test 3'te gimbal sıfırı yapay olarak kuruldu: plan girdilerinde δe = 0 yapıldı.

### Test sonuçları (`test_asama2.m`)
**1) `dynamics_track` ↔ `dynamics.m`** (2000 örnek; |δe| ≤ 10°, 20'si tam 0, 20'si ~1e-9 rad):
en büyük bağıl hata, double: 2.111e-14; CasADi: 2.111e-14.

**2) Doğrusallaştırma mertebesi** (ağırlıklı hata ‖(Δx_nl − Δx_lin)/tol‖):

| j | t [s] | ε = 1 | 1/2 | 1/4 | 1/8 | oranlar |
|---|---|---|---|---|---|---|
| 1 | 0.000 | 1.199e-02 | 3.003e-03 | 7.515e-04 | 1.880e-04 | 3.99 4.00 4.00 |
| 40 | 3.900 | 6.059e-03 | 1.521e-03 | 3.809e-04 | 9.532e-05 | 3.98 3.99 4.00 |
| 80 | 7.900 | 1.214e-02 | 3.037e-03 | 7.596e-04 | 1.899e-04 | 4.00 4.00 4.00 |
| 120 | 11.900 | 1.109e-02 | 2.777e-03 | 6.948e-04 | 1.738e-04 | 3.99 4.00 4.00 |
| 160 | 15.900 | 1.420e-02 | 3.551e-03 | 8.879e-04 | 2.220e-04 | 4.00 4.00 4.00 |
| 200 | 19.900 | 9.897e-03 | 2.469e-03 | 6.166e-04 | 1.541e-04 | 4.01 4.00 4.00 |
| 227 | 22.600 | 3.197e-03 | 8.055e-04 | 2.021e-04 | 5.063e-05 | 3.97 3.98 3.99 |

Oranlar 3.97–4.01 aralığında, yani hata ikinci mertebe. Modelin adım sonu durumu ile x_ref(t_{j+1}) farkı en fazla 1.123e-08 (tolerans birimiyle). `track_discretize` adım başına 0.011 s sürüyor.

**3) Gimbal = 0'da** (tolerans birimine ölçekli B):

| j | rank A | rank B | cond A | σ_min(B) | planlayıcı B'nin rankı (T, δe, φe) |
|---|---|---|---|---|---|
| 1 | 14 | 3 | 1.50e+00 | 2.00e-01 | 2 |
| 40 | 14 | 3 | 1.33e+00 | 2.07e-01 | 2 |
| 80 | 14 | 3 | 1.21e+00 | 2.10e-01 | 2 |
| 120 | 14 | 3 | 1.18e+00 | 2.13e-01 | 2 |
| 160 | 14 | 3 | 1.16e+00 | 2.16e-01 | 2 |
| 200 | 14 | 3 | 1.14e+00 | 2.19e-01 | 2 |
| 227 | 14 | 3 | 1.06e+00 | 1.21e-01 | 2 |

Hepsi sonlu ve tam ranklı. Karşılaştırma için: planlayıcının küresel girdi Jacobian'ı (T, δe, φe sütunları) δe = 0'da rank 2'ye düşüyor (φe sütunu sıfır). Kartezyen gimbal'in giderdiği tekillik bu.

Referans plandaki gimbal: min |δe| = 1.282e-02°, **max = 10.000°**. Plan bazı anlarda gimbal sınırına (10°) dayanıyor; Aşama 3'te izleyicinin bu anlarda düzeltme payı yok.

Sonuç: **geçti.**

### Açık sorular
- Referans plan bazı anlarda gimbal sınırında (10°). Bu anlarda izleyici gimbal düzeltmesi yapamaz, yalnızca dışa doğru sınırlıdır. Kabul edilebilir mi?

---

## Aşama 3 — İzleme MPC'si, Sürüm A, bozucusuz

### Ne yapıldı
YALMIP `optimizer` + MOSEK ile bir kez kurulan doğrusal zamanla değişen izleme MPC'si, kapalı/açık döngü simülasyonu ve iniş ölçütleri yazıldı.

### Yeni dosyalar
| Dosya | Açıklama |
|---|---|
| `mpc/mpc_ayarlar.m` | MPC ayarları: Bryson toleransları, N, Δt, kısıt değerleri, hız kısıtı seçeneği. |
| `mpc/mpc_kur.m` | `optimizer` nesnesini bir kez kurar. |
| `mpc/mpc_adim.m` | Bir adımın parametrelerini doldurur, çözer, δu döndürür. |
| `mpc/mpc_simule.m` | Açık döngü (`'open'`) veya MPC (`'mpc'`) ile tüm uçuş. |
| `mpc/mpc_olcutler.m` | İniş ölçütleri. |
| `mpc/testler/test_asama3.m` | Aşama 3 kabul testi; figür `mpc/sonuclar/figurler/asama3_bozucusuz.png`. |

### Fonksiyonlar
- **`opts = mpc_ayarlar(params)`**
  - Bryson toleransları ölçekli birimlerde: m 500 kg, r 1 m, v 0,5 m/s, q 0,0175, ω 2°/s, T 0,1 MN, δx/δy 2°.
  - Δt = 0,1 s, N = 15.
  - Kısıtlar: T_min = `T_min_aft` (0,88 MN), T_max = `T_max` (6,6 MN). Bunlar `rl_cons_fcn`'deki sert sınırlardır. δmax = 10°; referans irtifası < 100 m iken 1°.
  - Hız kısıtları (`rate_limits`) varsayılan kapalı. Açılırsa değerler 1 MN/s ve 10°/s.
  - `mosek_tol` boş (MOSEK varsayılanı).
- **`ctrl = mpc_kur(opts)`**
  - Değişkenler toleranslara bölünür: z_x = δx/tol_x, z_u = δu/tol_u. Böylece maliyet Σ‖z_x,k‖² + ‖z_u,k‖² + ‖z_x,N‖² olur (Q = diag(tol_x)⁻², R = diag(tol_u)⁻², P = Q). Q'nun köşegeni 1e2…1e6 arasında değiştiği için bu ölçekleme MOSEK'in koşullanmasını iyileştirir.
  - Kısıtlar:
    - z_x,0 = z0,
    - z_x,k+1 = Ã_k·z_x,k + B̃_k·z_u,k,
    - lbT_k ≤ z_u1,k ≤ ubT_k,
    - ‖gref_k + z_u(2:3),k‖ ≤ rmax_k (SOC).
  - Parametreler: z0, Ã_k = D_x⁻¹A_kD_x, B̃_k = D_x⁻¹B_kD_u, itki sınırları, referans gimbal ve daire yarıçapı (hepsi normalize).
  - Hız kısıtları açıksa önceki uygulanan girdi ve referans girdi de parametre olur.
- **`[du, info, zu] = mpc_adim(ctrl, dx0, j, ref, lin, u_prev)`**
  - j adımından itibaren N adımın parametrelerini `lin` ve `ref`'ten doldurur ve `optimizer`'ı çağırır.
  - Kısıt yarıçapı, referans irtifası ref.x(4, j+k) < 100 m ise 1°.
  - Ufuk sonu: kalan referans adımı n_real < N ise fazlalık adımlarda A = 0, B = 0 konur. Böylece fazlalık durumlar sıfır olur ve, P = Q olduğu için, n_real'deki aşama maliyeti kısaltılmış ufkun uç maliyetine tam eşittir.
  - Hata kodu ≠ 0 ise δu = 0 döner ve `info.ok = false` olur.
- **`sim = mpc_simule(ref, params_real, x0, mode, ctrl, lin)`**
  - Her referans adımında:
    1. Ölçüm δx = x(1:14) − x_ref(t_j) (tam, gürültüsüz).
    2. `'mpc'` modunda `mpc_adim` çağrılır.
    3. Gerçek sistem `plant_step` ile δu sabit tutularak ilerletilir.
  - Kaydedilenler: durumlar, δu, uygulanan Kartezyen girdi (adım başında), çözüm süreleri, başarısızlıklar.
- **`M = mpc_olcutler(sim, x_target, params)`**
  - Planın son durumuna göre: konum ve hız hatası normları, y_f, son kütle, harcanan yakıt.
  - Komut sıçramaları: en büyük |ΔT| ve en büyük ‖Δ(δx, δy)‖/Δt.
  - Çözüm süresi (ortalama, en büyük) ve başarısızlık sayısı.

### Kararlar ve varsayımlar
- **Ufuk sonu (uygulama ayrıntısı): N kısaltıldı.** Sabit boyutlu `optimizer` problemi, yukarıdaki A = 0, B = 0 dolgusuyla kısaltılmış ufkun tam eşdeğerine çevrildi. "Son referansı sabit tutmak" seçilmedi: sabit referans fiziksel olarak uçuşun yere çakılmadan devam etmesi anlamına gelirdi ve doğrusal modeli tanımsız bir bölgeye uzatırdı.
- **Çözücü başarısız olursa** δu = 0 uygulanır ve kaydedilir (`sim.ok`, `sim.errorcode`).
- Varsayım: Gimbal dairesi ve itki bandı yalnızca MPC ızgara noktalarında kısıtlanır. Adım içinde u_ref(t) değiştiği için uygulanan girdi adım ortasında daireyi çok az aşabilir; bu v1'de izlenmedi.
- Varsayım: 1°/10° geçişi referans irtifasına (h_ref < 100 m) göre yapılır, gerçek irtifaya göre değil.
- **Test 0 ölçütü değişti.** İlk denemede `optimizer` ile doğrudan `optimize` çözümünün δu'larını karşılaştırdım (< 1e-5 tolerans birimi). Fark 1.037e-04 çıktı. MOSEK toleranslarını 1e-12'ye sıkınca da 9.5e-05'te kaldı. İki çözümün maliyetleri 1e-8 bağıl farkla aynı (`optimizer` biraz daha iyi), ve dinamik kısıt kalıntısı 2.4e-10. Yani maliyet bazı yönlerde neredeyse düz, fark oradan geliyor. Ölçüt **amaç değerinin bağıl farkı < 1e-6** olarak değiştirildi. Bu deneme için `mpc_kur`'a isteğe bağlı `opts.mosek_tol` eklendi (varsayılan boş).
- Varsayım (test 1 ölçütü): "Açık döngü mertebesinde" = son konum hatası < 5 mm ve hız hatası < 5 mm/s. "δu ≈ 0" = 100 m üstünde max|δu|/tol < 1e-3. 100 m altında gimbal düzeltmesi, referansın 1° sınırını aşan kısmı kadar olabilir.
- Test betiğindeki bir hata düzeltildi: 100 m altındaki referans gimbal aşımı ilk koşuda T satırı da normun içine girdiği için yanlış hesaplanmıştı (1.389°). Düzeltilince 0.0637° çıktı.

### Test sonuçları (`test_asama3.m`)
Ayrıklaştırma (227 adım) 1.73 s, `optimizer` kurulumu 0.67 s.

**0)** j = 60, rastgele δx_0: J_optimizer = 187.7042164882, J_doğrudan = 187.7042183749, bağıl fark 1.005e-08; δu farkı 1.037e-04 (tol birimi).

**Bozucusuz uçuş:**

| | e_pos [m] | e_vel [m/s] | y_f | m_f [kg] | max\|ΔT\| [MN] | max gimbal hızı [°/s] | çözüm ort. [s] | çözüm maks. [s] |
|---|---|---|---|---|---|---|---|---|
| Açık döngü | 5.1489e-04 | 2.2446e-04 | 8.470e-04 | 90368.18 | 0.0773 | 19.059 | — | — |
| MPC (Sürüm A) | 5.8850e-04 | 6.5412e-04 | 8.204e-04 | 90368.18 | 0.0773 | 19.059 | 0.0165 | 0.0250 |

**1)**
- 100 m üstünde max|δu|/tol: T 1.228e-04, δx 2.122e-05, δy 9.830e-05.
- 100 m altında max|δu|/tol: T 1.804e-04, δx 3.052e-02, δy 9.092e-03.
- Referans gimbal 100 m altında 3 ızgara noktasında 1°'yi en fazla 0.0637° aşıyor. İzleyicinin oradaki gimbal düzeltmesi bu aşımı karşılıyor.
- Uçuş boyunca max|x_cl − x_ref|: konum 2.740e-04 m, hız 9.233e-04 m/s.

**2)** İtki bandı ihlali 0, gimbal dairesi ihlali 0 (ızgara noktalarında). Çözücü başarısızlığı 0.

**3)** 227 adımın hepsinde çözüm süresi kaydedildi: ortalama 0.0165 s, en büyük 0.0250 s.

Max|ΔT| ve gimbal hızı iki satırda aynı: bunlar referansın kendi komut değişimleri, MPC düzeltmeleri bunlara göre çok küçük.

Sonuç: **geçti.**

### Açık sorular
- Planlayıcı 100 m altında gimbal'i yumuşak (STC) sınırlıyor ve referans 1°'yi 0.064°'ye kadar aşıyor. İzleyici bunu sert kısıtla kırpıyor; bu yüzden bozucu yokken de küçük bir sapma oluşuyor (hız hatası 0.22 → 0.65 mm/s). Böyle kalabilir mi, yoksa izleyicide 1° yerine örneğin 1,1° mü kullanılmalı?
- 1°/10° geçişi referans irtifasına göre yapılıyor. Gerçek irtifaya göre yapılmalı mı?

---

## Aşama 4 — Bozucular, açık döngü ve Sürüm A kıyası

### Ne yapıldı
- **`utils/dynamics.m` değişti (onaylı istisna 2).** Rüzgâr parametresi `params.wind_I` (yer çerçevesi, ölçekli, 3×1) eklendi. Alan yoksa rüzgâr 0 kabul edilir; planlayıcı ve izleyici bu alanı hiç kurmaz. Değişiklik 8 satırlık:
  ```matlab
  if isfield(params, 'wind_I')
      v_rel = v_I - params.wind_I;
  else
      v_rel = v_I;
  end
  v_norm = (v_rel(1)^2+v_rel(2)^2+v_rel(3)^2+1e-8)^0.5;
  A_B    = -0.5*params.rho_air*v_norm*params.S_area*params.C_aero*CBI*v_rel;
  ```
- Dört senaryo için açık döngü ve Sürüm A çalıştırıldı; ölçüt tablosu ve figürler üretildi.

### Yeni / değişen dosyalar
| Dosya | Açıklama |
|---|---|
| `utils/dynamics.m` | Rüzgâr (göreli hızla aerodinamik). |
| `mpc/senaryolar.m` | Dört senaryonun tanımı. |
| `mpc/olcut_tablosu.m` | Ölçütleri MATLAB `table`'ına dizer. |
| `mpc/testler/regresyon_planlayici.m` | Tam planlayıcı regresyonu (85 + 15 tur, `main_rl` akışı, çizimsiz). |
| `mpc/testler/test_asama4.m` | Aşama 4 testi, tablo (`asama4_olcutler.csv`) ve figürler. |

### Fonksiyonlar
- **`S = senaryolar(params, dr0, dv0, wind)`** — Dört senaryo: 1 bozucu yok, 2 başlangıç hatası, 3 rüzgâr, 4 ikisi. Her biri için başlangıç durum hatası `dx0` (15×1, ölçekli) ve gerçek sistemin parametreleri `params_real` (`wind_I` ile) döner. Varsayılan büyüklükler aşağıda.
- **`T = olcut_tablosu(rows)`** — Senaryo, yöntem ve `mpc_olcutler` çıktılarını tabloya dizer. Sürüm B için yeniden planlama sütunları da var.
- **`regresyon_planlayici.m`** (betik) — `main_rl`'deki planlama çağrılarını aynen yapar, sonucu `sonuc_warm.mat` ile karşılaştırır ve açık döngü son durumunu yazar.

### Kararlar ve varsayımlar
- **Rüzgâr modeli (uygulama ayrıntısı):** `dynamics.m`'de aerodinamik terim olduğu için rüzgâr göreli hızla girer: v_rel = v_I − w_I. Aerodinamik kuvvet ve torku (r_cp kolu) etkiler. STC kısıtları yere göre hızı kullanmaya devam eder.
- **Bozucu büyüklükleri (başlangıç değerleri):** Δr₀ = [10, −10, 5] m, Δv₀ = [1, −1, −1] m/s, sabit rüzgâr w = [10, 0, 0] m/s.
- Simülasyon referansın bitiş zamanı t_f'de durur ve ölçütler o andaki duruma göre hesaplanır. Araç daha önce yere değse bile simülasyon durmaz (aşağıdaki açık soruya bakın).
- **Kaba ağırlık denemeleri (sonuç: başlangıç ağırlıkları korundu).** Rüzgâr senaryosunda MPC-A referansı izleyemiyor (aşağıda). Plan buna kaba düzeltme izni veriyor. Senaryo 2 ve 3'te tolerans çarpanlarıyla şu denemeler yapıldı:

  | Deneme | Senaryo 2: e_pos [m] / e_vel [m/s] / y_f | Senaryo 3: e_pos / e_vel / y_f | Başarısızlık (2/3) |
  |---|---|---|---|
  | başlangıç (Bryson) | 6.734 / 0.252 / 0.202 | 86.526 / 11.340 / 67.235 | 0/0 |
  | q tol ×5, ω tol ×2,5 | 483.697 / 131.475 / 23840.507 | 1440.901 / 123.538 / 1551323.544 | 9/47 |
  | q tol ×10, ω tol ×5 | 1052.784 / 89.681 / 7563831.637 | 544.997 / 72.835 / 1735799.563 | 13/1 |
  | q ×5, ω ×2,5, v ×2 | 616.086 / 126.008 / 90411.460 | 796.707 / 73.817 / 1678803.311 | 9/4 |
  | q ×5, ω ×2,5, r ×10 | 18.974 / 0.059 / 1.357 | 114.849 / 9.576 / 366.497 | 0/0 |
  | q ×0,5, ω ×0,5 | 2.939 / 0.218 / 0.182 | 83.130 / 5.436 / 79.488 | 0/0 |
  | r ×0,3 | 208.057 / 112.231 / 2476.947 | 448.625 / 64.478 / 103537.704 | 1/37 |
  | v ×0,3 | 16.828 / 0.093 / 0.888 | 55.148 / 7.916 / 27.022 | 0/0 |

  Tutum ağırlığını gevşetmek ya da konum ağırlığını çok artırmak kapalı döngüyü ıraksatıyor: doğrusal model geçerli bölgeden çıkıyor ve çözücü başarısız oluyor. Hiçbir deneme rüzgâr senaryosunu kabul edilir bir hataya indirmedi. Bazıları bir senaryoyu iyileştirip diğerini kötüleştirdi. Sistematik ayar kapsam dışı olduğu için Bryson başlangıç değerleri korundu.

### Test sonuçları
**Regresyon (`regresyon_planlayici.m`, rüzgâr alanı yok):**
- Planlayıcı 91.5 s'de koştu.
- t_f: yeni 22.654710 s, kayıtlı 22.654710 s. m_f: yeni 90368.1811 kg, kayıtlı 90368.1811 kg.
- max\|ΔX\| = 0, max\|ΔU\| = 0, max\|Δσ\| = 0, yani birebir aynı.
- Açık döngü sonu: r = [0.000017, 0.000020, 0.000514] m, v = [0.000179, 0.000134, −4.999982] m/s.

Ek kontrol: 1000 rastgele (x, u) için yeni `dynamics` ile eski sürüm arasındaki fark, alan yokken de `wind_I = 0` iken de tam 0. CasADi A Jacobian'ı farkı da 0.

**`test_asama4.m`:**
- 1) `wind_I = 0` ile alan yokken: `run_simulation` farkı 0, `mpc_simule` (açık) farkı 0. `run_simulation`: t_f = 22.6547 s, |r_f| = 0.5150 mm, v_f(3) = −4.999982 m/s.
- 2) Ölçüt tablosu (`mpc/sonuclar/asama4_olcutler.csv`):

| Senaryo | Yöntem | e_pos [m] | e_vel [m/s] | y_f | m_f [kg] | yakıt [kg] | max\|ΔT\| [MN] | gimbal hızı [°/s] | çözüm ort./maks. [s] | başarısız |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 bozucu yok | açık döngü | 0.00051489 | 0.00022446 | 0.000847 | 90368 | 9631.8 | 0.077333 | 19.059 | — | 0 |
| 1 bozucu yok | MPC A | 0.0005885 | 0.00065412 | 0.00082038 | 90368 | 9631.8 | 0.077334 | 19.059 | 0.014498 / 0.024502 | 0 |
| 2 başlangıç hatası | açık döngü | 40.784 | 10.334 | 48.242 | 90368 | 9631.8 | 0.077333 | 19.059 | — | 0 |
| 2 başlangıç hatası | MPC A | 6.7339 | 0.25192 | 0.20233 | 90397 | 9603.1 | 0.08772 | 36.766 | 0.013937 / 0.022046 | 0 |
| 3 rüzgâr | açık döngü | 251.82 | 29.953 | 12888 | 90368 | 9631.8 | 0.077333 | 19.059 | — | 0 |
| 3 rüzgâr | MPC A | 86.526 | 11.34 | 67.235 | 90327 | 9673.1 | 0.11725 | 21.283 | 0.017557 / 0.043788 | 0 |
| 4 ikisi | açık döngü | 254.45 | 24.078 | 11172 | 90368 | 9631.8 | 0.077333 | 19.059 | — | 0 |
| 4 ikisi | MPC A | 91.635 | 12.021 | 79.942 | 90351 | 9648.9 | 0.12257 | 32.347 | 0.018223 / 0.058193 | 0 |

- Figürler (`mpc/sonuclar/figurler/`):
  - `asama4_konum_hatasi.png`: |r − r_ref| zamana göre.
  - `asama4_mpc_duzeltmeleri.png`: δT ve |δ gimbal|.
  - `asama4_yorunge_xz.png`: x–h düzleminde yörüngeler.

**Gözlemler:**
- Başlangıç hatasında MPC-A, açık döngüye göre konum hatasını 40.8 m'den 6.7 m'ye, hız hatasını 10.3'ten 0.25 m/s'ye, y_f'yi 48'den 0.20'ye indiriyor.
- Rüzgârda MPC-A hatayı azaltıyor (252 → 87 m) ama referansı izleyemiyor: sapma uçuş boyunca sürekli büyüyor. Senaryo 3'te bakılan nedenler:
  - Referans itki 6–14 s arasında alt sınırda (0,88 MN). Adımların %29'unda itki, %16'sında gimbal sınırda.
  - Sapma, kısıtlar sınırda değilken de büyüyor. Sabit, modellenmemiş bir kuvvete karşı izleyicinin integral etkisi yok. Yanal düzeltme gövde eğimi gerektiriyor ve 1,5 s ufukta bu pahalı görünüyor.
  - Bu durum Sürüm B'nin (yeniden planlama) gerekçesi.
- Açık döngü rüzgâr senaryolarında araç t_f'de yerin altında (h ≈ −150 m, `asama4_yorunge_xz.png`). Yani daha önce yere çarpmış.

Sonuç: **geçti** (regresyon birebir; tablo ve figürler üretildi).

### Açık sorular
- 10 m/s rüzgâr bu araç için güçlü bir bozucu: başlangıçta yatay gövde ve büyük kesit alanı (S = 545 m²) var. Rüzgâr şiddeti tezde böyle mi kalsın, yoksa daha küçük bir değer (ör. 5 m/s) de eklensin mi?
- Simülasyon t_f'de bitiyor ve araç daha önce yere değse bile ölçütler t_f'deki duruma göre hesaplanıyor. Yere temas anında durma (h ≤ 0) ölçütü eklensin mi?
- Sürüm A'da sabit bozucuya karşı integral etkisi (ör. bozucu kestirimi) yok. Bu, kapsam dışı sonraki iş olarak mı kalsın?

---

## Aşama 5 — `scp_planla` düzenlemesi

### Ne yapıldı
- **`utils/scp_planla.m` eklendi, `utils/main_rl.m` değişti (onaylı istisna 1).** `main_rl`'deki iki `prox_linear` çağrısı (85 tur sabit ağırlık + 15 tur uyarlamalı sıcak başlangıç) `scp_planla`'ya taşındı. `main_rl` artık şunu çağırıyor:
  ```matlab
  ilk_tahmin.X = params.X_last; ilk_tahmin.U = params.U_last; ilk_tahmin.sigma = params.sigma_last;
  [prox_results_w, plan_info] = scp_planla(params.x_init, ilk_tahmin, params, [85 15]);
  prox_results = plan_info.ilk_asama;
  fprintf('%s', plan_info.log);
  ```
  Özet çıktıları, simülasyon ve çizim aynen kaldı.
- Yeniden planlama için sıcak başlangıç üretici ve plan kabul kontrolü yazıldı.

### Yeni / değişen dosyalar
| Dosya | Açıklama |
|---|---|
| `utils/scp_planla.m` | Planlama akışı (yeni). |
| `utils/main_rl.m` | Planlama bloğu `scp_planla` çağrısıyla değiştirildi. |
| `mpc/sicak_baslangic.m` | Eski planın kalanından ilk tahmin. |
| `mpc/plan_kabul.m` | Plan kabul kontrolü. |
| `mpc/testler/main_rl_calistir.m` | `main_rl`'i ayrı çalışma alanında koşturur (`main_rl` `clear` ile başlıyor). |
| `mpc/testler/test_asama5.m` | Aşama 5 kabul testi. |
| `mpc/testler/regresyon_planlayici.m` | `use_scp_planla = true` dalı `scp_planla`'yı çağıracak şekilde düzeltildi. |

### Fonksiyonlar
- **`[plan, info] = scp_planla(x_simdi, ilk_tahmin, params, tur_sayisi)`**
  1. Zaman parametrelerini ilk tahminden **bir kez** günceller: t_kalan = Σσ, t_f = t_kalan, t_scp = t_kalan/14, min_sigma = 0,5·t_scp, max_sigma = 10·t_scp.
  2. `x_init = x_simdi` (y = 0) yapar; ilk tahmini `X_last`, `U_last`, `sigma_last`'a koyar; ilk düğüme ölçülen durumu yazar.
  3. `tur_sayisi = [85 15]` verilirse `main_rl`'in iki aşamalı akışını `prox_linear` ile aynen çalıştırır. İkinci aşama, `main_rl`'deki `params_w = params` gibi aynı zaman parametrelerini devralır.
  4. `tur_sayisi` skaler verilirse tek aşamalı uyarlamalı SCP çalışır (Algorithm 1). `prox_linear` `ite = 1` ile tur tur çağrılır; son plan ve güven bölgesi ağırlığı (`W_TR(end)` → `w_ptr`) sonraki çağrıya aktarılır. Kabul/ret/`!!!` durumlarında bu, `prox_linear`'ın kendi döngüsüyle aynı ilerlemeyi verir; tek fark dışarıdan durabilmek. Durma nedenleri:
     - `alg1`: Algorithm 1 yakınsadı (beklenen iyileşme < `ptr_term` veya w_tr ≥ 1e6),
     - `dJ`: kabul edilen turda |gerçek maliyet iyileşmesi| < `scp_dJ_rel` · gerçek maliyet (varsayılan 1e-3),
     - `stall`: arka arkaya `scp_n_stall` (3) tur `!!!` (beklenen iyileşme negatif),
     - `max`: tur sınırı.
  5. `prox_linear`'ın ekrana yazdıkları `evalc` ile yakalanıp `info.log`'a konur. `info.cozucu_uyari`, `solve_convex_problem`'in "Problem status" uyarılarının sayısıdır.
  - Çıktılar: `plan` (son `prox_linear` kaydı: X_new, U_new, sigma_new, …); `info` (`.params`, `.t_plan`, `.converged`, `.durma`, `.n_tur`, `.ilk_asama`, `.cozucu_uyari`, `.log`).
- **`ilk_tahmin = sicak_baslangic(ref, t_simdi, x_simdi, K, params)`**
  1. Düğüm zamanları eski planı izler: [t_simdi, eski düğümler > t_simdi].
  2. İlk (kısmi) aralık yeni min_sigma'dan kısaysa sonraki eski düğüm atılır.
  3. K düğüme ulaşana kadar en uzun aralık ortadan bölünür. FOH eski aralık içinde doğrusal olduğu için bölme u(t)'yi değiştirmez.
  4. X: eski plan x_ref ızgarasından düğüm anına `plant_step` (δu = 0) ile tam integre edilir. U: eski planın FOH'u.
  5. İlk düğüm ölçülen durumdur; y sıfırdan başlayacak şekilde kaydırılır.
- **`[ok, rap] = plan_kabul(plan, info, tol)`** — Kabul koşulları:
  - sayılar sonlu,
  - çözücü uyarısı yok,
  - çoklu atış kusuru max|X − integrate_multiple| < `tol.nu` (varsayılan 1e-5, ölçekli),
  - `rl_cons_fcn` kısıtlarının hiçbiri `tol.cons`'tan (1e-6) fazla ihlal edilmiyor (σ sınırları, başlangıç ve bitiş koşulları, CTCS, kuru kütle, itki, gimbal, kamera açısı).

### Kararlar ve varsayımlar
- **Sıcak başlangıçta düğüm zamanları (uygulama ayrıntısı).** İlk denemede yeni düğümler kalan süreye eşit aralıklı yerleştirildi ve X, x_ref'ten doğrusal ara değerle alındı. Bu ilk tahminin çoklu atış kusurları büyük çıktı: q'da 3.7e-2'ye, ω'da 0.11'e kadar (ölçekli). Sebep: eski plan gimbal'i düğümler arasında ±10° salınıyor ve farklı anlarda örneklenince FOH girdisi değişiyor. SCP bu tahminden 10 turda w_tr ≥ 1e6 ile durdu ve plan **reddedildi** (max|ν| = 6.263e-04; çoğu y'de ve v_x'te). Düğüm zamanları eski plana hizalanınca ilk tahminin kusuru 1.609e-05'e indi (y'de; diğer durumlarda ≤ 2e-8).
- **Pratik durma eşiği (uygulama ayrıntısı).** Hizalı sıcak başlangıçla ilk denemede yalnızca w_tr ≥ 1e6 ve mutlak `dJ_tol = 1e-3` vardı. SCP yerel optimumda `!!!` döngüsüne girdi (w_tr 1e11'e kadar ikiye katlandı) ve 30 turun hepsini kullandı (31.2 s). Plan yine de kabul edildi: max|ν| = 3.934e-06, toplam süre 22.5994 s. Bunun üzerine iki kural eklendi: göreli iyileşme eşiği 1e-3 (maliyet ≈ 150'nin çoğu süre terimi, yani %0,1 ≈ 0,02 s) ve 3 tur üst üste `!!!`.
- Yeni planın t_f'si (ve dolayısıyla süre maliyeti ağırlığı ve σ sınırları) plana göre kalan süreyle ölçeklenir.
- Varsayım: Çözücü başarısızlığı `solve_convex_problem`'in yazdığı uyarı metninden tespit ediliyor (`utils/`'e dokunmadan başka yolu yok). Reddedilen alt turlardaki uyarılar da sayıldığı için kontrol temkinli.

### Test sonuçları (`test_asama5.m`)
**1) Regresyon (`main_rl` → `scp_planla`, 85.2 s):**
- t_f = 22.654710 s (kayıtlı 22.654710), m_f = 90368.1811 kg (kayıtlı 90368.1811).
- max\|ΔX\| = 0, max\|ΔU\| = 0, max\|Δσ\| = 0.
- Simülasyon sonu r = [0.000017, 0.000020, 0.000514] m, v = [0.000179, 0.000134, −4.999982] m/s, m = 90368.18 kg. Aşama 0 açık döngü son durumuyla farkı 0.

**2) İlk plan zaman parametreleri:** t_f = 21.000000, t_scp = 1.500000, min_sigma = 0.750000, max_sigma = 15.000000.

**3) t = 5 s'den yeniden planlama:**
- Sıcak başlangıç düğümleri: [5, 5.84, 7.403, 8.971, 10.56, 12.22, 13.1, 13.98, 15.59, 17.34, 19.06, 19.95, 20.83, 21.74, 22.65] s; ilk tahminin max\|ν\|'sü 1.609e-05.
- 2 tur, durma nedeni `dJ`, 2.9 s, çözücü uyarısı 0.
- Zaman parametreleri: t_f = 17.6547, t_scp = 1.2611, min_sigma = 0.6305, max_sigma = 12.6105.
- Kabul: ok = 1, max\|ν\| = 3.894e-06, en büyük kısıt ihlali 0.

**4) Süre:** toplam iniş 22.6422 s (orijinal 22.6547 s); kalan 17.6422 s. Yeni plan açık döngüde uçurulunca r = [0.0000, 0.0000, 0.0000] m, v = [0.0000, −0.0000, −5.0000] m/s, m = 90371.92 kg (orijinal plan 90368.18 kg).

Sonuç: **geçti.**

### Açık sorular
- Tek aşamalı yeniden planlamada Algorithm 1, yerel optimumda `!!!` döngüsüne girebiliyor (w_tr sınırsız büyüyor). Bunu şimdilik `stall` kuralıyla dışarıdan kesiyorum. `prox_linear`'da (utils) w_tr ≥ 1e6 kontrolünün `!!!` kontrolünden önce yapılması daha doğru olurdu, ama bu `utils/` değişikliği; onayın gerekir.
- Pratik durma eşiği (göreli 1e-3) uygun mu?
