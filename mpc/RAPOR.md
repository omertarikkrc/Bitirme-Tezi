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

---

## Aşama 6 — Sürüm B (yeniden planlama + izleyici)

### Ne yapıldı
Yeniden planlamalı kapalı döngü (`replan_mode = 'none' | 'periodic' | 'event'`) yazıldı. Dört senaryoda periyodik ve olay tetiklemeli modlar çalıştırıldı. Açık döngü, Sürüm A ve Sürüm B için ortak ölçüt tablosu ve figürler üretildi.

### Yeni / değişen dosyalar
| Dosya | Açıklama |
|---|---|
| `mpc/ayarlar_B.m` | Sürüm B ayarları. |
| `mpc/mpc_simule_B.m` | Yeniden planlamalı simülasyon. |
| `mpc/plan_kabul.m` | (değişti) ν fiziksel durumlar ve y için ayrı; kısıt toleransı 1e-5. |
| `mpc/testler/test_asama6.m` | Aşama 6 kabul testi; koşular `mpc/sonuclar/asama6/`'da önbelleğe alınır (`yeniden = true` ile baştan hesaplanır). |

### Fonksiyonlar
- **`oB = ayarlar_B(replan_mode)`** — Ayarlar: T_periyot = 2 s; olay eşiği e_esik = 5; t_tut = 0,5 s; t_bekle = 2 s; t_son = 3 s; SCP tur sınırı 30; kabul toleransları; ayrıntılı çıktı.
- **`sim = mpc_simule_B(ref, lin, params_plan, params_real, x0, ctrl, model, oB)`** — Global bir saat ve o anki referansın yerel saati tutulur (t_glob = t_ofs + ref.t(j)). Her adımda:
  1. Ölçüm δx ve e = ‖δx/tol‖ = √(δxᵀQδx).
  2. Yeniden planlama testi:
     - `periodic`: son plandan beri ≥ 2 s geçtiyse,
     - `event`: e > e_esik durumu ≥ t_tut süredir sürüyorsa.
     - Her iki modda da son plandan beri ≥ t_bekle olmalı ve planın kalan süresi > 3 s olmalı. İlk plan t = 0'da yapılmış sayılır.
  3. Yeniden planlama: `sicak_baslangic` → `scp_planla(x, tahmin, params_plan, 30)` → `plan_kabul`.
     - Kabul edilirse referans yeni plandan ve **ölçülen durumdan** başlayarak yeniden üretilir (`build_reference`), LTV model yeniden hesaplanır (`track_discretize`), yerel saat sıfırlanır.
     - Reddedilirse eski referansla devam edilir.
     - Her deneme kaydedilir: zaman, kalan süre, kabul, planlama süresi, ayrıklaştırma süresi, tur, durma nedeni, kabul raporu.
  4. MPC adımı (`mpc_adim`) ve gerçek sistem adımı (`plant_step`, `params_real` ile).
  - Planlayıcı ve izleyici rüzgârsız modeli (`params_plan`) kullanır; gerçek sistem rüzgârlı olabilir. `'none'` modunda döngü Sürüm A ile aynı işlemleri yapar.
  - Çıktı: `t`, `x`, `du`, `u_cart`, `t_solve`, `ok`, `e`, `replan`, `refs` (kullanılan referanslar ve global ofsetleri), `n_fail`.

### Kararlar ve varsayımlar
- **Olay eşiği ve t_tut (uygulama ayrıntısı):** e_esik = 5 (Bryson birimiyle; ör. 5 m konum sapmasına karşılık), t_tut = 0,5 s. Ayarlanmadı (kapsam dışı).
- Varsayım: Planlama süresince simülasyon bekler (gecikme yok). Planlama süresi `scp_planla` içinde ölçülür; ayrıklaştırma süresi ayrı kaydedilir.
- Varsayım: İniş ölçütleri ilk planın son durumuna göre hesaplanır. Bütün planların bitiş koşulu aynıdır (r = 0, v = [0, 0, −5] m/s).
- Doğrulandı: `solve_convex_problem`'deki `yalmip('clear')` izleyicinin `optimizer` nesnesini bozmuyor (test 2).
- **Plan kabul toleransları, iki düzeltme:**
  1. İlk denemede tek ν eşiği (1e-5) bütün durumlara uygulanıyordu. Rüzgârlı periyodik denemede 2 ve 4 s'deki planlar yalnızca y'deki ν (1.91e-05, 4.52e-05) yüzünden reddedildi; fiziksel durumlarda ν ≤ 3.8e-7'ydi. y bir ihlal sayacı ve CTCS onun aralık başına artışını β = 1e-4 ile sınırlıyor. Bu yüzden eşik ikiye ayrıldı: fiziksel durumlar için ν < 1e-5, y için ν_y < β_ctcs = 1e-4.
  2. Kısıt toleransı 1e-6'ydı. Bozucusuz senaryoda 5 plan, ν'leri ~1e-8 olduğu halde yalnızca CTCS (5.4e-06) ve bitiş koşulu (4.8e-06) eşitliklerinin MOSEK doğruluğu yüzünden reddedildi. Tolerans 1e-5'e çıkarıldı ve bu koşu yeniden hesaplandı (eski sonuç `1_bozucu_yok_periodic_tol1e-6.mat` olarak saklandı). Diğer koşulardaki hiçbir ret kararı yalnızca kısıt ihlaline dayanmadığı için onların sonuçları değişmez.
- **Reddedilen planların nedeni (gerçek retler).** Başlangıç hatası ve rüzgâr senaryolarındaki retlerin hepsi ν ya da ν_y nedeniyle. t = 6 s rüzgâr durumunda yeniden planlama durma kuralı kapalı ve 30 turla tekrarlandı: doğrusal alt problemin kendi sanal kontrolü (lcd ≈ 48, yani Σ|ν| ≈ 5e-3) sıfıra inmedi ve SCP `!!!` döngüsüne girdi. Bu durumdan kısıtları sağlayan bir plan bulunamıyor; sorun durma kuralında değil.

### Test sonuçları (`test_asama6.m`)
1. `'none'`, Sürüm A'yı aynen veriyor (senaryo 4): max|Δx| = 0, max|Δu| = 0, yeniden planlama 0.
2. `yalmip('clear')` sonrası izleyici: ok = 1, δu farkı 0.
3. Periyodik ve olay modları dört senaryoda çalıştı; MPC çözücü başarısızlığı hiçbirinde yok.
4. Kurallar (son, düzeltilmiş koşu):
   - 62 deneme, 11 kabul.
   - Kalan süresi ≤ 3 s olan deneme: 0. İki deneme arası < 2 s: 0.
   - Referans sayısı = 1 + kabul sayısı (tutarlı).
   - Zorla ret (senaryo 2, periyodik, tol.nu = 0): 9 deneme, 0 kabul, uçuş Sürüm A ile birebir aynı (max|Δx| = 0).
5. Ölçüt tablosu (`mpc/sonuclar/asama6_olcutler.csv`; e_pos m, e_vel m/s, ΔT MN, gimbal hızı °/s, süreler s; "yen. plan" = kabul / deneme):

| Senaryo | Yöntem | e_pos | e_vel | y_f | m_f [kg] | max\|ΔT\| | gimbal hızı | MPC çözüm ort./maks. | yen. plan | planlama ort./maks. | uçuş sonu [s] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | açık | 0.000515 | 0.000224 | 0.000847 | 90368.18 | 0.0773 | 19.06 | — | — | — | 22.6547 |
| 1 | A | 0.000588 | 0.000654 | 0.000820 | 90368.18 | 0.0773 | 19.06 | 0.0145 / 0.0245 | — | — | 22.6547 |
| 1 | B periyodik | 0.000280 | 0.001267 | 0.000938 | 90371.90 | 0.2238 | 33.25 | 0.0141 / 0.0218 | 8 / 9 | 5.19 / 14.37 | 22.5447 |
| 1 | B olay | 0.000588 | 0.000654 | 0.000820 | 90368.18 | 0.0773 | 19.06 | 0.0188 / 0.0289 | 0 / 0 | — | 22.6547 |
| 2 | açık | 40.78 | 10.33 | 48.24 | 90368.18 | 0.0773 | 19.06 | — | — | — | 22.6547 |
| 2 | A | 6.734 | 0.2519 | 0.2023 | 90396.87 | 0.0877 | 36.77 | 0.0139 / 0.0220 | — | — | 22.6547 |
| 2 | B periyodik | 6.734 | 0.2519 | 0.2023 | 90396.87 | 0.0877 | 36.77 | 0.0184 / 0.0312 | 0 / 9 | 17.63 / 23.20 | 22.6547 |
| 2 | B olay | 6.734 | 0.2519 | 0.2023 | 90396.87 | 0.0877 | 36.77 | 0.0143 / 0.0207 | 0 / 9 | 12.69 / 19.32 | 22.6547 |
| 3 | açık | 251.82 | 29.95 | 12888 | 90368.18 | 0.0773 | 19.06 | — | — | — | 22.6547 |
| 3 | A | 86.53 | 11.34 | 67.24 | 90326.95 | 0.1172 | 21.28 | 0.0176 / 0.0438 | — | — | 22.6547 |
| 3 | B periyodik | 77.72 | 10.33 | 49.29 | 90335.34 | 0.1323 | 28.75 | 0.0149 / 0.0464 | 2 / 9 | 11.02 / 13.42 | 22.6038 |
| 3 | B olay | 79.06 | 10.61 | 51.81 | 90320.99 | 0.4938 | 32.83 | 0.0159 / 0.0562 | 1 / 8 | 10.95 / 13.23 | 22.5963 |
| 4 | açık | 254.45 | 24.08 | 11172 | 90368.18 | 0.0773 | 19.06 | — | — | — | 22.6547 |
| 4 | A | 91.63 | 12.02 | 79.94 | 90351.06 | 0.1226 | 32.35 | 0.0182 / 0.0582 | — | — | 22.6547 |
| 4 | B periyodik | 91.63 | 12.02 | 79.94 | 90351.06 | 0.1226 | 32.35 | 0.0200 / 0.0687 | 0 / 9 | 14.28 / 22.08 | 22.6547 |
| 4 | B olay | 91.63 | 12.02 | 79.94 | 90351.06 | 0.1226 | 32.35 | 0.0206 / 0.0659 | 0 / 9 | 17.00 / 21.10 | 22.6547 |

Planlama ort./maks. bütün denemeleri (reddedilenler dahil) kapsar.

Figürler (`mpc/sonuclar/figurler/`): `asama6_yorunge_xz.png` (x–h, dört yöntem), `asama6_sapma_olcusu.png` (e(t), olay eşiği, yeniden planlama anları: ○ kabul, × ret).

**Gözlemler:**
- **Bozucusuz, periyodik:** 8 plan kabul edildi. Uçuş 0.11 s kısaldı (22.5447 s), son kütle 3.7 kg arttı. Yeni plan bir öncekinden biraz farklı olduğu için referans geçişlerinde komut sıçraması büyüyor (max|ΔT| 0.077 → 0.224 MN, gimbal hızı 19 → 33 °/s).
- **Başlangıç hatası ve ikisi birden:** Hiçbir plan kabul edilmedi, sonuç Sürüm A ile aynı. İlk denemeler ν_y yüzünden reddedildi (2.0e-4…7.1e-4, yani plan STC ihlalini β'dan fazla eksik hesaplıyor), sonrakiler fiziksel ν yüzünden.
- **Rüzgâr:** Yalnızca ilk 1–2 plan (t ≤ 4 s) kabul edildi. Sürüm B, A'ya göre konum hatasını 86.5'ten 77.7 m'ye (periyodik) / 79.1 m'ye (olay), y_f'yi 67'den 49 / 52'ye indirdi. 6 s'den sonra sapma büyüdükçe planlayıcı uygun plan bulamıyor (ν 4e-3'ten 7e-2'ye çıkıyor) ve araç eski planla devam ediyor.
- **Olay modu:** Bozucusuzda hiç tetiklenmedi (e < 1e-2). Senaryo 2 ve 4'te başlangıçtan beri e > 5 olduğu için t_bekle dolar dolmaz (2 s) tetikleniyor ve davranış periyodik modla aynı oluyor.
- Yeniden planlama süresi 0.8–25 s; v1'de gecikme modeli olmadığı için simülasyon bekliyor. Gerçek zamanlı değil.

Sonuç: **geçti** (kabul testlerinin hepsi). Sürüm B'nin bozucu altındaki faydası bu ayarlarla sınırlı; nedenleri yukarıda.

### Açık sorular
- Bozucu altında yeniden planların çoğu reddediliyor. İki olası neden var: (a) planlayıcı sapmış durumdan (rüzgârı bilmeden) uygun bir plan bulamıyor; (b) sıcak başlangıç, ölçülen durumdan değil eski referanstan geliyor, yani ilk aralıkta büyük bir sıçrama var. Sıcak başlangıcın ölçülen durumdan, eski girdiyle yeniden uçurularak üretilmesi denensin mi? Bu, `MPC_PLAN.md`'deki "X ince referanstan örneklenir" kararından bir sapma olur; o yüzden yapmadım.
- ν_y eşiği (β = 1e-4) senaryo 2'nin ilk planlarını reddediyor. y'deki kusur, planın STC ihlalini eksik saydığı anlamına geliyor. Bu eşik gevşetilsin mi?
- Referans değişiminde komut sıçraması büyüyor (bozucusuz periyodik: max|ΔT| 0.224 MN). Komut hızı kısıtları (şu an kapalı) Sürüm B'de açılsın mı?
- Olay eşiği (5) ve t_tut (0,5 s) ayarlanmadı.
- Senaryo 2 ve 4'te olay modu, başlangıç hatası yüzünden periyodikle aynı davranıyor. Eşik e'nin mutlak değerine değil artışına mı bakmalı?

# Faz 2 — Sürüm B iyileştirmeleri

İlk dönemin (Aşama 0–6) sonu `mpc-v1-tracking-replanning` etiketinde saklandı. Bu dönemin amacı Sürüm B'nin bozucu altında yeniden planları kabul edebilmesi; plan ve iş paketleri `MPC_PLAN.md` §9'da.

## İP-0 — Hazırlık

**Ne yapıldı:**
- Çalışma ağacı ve dal kontrol edildi: `mpc` dalı, takip edilen dosyalarda değişiklik yok (yalnızca izlenmeyen, kullanıcıya ait `html/` klasörü var; dokunulmadı).
- Açıklamalı etiket `mpc-v1-tracking-replanning` konuldu. Gösterdiği commit: `d74a228` ("MPC stage 6: version B (periodic / event replanning + tracker), metrics for all modes"). Push edilmedi.
- `MPC_PLAN.md`'ye §9 "Faz 2 — Sürüm B iyileştirmeleri" eklendi (genel kurallar, İP-0…İP-5, Faz 1 açık sorularının kararları). Önceki bölümlere dokunulmadı.
- `CLAUDE.md`'ye iki kural eklendi: Faz 2'de her iş paketi ayrı promptla başlar ve bitince durulur; etiket ve commit mesajlarında iç kodlar ("Faz", "İP", "D1", "aşama") kullanılmaz.

**Değişen dosyalar:** `MPC_PLAN.md`, `CLAUDE.md`, `mpc/RAPOR.md`. Kod değişikliği ve MATLAB koşusu yok.

## İP-1 — Yere temas

### Ne yapıldı
Simülasyonlar artık araç yere değdiği anda bitiyor. Her gerçek sistem adımından (`plant_step`) ve o adımın kayıtları yazıldıktan sonra irtifa h = x(4) kontrol ediliyor. h ≤ 0 ise temas anı adımın içinde doğrusal ara değerle bulunuyor; son kaydın zamanı ve durumu temas anıyla değiştiriliyor ve döngü bitiyor (Sürüm B'de yeniden planlama da bitiyor). Temas olmazsa simülasyon eskisi gibi referansın sonunda bitiyor. Faz 2'nin taban tablosu bu kuralla çıkarıldı.

### Yeni / değişen dosyalar
- `mpc/temas_ara.m` (yeni): temas anının ara değeri.
- `mpc/mpc_simule.m`: isteğe bağlı 7. girdi `yere_temas` (varsayılan true). `'open'` modunda `ctrl` ve `lin` için `[]` verilebiliyor. Yeni alanlar: `sim.temas`, `sim.t_son`, `sim.alpha`.
- `mpc/mpc_simule_B.m`: `oB.yere_temas` alanı (yoksa true sayılıyor). Aynı yeni alanlar.
- `mpc/ayarlar_B.m`: `oB.yere_temas = true`.
- `mpc/mpc_olcutler.m`: `M.t_son` [s], `M.h_son` [m], `M.temas`.
- `mpc/olcut_tablosu.m`: `t_son`, `h_son`, `temas` sütunları (M'de yoksa NaN / false). Var olan sütunlar değişmedi.
- `mpc/testler/test_yere_temas.m` (yeni): kabul testi ve taban tablosu. B koşuları `mpc/sonuclar/taban/` altında önbellekte (`yeniden` bayrağı). Çıktılar: `mpc/sonuclar/taban_olcutler.csv`, `mpc/sonuclar/taban.mat` (`T`, `sims`).

### Fonksiyonlar
- `[t_c, x_c, alpha] = temas_ara(t_a, x_a, t_b, x_b)`: girdi olarak adımın başındaki ve sonundaki zaman ile 15 boyutlu durum verilir (h_a = x_a(4) > 0, h_b = x_b(4) ≤ 0). α = h_a/(h_a − h_b), t_c = t_a + α(t_b − t_a), x_c = x_a + α(x_b − x_a). Ara değer 15 durumun hepsine uygulanır.
- `mpc_simule` / `mpc_simule_B`: her adımdan sonra `x(4) ≤ 0` testi yapılır. Temas varsa `temas_ara` çağrılır, kayıt dizileri temas adımında kesilir, `temas = true` olur ve döngüden çıkılır. Temas adımının girdi kayıtları (`du`, `u_cart`, `t_solve`, `ok`, `e`) olduğu gibi kalır.

### Kararlar ve varsayımlar
- **Varsayım:** Kabul (3)'teki "birebir aynı" kontrolü Faz 1 sim kayıtlarından (`asama4.mat`, `asama6/*.mat`) aynı `mpc_olcutler` ile hesaplanan ölçütlere karşı yapıldı ve fark tam 0 çıktı. `asama6_olcutler.csv` dosyası 15 anlamlı basamakla yazıldığı için CSV ile fark 1e-19–5e-18 düzeyinde (göreli en çok 3.8e-15). Bu fark yazım yuvarlamasından geliyor; CSV için göreli tolerans 1e-14 kullanıldı.
- Kabul (4)'te "son referansın bitiş anı" A ve açık döngü için `ref.t_f`, B için `refs(end).t_ofs + refs(end).ref.t_f` alındı.
- `sim.t_son` adı `oB.t_son` (son 3 s'de yeniden planlama yok) ayarından farklı bir şeydir; ikisi farklı yapılarda olduğu için çakışmıyor.

### Test sonuçları (`test_yere_temas.m`, B koşuları yeniden hesaplandı, sonra önbellekten tekrar çalıştırıldı)
1. **Seçenek kapalıyken Faz 1 ile aynı:** senaryo 3, `yere_temas = false`. Açık döngüde max|Δx| = 0, A'da max|Δx| = 0; temas yok. ✔
2. **Temasa kadar Faz 1 ile aynı:** 16 koşunun hepsinde temas adımından önceki bütün adımlarda max|Δx| = 0. Temassız koşularda karşılaştırma bütün yörünge üzerinde yapıldı. B koşuları da birebir aynı (yeniden planlama kayıtları da aynı). ✔
3. **Bozucu yok (senaryo 1):** dört yöntemde de temas tetiklenmedi. e_pos, e_vel ve y_f, Faz 1 kayıtlarıyla fark 0 (CSV ile bkz. Varsayım). Uçuş sonu irtifası açık döngüde 5.14e-04 m, A'da 5.38e-04 m, B periyodikte 1.34e-04 m, yani araç yerin hemen üstünde. ✔
4. **Temas tutarlılığı:** 12 koşuda temas oldu. Hepsinde 0 < α ≤ 1 (α en küçük 0.314162, en büyük 0.889464), h_son = 0 m (tam), t_son ≤ son referansın bitişi. ✔
5. **Rüzgârlı açık döngü:** senaryo 3'te temas 18.3645 s'de, senaryo 4'te 18.2413 s'de; t_f = 22.6547 s. ✔

### Taban tablosu (Faz 1: t_f anında / şimdi: temas anında)

| Senaryo | Yöntem | e_pos Faz 1 [m] | e_pos [m] | e_vel Faz 1 [m/s] | e_vel [m/s] | t_son Faz 1 [s] | t_son [s] | temas | kabul/deneme |
|---|---|---|---|---|---|---|---|---|---|
| 1 bozucu yok | açık döngü | 5.149e-04 | 5.149e-04 | 2.245e-04 | 2.245e-04 | 22.6547 | 22.6547 | hayır | – |
| 1 bozucu yok | A | 5.885e-04 | 5.885e-04 | 6.541e-04 | 6.541e-04 | 22.6547 | 22.6547 | hayır | – |
| 1 bozucu yok | B periyodik | 2.799e-04 | 2.799e-04 | 1.267e-03 | 1.267e-03 | 22.5447 | 22.5447 | hayır | 8/9 |
| 1 bozucu yok | B olay | 5.885e-04 | 5.885e-04 | 6.541e-04 | 6.541e-04 | 22.6547 | 22.6547 | hayır | 0/0 |
| 2 başlangıç hatası | açık döngü | 40.7839 | 17.7449 | 10.3340 | 17.1215 | 22.6547 | 20.9863 | evet | – |
| 2 başlangıç hatası | A | 6.7339 | 6.7323 | 0.2519 | 0.2718 | 22.6547 | 22.6487 | evet | – |
| 2 başlangıç hatası | B periyodik | 6.7339 | 6.7323 | 0.2519 | 0.2718 | 22.6547 | 22.6487 | evet | 0/9 |
| 2 başlangıç hatası | B olay | 6.7339 | 6.7323 | 0.2519 | 0.2718 | 22.6547 | 22.6487 | evet | 0/9 |
| 3 rüzgâr | açık döngü | 251.8188 | 276.7933 | 29.9528 | 32.3837 | 22.6547 | 18.3645 | evet | – |
| 3 rüzgâr | A | 86.5263 | 81.9240 | 11.3402 | 11.7240 | 22.6547 | 22.2320 | evet | – |
| 3 rüzgâr | B periyodik | 77.7175 | 73.1786 | 10.3260 | 11.1408 | 22.6038 | 22.1487 | evet | 2/9 |
| 3 rüzgâr | B olay | 79.0592 | 74.4670 | 10.6104 | 11.2428 | 22.5963 | 22.1456 | evet | 1/8 |
| 4 ikisi | açık döngü | 254.4492 | 275.2399 | 24.0783 | 30.8471 | 22.6547 | 18.2413 | evet | – |
| 4 ikisi | A | 91.6348 | 86.7639 | 12.0212 | 12.2484 | 22.6547 | 22.2314 | evet | – |
| 4 ikisi | B periyodik | 91.6348 | 86.7639 | 12.0212 | 12.2484 | 22.6547 | 22.2314 | evet | 0/9 |
| 4 ikisi | B olay | 91.6348 | 86.7639 | 12.0212 | 12.2484 | 22.6547 | 22.2314 | evet | 0/9 |

y_f (temas anında): senaryo 2'de açık döngü 22.596, A/B 0.20217; senaryo 3'te açık döngü 8999.9, A 64.232, B periyodik 47.113, B olay 49.211; senaryo 4'te açık döngü 8304.6, A/B 76.215. Tablonun tamamı `taban_olcutler.csv` dosyasında.

**Yorum:** Bozucu olan 12 koşunun hepsi yere değdi.
- Açık döngüde temas belirgin biçimde erken: başlangıç hatasında 1.67 s, rüzgârda yaklaşık 4.3 s önce. Araç yere hızla çarpıyor; e_vel 17.1–32.4 m/s.
- MPC'li koşularda temas senaryo 2'de son adımda (0.006 s erken), rüzgârlı senaryolarda 0.42–0.46 s erken. Rüzgârlı senaryolarda e_pos 4.5–4.9 m küçülüyor, e_vel 0.23–0.82 m/s büyüyor.
- Sıralama değişmedi: B < A < açık döngü (senaryo 3). Senaryo 2 ve 4'te B hiçbir planı kabul etmediği için A ile aynı.

### Açık sorular
- Temas anındaki e_vel artık "yere çarpma hızına" karşılık geliyor (rüzgârlı MPC koşularında 11–12 m/s). Ölçüt olarak dikey ve yatay bileşenler ayrı ayrı raporlansın mı?

## İP-2 — ν_y eşiğini gevşetme

> **Karar noktası:** y_f yalnızca **senaryo 1, B periyodik**'te Sürüm A'dan (taban) kötü: 9.3824e-04'e karşı 8.2038e-04. Bu koşu tabanla birebir aynı (max|Δx| = 0). Fark ν_y eşiğinden gelmiyor; Faz 1'den beri var. Bozucu olan senaryolarda (2, 3, 4) yeni B'nin y_f'si iki modda da A'nınkinden küçük ya da ona eşit.

### Ne yapıldı
Sürüm B'nin plan kabulünde STC sayacı kusuru (ν_y) toleransı 1e-4'ten 1e-3'e çıkarıldı. Fiziksel kusur (ν < 1e-5) ve kısıt ihlali (< 1e-5) eşikleri değişmedi. Temas anındaki hız artık dikey ve yatay olarak ayrı raporlanıyor (İP-1 açık sorusu).

### Yeni / değişen dosyalar
- `mpc/ayarlar_B.m`: varsayılan `oB.kabul_tol = struct('nu_y', 1e-3)`. Eksik alanları `plan_kabul` varsayılanla dolduruyor (ν = 1e-5, ihlal = 1e-5). Eski ayar `oB.kabul_tol = []` (ν_y = beta_ctcs = 1e-4) seçenek olarak kalıyor. `plan_kabul.m` değişmedi.
- `mpc/mpc_olcutler.m`: `M.v_dikey = x_f(7)·r_s` [m/s] (işaretli, aşağı negatif; plan −5 m/s), `M.v_yatay = ‖x_f(5:6)‖·r_s` [m/s].
- `mpc/olcut_tablosu.m`: `v_dikey`, `v_yatay` sütunları (M'de yoksa NaN). Var olan sütunlar değişmedi.
- `mpc/testler/test_yere_temas.m`: B koşularında `oB.kabul_tol = []` sabitlendi. Böylece taban tablosu yeni varsayılandan etkilenmiyor. Test önbellekten yeniden çalıştırıldı: beş kabul ölçütü geçti, `taban_olcutler.csv` / `taban.mat` yeni sütunlarla yazıldı.
- `mpc/testler/test_nu_y_esigi.m` (yeni): 4 senaryo × (B periyodik, B olay) yeni varsayılanla koşuluyor. Önbellek `mpc/sonuclar/nu_y_esigi/` altında (`yeniden` bayrağı). A ve açık döngü `taban.mat`'tan alınıyor. Çıktılar: `mpc/sonuclar/nu_y_esigi_olcutler.csv`, `mpc/sonuclar/nu_y_esigi.mat` (`T`, `sims`, `s_old`); log `mpc/sonuclar/test_nu_y_esigi_log.txt`.

### Kararlar ve varsayımlar
- **Varsayım:** Kontrol (3)'teki "t = 2 s'deki plan" kaydı |t − 2| < 1e-9 ile bulundu. Olay modunda da ilk yeniden planlama t = 2 s'de tetikleniyor.
- **Varsayım:** Kontrol (2)'nin eski ayarlı koşusu da önbelleğe alındı (`nu_y_esigi/2_baslangic_hatasi_periodic_eski_tol.mat`). `yeniden = true` ile yeniden koşuluyor.
- Planlama süreleri duvar saati süresidir ve koşudan koşuya değişir. Senaryo 1 ve 3'te yörüngeler tabanla birebir aynı, ama ortalama planlama süresi 4.97 → 5.46 s ve 10.42 → 12.05 s çıktı. Bu yüzden ~%10–15'lik süre farkları anlamlı sayılmamalı.

### Test sonuçları (`test_nu_y_esigi.m`)
1. **Ayar uygulandı:** 8 yeni koşunun bütün yeniden planlama kayıtlarında `rap.tol.nu_y == 1e-3`. Senaryo 1 olay modunda hiç yeniden planlama yok. Kabul edilen planların hepsinde `cozucu_ok`, ν < 1e-5, ν_y < 1e-3, ihlal < 1e-5. ✔
2. **Eski ayar korunuyor:** senaryo 2, B periyodik, `kabul_tol = []`: tabanla max|Δx| = 0, 0/9 kabul (taban 0/9). ✔
3. **Mekanizma:** senaryo 2, t = 2 s: periyodik ve olay modlarında plan kabul edildi (ν = 1.36e-07, ν_y = 1.96e-04, ihlal = 0). ✔
4. **Senaryo 1:** periyodikte max|Δx| = 0 ve 8/9 kabul, olayda max|Δx| = 0 ve 0/0; tabanla aynı. ✔

### Karşılaştırma tablosu (temas anında; "taban" ν_y tol 1e-4, "yeni" ν_y tol 1e-3)

| Senaryo | Yöntem | kabul/deneme | e_pos [m] | e_vel [m/s] | v_dikey [m/s] | v_yatay [m/s] | y_f | max\|ΔT\| [MN] | max gimbal hızı [°/s] | planlama ort. [s] | planlama en uzun [s] | t_son [s] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 bozucu yok | A (taban) | – | 0.0006 | 0.0007 | −5.0000 | 0.0007 | 0.00082 | 0.0773 | 19.0594 | – | – | 22.6547 |
| 1 bozucu yok | B periyodik taban | 8/9 | 0.0003 | 0.0013 | −4.9999 | 0.0013 | 0.00094 | 0.2238 | 33.2469 | 4.97 | 13.84 | 22.5447 |
| 1 bozucu yok | B periyodik yeni | 8/9 | 0.0003 | 0.0013 | −4.9999 | 0.0013 | 0.00094 | 0.2238 | 33.2469 | 5.46 | 15.33 | 22.5447 |
| 1 bozucu yok | B olay taban | 0/0 | 0.0006 | 0.0007 | −5.0000 | 0.0007 | 0.00082 | 0.0773 | 19.0594 | – | – | 22.6547 |
| 1 bozucu yok | B olay yeni | 0/0 | 0.0006 | 0.0007 | −5.0000 | 0.0007 | 0.00082 | 0.0773 | 19.0594 | – | – | 22.6547 |
| 2 başlangıç hatası | A (taban) | – | 6.7323 | 0.2718 | −5.1012 | 0.2522 | 0.20217 | 0.0877 | 36.7661 | – | – | 22.6487 |
| 2 başlangıç hatası | B periyodik taban | 0/9 | 6.7323 | 0.2718 | −5.1012 | 0.2522 | 0.20217 | 0.0877 | 36.7661 | 9.43 | 12.98 | 22.6487 |
| 2 başlangıç hatası | B periyodik yeni | 8/9 | 0.0007 | 0.0007 | −4.9999 | 0.0007 | 0.18023 | 0.2123 | 36.7661 | 6.65 | 16.10 | 22.6620 |
| 2 başlangıç hatası | B olay taban | 0/9 | 6.7323 | 0.2718 | −5.1012 | 0.2522 | 0.20217 | 0.0877 | 36.7661 | 9.25 | 12.88 | 22.6487 |
| 2 başlangıç hatası | B olay yeni | 1/1 | 0.0005 | 0.0002 | −4.9999 | 0.0002 | 0.18020 | 0.2123 | 36.7661 | 11.50 | 11.50 | 22.7204 |
| 3 rüzgâr | A (taban) | – | 81.9240 | 11.7240 | −10.8194 | 10.1778 | 64.232 | 0.1172 | 21.2833 | – | – | 22.2320 |
| 3 rüzgâr | B periyodik taban | 2/9 | 73.1786 | 11.1408 | −11.1703 | 9.2761 | 47.113 | 0.1323 | 28.7525 | 10.42 | 12.43 | 22.1487 |
| 3 rüzgâr | B periyodik yeni | 2/9 | 73.1786 | 11.1408 | −11.1703 | 9.2761 | 47.113 | 0.1323 | 28.7525 | 12.05 | 14.58 | 22.1487 |
| 3 rüzgâr | B olay taban | 1/8 | 74.4670 | 11.2428 | −11.0897 | 9.4507 | 49.211 | 0.4938 | 32.8266 | 10.37 | 12.45 | 22.1456 |
| 3 rüzgâr | B olay yeni | 1/8 | 74.4670 | 11.2428 | −11.0897 | 9.4507 | 49.211 | 0.4938 | 32.8266 | 11.62 | 13.95 | 22.1456 |
| 4 ikisi | A (taban) | – | 86.7639 | 12.2484 | −10.8846 | 10.7422 | 76.215 | 0.1226 | 32.3473 | – | – | 22.2314 |
| 4 ikisi | B periyodik taban | 0/9 | 86.7639 | 12.2484 | −10.8846 | 10.7422 | 76.215 | 0.1226 | 32.3473 | 10.79 | 15.34 | 22.2314 |
| 4 ikisi | B periyodik yeni | 1/9 | 80.8006 | 12.1737 | −11.4715 | 10.3110 | 63.373 | 0.2196 | 32.3473 | 11.88 | 14.86 | 22.2542 |
| 4 ikisi | B olay taban | 0/9 | 86.7639 | 12.2484 | −10.8846 | 10.7422 | 76.215 | 0.1226 | 32.3473 | 10.66 | 13.02 | 22.2314 |
| 4 ikisi | B olay yeni | 1/8 | 80.8006 | 12.1737 | −11.4715 | 10.3110 | 63.373 | 0.2196 | 32.3473 | 12.46 | 15.66 | 22.2542 |

Senaryo 2'nin yeni koşularında temas yok: araç planın sonunda yerin hemen üstünde (h_son periyodikte 1.94e-04 m, olayda 4.58e-04 m). Yeni plan t_f'yi biraz uzattığı için t_son 22.6620 / 22.7204 s. Rüzgârlı senaryoların hepsinde temas var.

### Yeniden planlama kayıtları

**Senaryo 2, B periyodik (8/9)**

| t [s] | kabul | ν | ν_y | ihlal | tur | durma | planlama [s] |
|---|---|---|---|---|---|---|---|
| 2.00 | 1 | 1.36e-07 | 1.96e-04 | 0.0e+00 | 10 | dJ | 11.60 |
| 4.00 | 1 | 4.42e-07 | 1.02e-04 | 0.0e+00 | 15 | dJ | 16.10 |
| 6.00 | 1 | 2.10e-08 | 4.63e-06 | 6.6e-06 | 3 | stall | 5.25 |
| 8.00 | 1 | 2.10e-08 | 4.63e-06 | 6.6e-06 | 3 | stall | 5.21 |
| 10.00 | 1 | 5.29e-08 | 4.63e-06 | 6.6e-06 | 3 | stall | 5.22 |
| 12.00 | 0 | 1.25e-05 | 9.03e-05 | 0.0e+00 | 7 | dJ | 7.86 |
| 14.00 | 1 | 2.67e-08 | 1.90e-06 | 6.7e-06 | 3 | stall | 4.71 |
| 16.00 | 1 | 8.67e-08 | 1.51e-07 | 0.0e+00 | 1 | dJ | 2.15 |
| 18.00 | 1 | 1.01e-07 | 1.73e-07 | 0.0e+00 | 1 | dJ | 1.73 |

**Senaryo 2, B olay (1/1)**

| t [s] | kabul | ν | ν_y | ihlal | tur | durma | planlama [s] |
|---|---|---|---|---|---|---|---|
| 2.00 | 1 | 1.36e-07 | 1.96e-04 | 0.0e+00 | 10 | dJ | 11.50 |

Bu plandan sonra hata olay eşiğinin altında kaldığı için yeni bir yeniden planlama tetiklenmedi.

**Senaryo 4, B periyodik (1/9)**

| t [s] | kabul | ν | ν_y | ihlal | tur | durma | planlama [s] |
|---|---|---|---|---|---|---|---|
| 2.00 | 1 | 2.17e-06 | 5.13e-04 | 0.0e+00 | 10 | dJ | 11.61 |
| 4.00 | 0 | 8.70e-05 | 1.87e-04 | 0.0e+00 | 14 | dJ | 14.43 |
| 6.00 | 0 | 4.18e-03 | 6.81e-05 | 0.0e+00 | 9 | dJ | 9.72 |
| 8.00 | 0 | 8.48e-03 | 2.97e-05 | 0.0e+00 | 13 | dJ | 14.86 |
| 10.00 | 0 | 1.06e-02 | 2.10e-05 | 0.0e+00 | 13 | dJ | 12.71 |
| 12.00 | 0 | 1.64e-02 | 3.38e-04 | 0.0e+00 | 11 | alg1 | 13.53 |
| 14.00 | 0 | 3.23e-02 | 3.52e-02 | 0.0e+00 | 9 | alg1 | 12.26 |
| 16.00 | 0 | 4.09e-02 | 1.52e-02 | 0.0e+00 | 5 | alg1 | 7.65 |
| 18.00 | 0 | 6.76e-02 | 6.38e-01 | 0.0e+00 | 7 | alg1 | 10.17 |

**Senaryo 4, B olay (1/8)**

| t [s] | kabul | ν | ν_y | ihlal | tur | durma | planlama [s] |
|---|---|---|---|---|---|---|---|
| 2.00 | 1 | 2.17e-06 | 5.13e-04 | 0.0e+00 | 10 | dJ | 11.49 |
| 6.00 | 0 | 4.18e-03 | 6.81e-05 | 0.0e+00 | 9 | dJ | 9.80 |
| 8.00 | 0 | 8.48e-03 | 2.97e-05 | 0.0e+00 | 13 | dJ | 15.66 |
| 10.00 | 0 | 1.06e-02 | 2.10e-05 | 0.0e+00 | 13 | dJ | 14.29 |
| 12.00 | 0 | 1.64e-02 | 3.38e-04 | 0.0e+00 | 11 | alg1 | 15.54 |
| 14.00 | 0 | 3.23e-02 | 3.52e-02 | 0.0e+00 | 9 | alg1 | 13.72 |
| 16.00 | 0 | 4.09e-02 | 1.52e-02 | 0.0e+00 | 5 | alg1 | 8.26 |
| 18.00 | 0 | 6.76e-02 | 6.38e-01 | 0.0e+00 | 7 | alg1 | 10.95 |

### Yorum
- **İyileşme:** Başlangıç hatasında (senaryo 2) ilk plan kabul ediliyor ve B, hatayı tamamen gideriyor: e_pos 6.7323 m'den periyodikte 0.0007 m'ye, olayda 0.0005 m'ye iniyor; dikey hız −5.1012'den −4.9999 m/s'ye geliyor. Senaryo 4'te yalnızca t = 2 s planı kabul ediliyor: e_pos 86.76'dan 80.80 m'ye, y_f 76.215'ten 63.373'e iniyor. Sonraki planlar artık ν_y yüzünden değil, fiziksel ν (4e-03–7e-02) yüzünden reddediliyor. Rüzgâr senaryosunda (3) ν_y yüzünden reddedilen plan yoktu; sonuçlar değişmedi.
- **Bedel:** Plan değişimindeki komut sıçraması büyüyor: max|ΔT| senaryo 2'de 0.0877'den 0.2123 MN'ye, senaryo 4'te 0.1226'dan 0.2196 MN'ye çıkıyor. Max gimbal hızı değişmedi. y_f hiçbir senaryoda kötüleşmedi. Planlama süreleri aynı düzeyde (ortalama 6.7–12.5 s, en uzun 16.1 s); farklar duvar saati gürültüsü içinde.

**Sunum için tek cümle:** ν_y toleransı 1e-4'ten 1e-3'e gevşetildi → başlangıç hatasında Sürüm B'nin iniş konum hatası 6.73 m'den 0.0007 m'ye (olay: 0.0005 m) düştü; rüzgâr + başlangıç hatasında 86.76 m'den 80.80 m'ye indi; rüzgârlı senaryolarda kalan retler fiziksel kusur ν yüzünden.

### Açık sorular
- Senaryo 1'de B periyodiğin y_f'si (9.38e-04) A'nınkinden (8.20e-04) biraz büyük. Bu durum Faz 1'den beri var ve İP-2 ile ilgili değil. Karar noktası açısından göz ardı edilebilir mi?
- Plan değişiminde max|ΔT| ~0.21 MN'ye çıkıyor. Komut hızı kısıtları kapalı kalmaya devam etsin mi (6.3 kararı)?

## İP-3 — Sapma sönümlü sıcak başlangıç

> **Karar noktası: iyileşme yok.** Senaryo 3 ve 4'te kabul sayıları İP-2 ile aynı (3: 2/9 ve 1/8; 4: 1/9 ve 1/8). Fiziksel ν yüzünden yapılan ret sayısı da değişmedi (3: 7 ve 7; 4: 8 ve 7). e_pos senaryo 3'te biraz azaldı (73.18 → 72.67 m periyodik, 74.47 → 71.96 m olay), senaryo 4'te biraz arttı (80.80 → 81.10 m, iki modda da). **Senaryo 2 kötüleşti:** kabul 8/9 → 1/9 (periyodik), 1/1 → 1/2 (olay); e_pos 0.0007 / 0.0005 m → 0.0029 m. Varsayılan `'referans'` olarak kaldı. D4'e ya da başka bir deneye geçilmedi.

### Ne yapıldı
`sicak_baslangic`'e ikinci bir ilk tahmin yöntemi eklendi: ölçülen sapma, düğümler boyunca zamanla doğrusal olarak sıfıra indiriliyor. Sürüm B bu yöntemle 4 senaryo × 2 modda koşuldu ve İP-2 ile karşılaştırıldı.

### Yeni / değişen dosyalar
- `mpc/sicak_baslangic.m`: isteğe bağlı 6. girdi `yontem` = `'referans'` (varsayılan, Faz 1 davranışı birebir) | `'sapma_sonum'`. `'sapma_sonum'`da düğüm zamanları tn, U ve σ `'referans'` ile aynı. X_eski, eski planın tn(k) anındaki durumu (`x_simdi` yazılmadan önceki X):
  - Δx₀ = x_şimdi(1:14) − X_eski(1:14, 1)
  - s_k = (tn(k) − tn(1)) / (tn(K) − tn(1))
  - X(1:14, k) = X_eski(1:14, k) + (1 − s_k)·Δx₀
  - k = 2..K için X(8:11, k) birim uzunluğa normalize edilir
  - X(:, 1) = x_şimdi. y (15. durum) eskisi gibi işlenir: yeniden tabanlanır ve X(15, 1) = 0.
- `mpc/ayarlar_B.m`: `oB.sicak_yontem = 'referans'` (varsayılan değişmedi).
- `mpc/mpc_simule_B.m`: `sicak_baslangic`'e `oB.sicak_yontem` geçiriliyor. Alan yoksa ya da boşsa `'referans'` kullanılıyor.
- `mpc/testler/test_sapma_sonum.m` (yeni): birim testler B1 ve B2, 4 senaryo × (B periyodik, B olay) `'sapma_sonum'` ile, kontroller (1)–(4), karşılaştırma tablosu, yeniden planlama kayıtları (İP-2 ile yan yana) ve ν retlerinin sayımı. Önbellek `mpc/sonuclar/sapma_sonum/` (`yeniden` bayrağı). Çıktılar: `mpc/sonuclar/sapma_sonum_olcutler.csv` ve `mpc/sonuclar/sapma_sonum.mat` (`T`, `sims`, `s_old`, `unit`). Log: `mpc/sonuclar/test_sapma_sonum_log.txt`.

### Kararlar ve varsayımlar
- **Varsayım (B1'in biçimi):** İş paketindeki B1 koşulları kendi içinde iki yerde çelişiyor, bu yüzden yazıldığı gibi sağlanamıyor:
  - "X(:,1) == x_simdi (tam)" ile "y eskisi gibi, X(15,1) = 0" birlikte sağlanamaz, çünkü ölçülen x(15) = 1.789e-01.
  - "X(1:14,K) == referans (tam)" ile "k = 2..K için kuaterniyonu normalize et" birlikte sağlanamaz, çünkü eski planın son düğümündeki kuaterniyon tam birim değil (|q_K| − 1 = 4.582e-11).

  Kod formülü yazıldığı gibi uyguluyor. B1 bu iki kuralla tutarlı ve yine tam eşitlik isteyen biçimde kontrol edildi:
  - 1. düğüm: X(1:14,1) == x_şimdi(1:14), X(15,1) == 0 ve X(:,1) `'referans'` ile aynı;
  - K. düğüm: kuaterniyon dışındaki durumlar `'referans'` ile tam eşit, kuaterniyon q_ref,K/‖q_ref,K‖ ile tam eşit.
- **Varsayım:** B2'de ν, `plan_kabul`'deki gibi X(1:14, 2:K) − integrate_multiple(X, U, σ). Planlayıcı parametrelerinin zaman alanları `scp_planla`'daki gibi ilk tahminin σ'sından ayarlandı.
- Kontrol (2) için `'referans'` koşusu önbelleğe alındı: `sapma_sonum/2_baslangic_hatasi_periodic_referans.mat`.
- Planlama süreleri duvar saati süresidir; İP-2'deki gibi ~%10–15'lik farklar anlamlı sayılmamalı.

### Test sonuçları (`test_sapma_sonum.m`, hepsi geçti)
**Birim testler** (senaryo 2, t = 2 s; ölçülen durum taban A koşusunun 21. adımı; referans ilk plan):
- Varsayılan çağrı `'referans'` ile birebir aynı ilk tahmini veriyor.
- **B1** ✔: 1. düğüm koşulları sağlanıyor; K. düğüm normalize kuaterniyon dışında `'referans'` ile aynı (max|X(1:14,K) − referans| = 4.582e-11 ve bu fark tamamen |q_K| − 1'den geliyor); k = 2..K için max|‖q_k‖ − 1| = 1.110e-16. tn, U ve σ iki yöntemde aynı.
- **B2** ✔: max|ν| `'referans'`ta 1.874e-02, `'sapma_sonum'`da 1.173e-02 (küçük). **Ama toplam Σ|ν| 8.667e-02'den 2.005e-01'e çıkıyor.** `'referans'`ta kusur yalnızca 1. aralıkta, `'sapma_sonum'` ise onu bütün aralıklara yayıyor:

| aralık k | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| referans max\|ν\| | 1.87e-02 | 2.52e-07 | 1.10e-07 | 1.24e-08 | 1.08e-08 | 1.32e-08 | 1.92e-08 | 4.34e-09 | 1.02e-08 | 1.33e-08 | 3.44e-10 | 1.96e-09 | 5.60e-11 | 1.56e-10 |
| sapma_sonum max\|ν\| | 4.71e-03 | 4.67e-03 | 1.07e-02 | 1.17e-02 | 8.65e-03 | 5.14e-03 | 3.47e-03 | 4.99e-03 | 5.44e-03 | 4.15e-03 | 3.13e-03 | 2.34e-03 | 8.02e-04 | 8.24e-04 |

**Kontroller:**
1. Birim testler B1 ve B2 geçti. ✔
2. **Eski yöntem korunuyor:** senaryo 2, B periyodik, `'referans'`: İP-2 kaydıyla max|Δx| = 0, 8/9 kabul (İP-2: 8/9). ✔
3. Yeni koşularda kabul edilen planların hepsinde `cozucu_ok`, ν < 1e-5, ν_y < 1e-3, ihlal < 1e-5. ✔
4. **Senaryo 1:** periyodikte İP-2'den farklı (max|Δx| = 1.495e-03; 8/9 → 3/9 kabul). Olayda yeniden planlama yok, max|Δx| = 0. Bozucu yokken ölçülen sapma küçük, ama `'sapma_sonum'` ilk tahmini planlayıcıyı farklı bir noktaya götürüyor. t ≥ 8 s'deki planlar ihlal 1.0e-05–1.5e-05 ile (eşik 1e-5) `stall` durmasıyla reddediliyor.

### Karşılaştırma tablosu (temas anında; "İP-2" = ν_y tol 1e-3 + `'referans'`, "İP-3" = ν_y tol 1e-3 + `'sapma_sonum'`)

| Senaryo | Yöntem | kabul/deneme | e_pos [m] | e_vel [m/s] | v_dikey [m/s] | v_yatay [m/s] | y_f | max\|ΔT\| [MN] | max gimbal hızı [°/s] | planlama ort. [s] | planlama en uzun [s] | t_son [s] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 bozucu yok | A (taban) | – | 0.0006 | 0.0007 | −5.0000 | 0.0007 | 0.00082 | 0.0773 | 19.0594 | – | – | 22.6547 |
| 1 bozucu yok | B periyodik İP-2 | 8/9 | 0.0003 | 0.0013 | −4.9999 | 0.0013 | 0.00094 | 0.2238 | 33.2469 | 5.46 | 15.33 | 22.5447 |
| 1 bozucu yok | B periyodik İP-3 | 3/9 | 0.0022 | 0.0023 | −5.0001 | 0.0023 | 0.00094 | 0.2164 | 33.4412 | 5.50 | 12.44 | 22.5355 |
| 1 bozucu yok | B olay İP-2 | 0/0 | 0.0006 | 0.0007 | −5.0000 | 0.0007 | 0.00082 | 0.0773 | 19.0594 | – | – | 22.6547 |
| 1 bozucu yok | B olay İP-3 | 0/0 | 0.0006 | 0.0007 | −5.0000 | 0.0007 | 0.00082 | 0.0773 | 19.0594 | – | – | 22.6547 |
| 2 başlangıç hatası | A (taban) | – | 6.7323 | 0.2718 | −5.1012 | 0.2522 | 0.20217 | 0.0877 | 36.7661 | – | – | 22.6487 |
| 2 başlangıç hatası | B periyodik İP-2 | 8/9 | 0.0007 | 0.0007 | −4.9999 | 0.0007 | 0.18023 | 0.2123 | 36.7661 | 6.65 | 16.10 | 22.6620 |
| 2 başlangıç hatası | B periyodik İP-3 | 1/9 | 0.0029 | 0.0060 | −5.0060 | 0.0003 | 0.18090 | 0.2288 | 36.7661 | 6.70 | 15.41 | 22.6633 |
| 2 başlangıç hatası | B olay İP-2 | 1/1 | 0.0005 | 0.0002 | −4.9999 | 0.0002 | 0.18020 | 0.2123 | 36.7661 | 11.50 | 11.50 | 22.7204 |
| 2 başlangıç hatası | B olay İP-3 | 1/2 | 0.0029 | 0.0060 | −5.0060 | 0.0003 | 0.18090 | 0.2288 | 36.7661 | 13.45 | 14.88 | 22.6633 |
| 3 rüzgâr | A (taban) | – | 81.9240 | 11.7240 | −10.8194 | 10.1778 | 64.232 | 0.1172 | 21.2833 | – | – | 22.2320 |
| 3 rüzgâr | B periyodik İP-2 | 2/9 | 73.1786 | 11.1408 | −11.1703 | 9.2761 | 47.113 | 0.1323 | 28.7525 | 12.05 | 14.58 | 22.1487 |
| 3 rüzgâr | B periyodik İP-3 | 2/9 | 72.6707 | 10.8626 | −11.0187 | 9.0427 | 45.532 | 0.2145 | 30.9921 | 13.44 | 18.87 | 22.1346 |
| 3 rüzgâr | B olay İP-2 | 1/8 | 74.4670 | 11.2428 | −11.0897 | 9.4507 | 49.211 | 0.4938 | 32.8266 | 11.62 | 13.95 | 22.1456 |
| 3 rüzgâr | B olay İP-3 | 1/8 | 71.9611 | 11.1132 | −11.2390 | 9.1967 | 44.468 | 0.8196 | 36.7803 | 10.72 | 15.59 | 22.1674 |
| 4 ikisi | A (taban) | – | 86.7639 | 12.2484 | −10.8846 | 10.7422 | 76.215 | 0.1226 | 32.3473 | – | – | 22.2314 |
| 4 ikisi | B periyodik İP-2 | 1/9 | 80.8006 | 12.1737 | −11.4715 | 10.3110 | 63.373 | 0.2196 | 32.3473 | 11.88 | 14.86 | 22.2542 |
| 4 ikisi | B periyodik İP-3 | 1/9 | 81.1037 | 12.3307 | −11.6557 | 10.3802 | 63.904 | 0.1915 | 32.3473 | 15.03 | 24.19 | 22.2865 |
| 4 ikisi | B olay İP-2 | 1/8 | 80.8006 | 12.1737 | −11.4715 | 10.3110 | 63.373 | 0.2196 | 32.3473 | 12.46 | 15.66 | 22.2542 |
| 4 ikisi | B olay İP-3 | 1/8 | 81.1037 | 12.3307 | −11.6557 | 10.3802 | 63.904 | 0.1915 | 32.3473 | 12.64 | 19.39 | 22.2865 |

İP-3 koşularının hepsinde temas var; yalnızca senaryo 1 olay koşusunda temas yok (h_son = 9.4e-07, ölçekli).

**ν ≥ 1e-5 ile reddedilen plan sayısı (İP-2 → İP-3):** senaryo 1: periyodik 1 → 1, olay 0 → 0; senaryo 2: periyodik 1 → 2, olay 0 → 1; senaryo 3: periyodik 7 → 7, olay 7 → 7; senaryo 4: periyodik 8 → 8, olay 7 → 7.

### Yeniden planlama kayıtları (her hücre: İP-2 / İP-3)

**Senaryo 2, B periyodik** (İP-2 8/9, İP-3 1/9)

| t [s] | kabul | ν | ν_y | ihlal | tur | durma | planlama [s] |
|---|---|---|---|---|---|---|---|
| 2.00 | 1 / 0 | 1.36e-07 / 1.52e-05 | 1.96e-04 / 1.54e-04 | 0 / 0 | 10 / 10 | dJ / dJ | 11.60 / 12.53 |
| 4.00 | 1 / 1 | 4.42e-07 / 6.94e-07 | 1.02e-04 / 5.81e-04 | 0 / 0 | 15 / 13 | dJ / dJ | 16.10 / 15.41 |
| 6.00 | 1 / 0 | 2.10e-08 / 2.58e-08 | 4.63e-06 / 9.11e-08 | 6.6e-06 / 2.7e-04 | 3 / 3 | stall / stall | 5.25 / 2.75 |
| 8.00 | 1 / 0 | 2.10e-08 / 6.82e-08 | 4.63e-06 / 9.15e-08 | 6.6e-06 / 7.6e-05 | 3 / 3 | stall / stall | 5.21 / 3.71 |
| 10.00 | 1 / 0 | 5.29e-08 / 4.63e-08 | 4.63e-06 / 9.08e-08 | 6.6e-06 / 7.6e-05 | 3 / 3 | stall / stall | 5.22 / 3.77 |
| 12.00 | 0 / 0 | 1.25e-05 / 3.75e-05 | 9.03e-05 / 2.92e-05 | 0 / 0 | 7 / 8 | dJ / dJ | 7.86 / 11.21 |
| 14.00 | 1 / 0 | 2.67e-08 / 1.88e-08 | 1.90e-06 / 9.43e-09 | 6.7e-06 / 2.2e-05 | 3 / 3 | stall / stall | 4.71 / 4.38 |
| 16.00 | 1 / 0 | 8.67e-08 / 1.54e-08 | 1.51e-07 / 9.43e-09 | 0 / 2.2e-05 | 1 / 3 | dJ / stall | 2.15 / 3.21 |
| 18.00 | 1 / 0 | 1.01e-07 / 1.25e-08 | 1.73e-07 / 3.31e-09 | 0 / 2.2e-05 | 1 / 3 | dJ / stall | 1.73 / 3.29 |

**Senaryo 2, B olay** (İP-2 1/1, İP-3 1/2): İP-3'te t = 2.00 s planı ν = 1.52e-05 ile reddediliyor (10 tur, dJ, 12.03 s), t = 4.00 s planı kabul ediliyor (ν = 6.94e-07, ν_y = 5.81e-04, 13 tur, dJ, 14.88 s). İP-2'de t = 2.00 s planı kabul edilmişti (ν = 1.36e-07).

**Senaryo 3, B periyodik** (2/9 / 2/9)

| t [s] | kabul | ν | ν_y | ihlal | tur | durma | planlama [s] |
|---|---|---|---|---|---|---|---|
| 2.00 | 1 / 1 | 3.06e-07 / 3.01e-07 | 1.91e-05 / 1.60e-05 | 0 / 0 | 11 / 10 | dJ / stall | 11.97 / 13.85 |
| 4.00 | 1 / 1 | 3.76e-07 / 8.17e-07 | 4.52e-05 / 3.34e-05 | 0 / 0 | 13 / 14 | dJ / dJ | 14.58 / 16.46 |
| 6.00 | 0 / 0 | 3.85e-03 / 3.50e-03 | 2.72e-05 / 3.91e-05 | 0 / 0 | 12 / 11 | stall / alg1 | 13.79 / 15.48 |
| 8.00 | 0 / 0 | 7.97e-03 / 7.63e-03 | 1.75e-04 / 1.15e-03 | 0 / 0 | 10 / 7 | dJ / dJ | 10.90 / 8.95 |
| 10.00 | 0 / 0 | 9.83e-03 / 9.34e-03 | 5.40e-05 / 1.22e-04 | 0 / 0 | 12 / 12 | dJ / dJ | 13.57 / 15.78 |
| 12.00 | 0 / 0 | 1.51e-02 / 1.36e-02 | 1.83e-04 / 5.18e-04 | 0 / 0 | 10 / 16 | dJ / alg1 | 12.46 / 18.87 |
| 14.00 | 0 / 0 | 2.86e-02 / 1.95e-02 | 2.68e-02 / 4.43e-02 | 0 / 0 | 7 / 6 | alg1 / alg1 | 10.87 / 10.10 |
| 16.00 | 0 / 0 | 4.87e-02 / 4.77e-02 | 1.23e-02 / 4.75e-02 | 0 / 0 | 7 / 7 | alg1 / alg1 | 9.89 / 10.03 |
| 18.00 | 0 / 0 | 6.27e-02 / 5.84e-02 | 4.65e-01 / 4.45e-01 | 0 / 0 | 7 / 8 | alg1 / alg1 | 10.43 / 11.41 |

**Senaryo 3, B olay** (1/8 / 1/8)

| t [s] | kabul | ν | ν_y | ihlal | tur | durma | planlama [s] |
|---|---|---|---|---|---|---|---|
| 3.80 | 1 / 1 | 2.72e-07 / 1.06e-06 | 6.01e-05 / 9.41e-05 | 0 / 0 | 13 / 13 | dJ / dJ | 13.23 / 15.59 |
| 6.80 | 0 / 0 | 5.96e-03 / 5.06e-03 | 8.67e-05 / 1.05e-04 | 0 / 0 | 10 / 10 | dJ / dJ | 10.59 / 12.38 |
| 8.80 | 0 / 0 | 7.92e-03 / 7.68e-03 | 2.64e-04 / 1.05e-04 | 0 / 0 | 12 / 8 | dJ / dJ | 11.86 / 11.18 |
| 10.80 | 0 / 0 | 1.22e-02 / 1.06e-02 | 7.25e-05 / 3.04e-04 | 0 / 0 | 13 / 10 | dJ / dJ | 13.95 / 11.54 |
| 12.80 | 0 / 0 | 1.37e-02 / 1.43e-02 | 6.46e-03 / 5.51e-03 | 0 / 0 | 6 / 5 | alg1 / alg1 | 9.27 / 9.24 |
| 14.80 | 0 / 0 | 3.70e-02 / 1.95e-02 | 2.72e-03 / 1.17e-01 | 0 / 0 | 9 / 3 | alg1 / alg1 | 11.55 / 6.82 |
| 16.80 | 0 / 0 | 5.31e-02 / 3.05e-02 | 7.98e-03 / 1.76e-01 | 0 / 0 | 10 / 4 | alg1 / alg1 | 12.34 / 7.52 |
| 18.80 | 0 / 0 | 7.30e-02 / 6.89e-02 | 8.96e-01 / 8.03e-01 | 0 / 0 | 8 / 8 | alg1 / alg1 | 10.15 / 11.48 |

**Senaryo 4, B periyodik** (1/9 / 1/9)

| t [s] | kabul | ν | ν_y | ihlal | tur | durma | planlama [s] |
|---|---|---|---|---|---|---|---|
| 2.00 | 1 / 1 | 2.17e-06 / 1.60e-06 | 5.13e-04 / 2.27e-04 | 0 / 0 | 10 / 14 | dJ / alg1 | 11.61 / 17.22 |
| 4.00 | 0 / 0 | 8.70e-05 / 3.16e-04 | 1.87e-04 / 6.39e-05 | 0 / 0 | 14 / 20 | dJ / dJ | 14.43 / 24.19 |
| 6.00 | 0 / 0 | 4.18e-03 / 3.10e-03 | 6.81e-05 / 5.84e-05 | 0 / 0 | 9 / 15 | dJ / dJ | 9.72 / 17.69 |
| 8.00 | 0 / 0 | 8.48e-03 / 8.19e-03 | 2.97e-05 / 3.27e-04 | 0 / 0 | 13 / 11 | dJ / dJ | 14.86 / 12.46 |
| 10.00 | 0 / 0 | 1.06e-02 / 1.01e-02 | 2.10e-05 / 3.41e-04 | 0 / 0 | 13 / 10 | dJ / dJ | 12.71 / 12.35 |
| 12.00 | 0 / 0 | 1.64e-02 / 1.53e-02 | 3.38e-04 / 3.89e-04 | 0 / 0 | 11 / 16 | alg1 / stall | 13.53 / 20.70 |
| 14.00 | 0 / 0 | 3.23e-02 / 1.96e-02 | 3.52e-02 / 2.57e-02 | 0 / 0 | 9 / 6 | alg1 / alg1 | 12.26 / 9.58 |
| 16.00 | 0 / 0 | 4.09e-02 / 4.39e-02 | 1.52e-02 / 1.87e-02 | 0 / 0 | 5 / 8 | alg1 / alg1 | 7.65 / 11.25 |
| 18.00 | 0 / 0 | 6.76e-02 / 6.29e-02 | 6.38e-01 / 4.69e-01 | 0 / 0 | 7 / 7 | alg1 / alg1 | 10.17 / 9.80 |

**Senaryo 4, B olay** (1/8 / 1/8). İP-3'te olay zamanları kaydı: 5.90, 7.90, … s.

| İP-2 t [s] | kabul | ν | ν_y | tur | durma | planlama [s] | İP-3 t [s] | kabul | ν | ν_y | tur | durma | planlama [s] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 2.00 | 1 | 2.17e-06 | 5.13e-04 | 10 | dJ | 11.49 | 2.00 | 1 | 1.60e-06 | 2.27e-04 | 14 | alg1 | 19.39 |
| 6.00 | 0 | 4.18e-03 | 6.81e-05 | 9 | dJ | 9.80 | 5.90 | 0 | 2.79e-03 | 6.30e-05 | 14 | dJ | 18.03 |
| 8.00 | 0 | 8.48e-03 | 2.97e-05 | 13 | dJ | 15.66 | 7.90 | 0 | 8.58e-03 | 7.76e-05 | 11 | dJ | 13.37 |
| 10.00 | 0 | 1.06e-02 | 2.10e-05 | 13 | dJ | 14.29 | 9.90 | 0 | 9.80e-03 | 2.02e-04 | 10 | dJ | 13.04 |
| 12.00 | 0 | 1.64e-02 | 3.38e-04 | 11 | alg1 | 15.54 | 11.90 | 0 | 1.41e-02 | 1.97e-03 | 5 | alg1 | 8.41 |
| 14.00 | 0 | 3.23e-02 | 3.52e-02 | 9 | alg1 | 13.72 | 13.90 | 0 | 1.43e-02 | 3.32e-02 | 6 | alg1 | 9.29 |
| 16.00 | 0 | 4.09e-02 | 1.52e-02 | 5 | alg1 | 8.26 | 15.90 | 0 | 4.67e-02 | 4.64e-02 | 6 | alg1 | 9.24 |
| 18.00 | 0 | 6.76e-02 | 6.38e-01 | 7 | alg1 | 10.95 | 17.90 | 0 | 5.63e-02 | 3.96e-01 | 7 | alg1 | 10.36 |

Bu koşularda bütün ihlal değerleri 0.

### Yorum
- **Asıl soru, yani fiziksel ν retleri azaldı mı: hayır.** Rüzgârlı senaryolarda t ≥ 4–6 s'deki planlar yine ν ≈ 3e-03 … 7e-02 ile reddediliyor; ret sayıları aynı ve ν aynı zaman noktalarında aynı büyüklükte kalıyor (örneğin senaryo 4 periyodik, t = 8 s: 8.48e-03 → 8.19e-03; t = 4 s'de ise 8.70e-05 → 3.16e-04 ile kötüleşiyor). Demek ki bu retlerin nedeni ilk tahmindeki sıçrama değil. Sıcak başlangıçtan bağımsız bir neden var: SCP, rüzgârı görmeyen modelle 15 düğümde dinamik olarak tutarlı bir plan bulamadan duruyor (dJ / alg1).
- **Bedel:** Sapmayı doğrusal olarak yaymak dinamiğe uymuyor. İlk tahminin toplam kusuru 2.3 kat artıyor (Σ|ν| 8.67e-02 → 2.01e-01). Senaryo 2'de planlayıcı t = 2 s'de ν = 1.52e-05'te (eşik 1e-5) kalıyor. Sonraki planlar `stall` ile ihlal 2.2e-05–2.7e-04 düzeyinde bitiyor ve reddediliyor. Sonuçta e_pos 0.0007 m'den 0.0029 m'ye, dikey hız −4.9999'dan −5.0060 m/s'ye kötüleşiyor. Senaryo 3'teki küçük e_pos kazancına max|ΔT| artışı eşlik ediyor (olay: 0.4938 → 0.8196 MN).

**Sunum için tek cümle:** Sapma sönümlü sıcak başlangıç eklendi → ilk tahminin en büyük dinamik kusuru 1.87e-02'den 1.17e-02'ye indi, ama toplam kusur 8.67e-02'den 2.01e-01'e çıktı. Rüzgârlı senaryolarda kabul sayısı değişmedi (senaryo 4'te 1/9 ve 1/8). Başlangıç hatasında kabul 8/9'dan 1/9'a düştü, e_pos 0.0007 m'den 0.0029 m'ye çıktı.

### Açık sorular
- **Varsayılan `'sapma_sonum'` olsun mu? Önerilmez.** Kabul sayısı hiçbir senaryoda artmadı, senaryo 2 belirgin biçimde kötüleşti, rüzgârlı senaryolarda ν retleri aynı kaldı. Varsayılan `'referans'` olarak kaldı.
- B1'in yukarıdaki biçimde yorumlanması (y'nin yeniden tabanlanması ve son düğümde kuaterniyonun normalize edilmesi) uygun mu?
- Rüzgârlı senaryolarda ν retlerinin nedeni sıcak başlangıç değil. Sıradaki deneme D4 mü (ölçülen durumdan eski girdilerle uçurma), yoksa D2 / D3 mü? Kullanıcının kararı bekleniyor.
- Senaryo 2 ve 1'de birçok ret ihlalin 1e-5 eşiğinin hemen üstünde (1.0e-05–2.7e-04) kalmasından, `stall` ile bitiyor. İP-2'de aynı planlar 6.6e-06 ile eşiğin altındaydı. Bu eşiğin hassasiyeti ayrıca konuşulmalı mı?
