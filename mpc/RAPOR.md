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
