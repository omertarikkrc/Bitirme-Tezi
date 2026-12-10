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
