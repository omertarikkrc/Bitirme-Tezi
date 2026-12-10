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
