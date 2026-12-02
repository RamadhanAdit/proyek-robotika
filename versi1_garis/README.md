# Kode Simulasi Kinematika Robot Differential-Drive (Kelompok 1)

## Persiapan
```bash
pip install numpy matplotlib
```
(Atau jalankan di Google Colab: unggah folder `versi1_garis`, lalu `%cd versi1_garis`.)

## Struktur
```
kode/
└── versi1_garis/              # Versi 1: grafik garis saja
    ├── kinematika.py          # MODEL: FK, IK, saturasi, integrasi pose, simulator
    ├── tahap2_mode_gerak.py   # Tahap 2: mode gerak + efek batas kecepatan roda
    └── hasil/tahap2/          # grafik (.png) dan tabel (.csv) hasil Tahap 2
```

## Menjalankan Tahap 2
```bash
cd versi1_garis
python tahap2_mode_gerak.py
```

## Isi `kinematika.py` (hubungan dengan rumus Tahap 1)
| Fungsi | Rumus |
|---|---|
| `matriks_Jw(r, L)` | Jw = [[r/2, r/2], [r/L, −r/L]]  (pers. 5) |
| `matriks_Jw_inv(r, L)` | Jw⁻¹ = [[1/r, L/2r], [1/r, −L/2r]]  (pers. 10) |
| `forward_kinematics` | [v, ω] = Jw · [φ̇R, φ̇L] |
| `inverse_kinematics` | [φ̇R, φ̇L] = Jw⁻¹ · [v, ω] |
| `saturasi` | batas \|φ̇\| ≤ φ̇max: `clip` (per roda) atau `skala` (rasio tetap) |
| `langkah_pose` | integrasi eksak (pers. 13) |
| `simulasi` | alur per langkah: (perintah → IK) → saturasi → FK → integrasi pose |

Parameter nominal: r = 0,05 m; L = 0,30 m; φ̇max = 10 rad/s. Ubah di bagian atas `kinematika.py`.

## Mode gerak di Tahap 2
| Mode | Input | Keterangan |
|---|---|---|
| Lurus | roda (6, 6) rad/s | FK langsung |
| Putar di tempat | roda (4, −4) | FK langsung |
| Belok melingkar | roda (8, 4) | FK langsung, R = 0,45 m |
| Lintasan S | roda 6 ± 2 sin(2πt/10) | FK langsung |
| Angka 8 | perintah v = 0,25 m/s, ω = ±0,625 rad/s | lewat IK |
| Persegi 1 m | maju 0,25 m/s 4 s, lalu putar 90° 2 s, ×4 | lewat IK |

## Efek batas kecepatan roda
Perintah v* = 0,45 m/s, ω* = 1,5 rad/s → IK memberi φ̇R = 13,5 rad/s (melebihi batas 10).
- **Clipping**: φ̇R dipotong jadi 10, φ̇L tetap 4,5 → rasio roda berubah, jari-jari belok membesar dari 0,30 m menjadi 0,395 m (lintasan melenceng).
- **Penskalaan**: kedua roda dikali 10/13,5 → (10; 3,33) → jari-jari tetap 0,30 m, robot hanya lebih lambat (lintasan sama, tertinggal di belakang).
