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
    ├── tahap3_konsistensi.py  # Tahap 3: uji konsistensi forward-inverse
    ├── tahap4_sensitivitas.py # Tahap 4: sensitivitas r dan L ±10%
    └── hasil/tahap2..tahap4/  # grafik (.png) dan tabel (.csv) tiap tahap
versi2_robot/                  # Versi 2: animasi robot bergerak
    ├── kinematika.py          # SALINAN SAMA PERSIS dengan versi1 (model yang sama)
    ├── gambar_robot.py        # cara menggambar robot (badan, roda, caster, panah, ICR)
    ├── animasi_mode_gerak.py  # animasi 6 mode gerak + panel info
    ├── animasi_perbandingan.py# beberapa robot sekaligus: sensitivitas r/L & batas roda
    └── hasil/animasi/         # file GIF/MP4 hasil simpan
```

## Menjalankan
```bash
cd versi1_garis
python tahap2_mode_gerak.py
python tahap3_konsistensi.py
python tahap4_sensitivitas.py
```
Kedua file `kinematika.py` dan `tahapX_....py` harus berada di folder yang sama.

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

## Tahap 3: uji konsistensi forward-inverse
| Uji | Cara | Hasil |
|---|---|---|
| 1. Matriks | hitung Jw·Jw⁻¹ dan Jw⁻¹·Jw | = I, selisih ≈ 2×10⁻¹⁶ |
| 2. Kecepatan | (v*, ω*) → IK → [saturasi] → FK, 9 kasus + 100.000 kasus acak + peta di bidang (v*, ω*) | tanpa batas: error ≤ 2×10⁻¹⁵ (nol secara numerik); dengan batas: error hanya muncul di luar "belah ketupat" daerah layak |
| 3. Lintasan | angka 8 hasil IK → FK dibandingkan dengan integrasi langsung (v*, ω*) | normal: error posisi ≈ 10⁻¹⁶ m; cepat (roda 13,5 > 10 rad/s): melenceng 0,87 m (skala) s.d. 1,49 m (clip) |

Daerah layak: |v ± (L/2)ω| ≤ r·φ̇max, yaitu |v| ≤ 0,5 m/s dan |ω| ≤ 3,33 rad/s di titik-titik sudutnya.

## Tahap 4: sensitivitas r dan L ±10%
Skenario: controller (IK) memakai r, L nominal; robot asli punya r atau L yang berubah −10, −5, 0, +5, +10 %.

| Besaran | Pengaruh r | Pengaruh L |
|---|---|---|
| v | sebanding: r ±10% → v ±10% | tidak berpengaruh |
| ω | sebanding: r ±10% → ω ±10% | berbanding terbalik: L +10% → ω −9,09%; L −10% → ω +11,1% |
| Lurus 2 m (error posisi akhir) | 20 cm (hanya jarak tempuh) | 0 |
| Lingkaran R = 0,4 m | 24,7 cm, θ ±36° (jari-jari tetap, sudut tempuh berubah) | 24,6–24,8 cm, θ +40°/−32,7° (jari-jari berubah) |
| Persegi 1 m | 42,8–44,7 cm, θ ±36° | 43,0–44,6 cm, θ +40°/−32,7° |

Error menumpuk seiring waktu (persegi 3 putaran: > 1 m). Bila r dan L berubah dengan % yang sama, r/L tetap sehingga ω tidak berubah.

## Versi 2: animasi robot
```bash
cd versi2_robot
python animasi_mode_gerak.py                 # muncul menu, pilih nomor mode
python animasi_mode_gerak.py persegi         # langsung tampilkan mode persegi
python animasi_mode_gerak.py angka8 --simpan gif
python animasi_mode_gerak.py semua --simpan gif   # simpan semua (± 1-2 menit per mode)

python animasi_perbandingan.py               # menu: sens_r, sens_L, saturasi
python animasi_perbandingan.py sens_L --simpan gif
```
- `--simpan gif` tidak butuh apa-apa tambahan; `--simpan mp4` butuh **ffmpeg** (Windows: `winget install ffmpeg`). MP4 jauh lebih kecil ukurannya.
- Arti gambar: panah oranye = kecepatan roda kanan vR, panah ungu = roda kiri vL, tanda x merah = ICR (pusat putar sesaat), segitiga putih = arah hadap robot, lingkaran putih = caster (depan).
- Kecepatan animasi = waktu nyata (20 fps). Ubah `LANGKAH_FRAME`/`FPS` di bagian atas file untuk mempercepat/memperlambat.
