"""
tahap2_mode_gerak.py   (VERSI 1 - garis saja)
=============================================
Tahap 2: Simulasi berbagai mode gerak robot differential-drive
dengan batas kecepatan roda.

Yang dihasilkan (folder hasil/tahap2/):
  1. lintasan_semua_mode.png     : lintasan x-y untuk 6 mode gerak
  2. waktu_<mode>.png            : x, y, θ, dan kecepatan roda terhadap waktu
  3. efek_batas_kecepatan.png    : perbandingan tanpa batas vs clipping vs skala
  4. ringkasan_mode.csv          : pose akhir tiap mode
  5. ringkasan_saturasi.csv      : v, ω, R untuk tiap metode saturasi

Cara menjalankan:  python tahap2_mode_gerak.py
"""

import os
import sys
import csv
import numpy as np
import matplotlib.pyplot as plt

import kinematika as km

# Terminal Windows (PowerShell/CMD) sering memakai encoding cp1252 yang tidak
# mengenal huruf Yunani/simbol matematika. Baris ini memaksa output terminal
# memakai UTF-8; karakter yang tetap tidak bisa ditampilkan diganti '?'.
try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except AttributeError:   # Python lama / lingkungan tertentu
    pass

# ---------------------------------------------------------------------------
# Pengaturan umum
# ---------------------------------------------------------------------------
FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hasil", "tahap2")
os.makedirs(FOLDER, exist_ok=True)

DT = 0.01                      # langkah waktu simulasi [s]
r, L = km.R_NOMINAL, km.L_NOMINAL
PHI_MAX = km.PHI_MAX

# Warna (palet kategori yang ramah buta warna) dan gaya grafik
BIRU, ORANYE, HIJAU_TOSKA, KUNING, MAGENTA, HIJAU = (
    "#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17")
ABU = "#666666"
plt.rcParams.update({
    "figure.dpi": 110, "savefig.dpi": 150, "font.size": 10,
    "axes.edgecolor": "#bbbbbb", "axes.labelcolor": "#191919",
    "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.8,
    "xtick.color": ABU, "ytick.color": ABU, "lines.linewidth": 2,
    "axes.spines.top": False, "axes.spines.right": False,
})


# ===========================================================================
# BAGIAN A. DEFINISI MODE GERAK
# ===========================================================================
# Tiap mode punya: nama, jenis profil ('roda' atau 'perintah'), fungsi
# profil terhadap waktu, dan durasi T.

# --- Mode dasar: kecepatan roda diberikan langsung (uji FK) ---------------
def profil_lurus(t):          # φ̇R = φ̇L  -> lurus
    return 6.0, 6.0

def profil_putar(t):          # φ̇R = -φ̇L -> putar di tempat
    return 4.0, -4.0

def profil_belok(t):          # φ̇R ≠ φ̇L -> busur lingkaran
    return 8.0, 4.0

def profil_S(t):              # selisih roda berubah sinus -> lintasan S
    d = 2.0 * np.sin(2 * np.pi * t / 10.0)
    return 6.0 + d, 6.0 - d

# --- Mode kombinasi: perintah (v*, ω*) lalu IK (uji IK) -------------------
# Angka 8: dua lingkaran berjari-jari R8, lingkaran kiri lalu lingkaran kanan
V8, R8 = 0.25, 0.40
W8 = V8 / R8                              # ω = v / R
T_LINGKARAN = 2 * np.pi / W8              # waktu satu putaran penuh

def profil_angka8(t):
    return (V8, W8) if t < T_LINGKARAN else (V8, -W8)

# Persegi: maju 1 m, putar di tempat 90°, diulang 4 kali
SISI, V_MAJU, W_PUTAR = 1.0, 0.25, np.pi / 4
T_MAJU = SISI / V_MAJU                    # 4 s
T_PUTAR = (np.pi / 2) / W_PUTAR           # 2 s
T_SEGMEN = T_MAJU + T_PUTAR

def profil_persegi(t):
    t_dalam = t % T_SEGMEN
    return (V_MAJU, 0.0) if t_dalam < T_MAJU - 1e-9 else (0.0, W_PUTAR)

MODE = [
    # (judul grafik,                                  nama tabel (teks ASCII biasa),  kunci,     jenis,      profil,         T)
    (r"Lurus  ($\dot\varphi_R=\dot\varphi_L=6$)",       "Lurus (6, 6)",                 "lurus",   "roda",     profil_lurus,   10.0),
    ("Putar di tempat  (4, −4)",                    "Putar di tempat (4, -4)",      "putar",   "roda",     profil_putar,   10.0),
    ("Belok melingkar  (8, 4)",                     "Belok melingkar (8, 4)",       "belok",   "roda",     profil_belok,   10.0),
    ("Lintasan S  (6 ± 2 sin)",                     "Lintasan S (6 +/- 2 sin)",     "S",       "roda",     profil_S,       10.0),
    ("Angka 8  (IK, R = 0,4 m)",                    "Angka 8 (IK, R = 0.4 m)",      "angka8",  "perintah", profil_angka8,  2 * T_LINGKARAN),
    ("Persegi 1 m  (IK)",                           "Persegi 1 m (IK)",             "persegi", "perintah", profil_persegi, 4 * T_SEGMEN),
]
# Catatan: judul grafik boleh memakai simbol khusus (φ̇, −, ±) karena digambar
# oleh matplotlib. Nama tabel sengaja hanya huruf ASCII biasa supaya aman
# dicetak di terminal Windows dan ditulis ke file CSV.


# ===========================================================================
# BAGIAN B. FUNGSI BANTU GAMBAR
# ===========================================================================
def gambar_panah_arah(ax, hasil, jumlah=8, warna=ABU, panjang=None):
    """Menggambar panah kecil arah hadap robot (θ) di beberapa titik."""
    x, y, th = hasil["x"], hasil["y"], hasil["theta"]
    if max(np.ptp(x), np.ptp(y)) < 1e-6:   # robot tidak berpindah (putar di tempat)
        return
    if panjang is None:
        rentang = max(np.ptp(x), np.ptp(y), 0.3)
        panjang = 0.07 * rentang
    idx = np.linspace(0, len(x) - 1, jumlah).astype(int)
    for i in idx:
        ax.annotate("", xy=(x[i] + panjang * np.cos(th[i]), y[i] + panjang * np.sin(th[i])),
                    xytext=(x[i], y[i]),
                    arrowprops=dict(arrowstyle="-|>", color=warna, lw=1.2))


def gambar_lintasan(ax, hasil, judul, warna):
    ax.plot(hasil["x"], hasil["y"], color=warna, label="lintasan")
    gambar_panah_arah(ax, hasil)
    ax.plot(hasil["x"][0], hasil["y"][0], "o", color="#191919", ms=7, label="awal")
    ax.plot(hasil["x"][-1], hasil["y"][-1], "s", color=warna, ms=7,
            markeredgecolor="white", label="akhir")
    ax.set_title(judul, fontsize=10, loc="left")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_aspect("equal", adjustable="datalim")


# ===========================================================================
# BAGIAN C. SIMULASI SEMUA MODE
# ===========================================================================
def jalankan_mode():
    warna_mode = [BIRU, ORANYE, HIJAU_TOSKA, MAGENTA, HIJAU, KUNING]
    hasil_semua = {}

    fig, axs = plt.subplots(2, 3, figsize=(14, 8.5))
    for (judul, nama, kunci, jenis, profil, T), ax, wr in zip(MODE, axs.flat, warna_mode):
        h = km.simulasi(profil, T, DT, jenis=jenis, metode="skala")
        hasil_semua[kunci] = (judul, nama, h)
        gambar_lintasan(ax, h, judul, wr)
        if kunci == "putar":   # lintasan hanya titik: tampilkan arah hadap
            # panah θ selama satu putaran penuh (makin gelap = makin akhir)
            n_putar = int(2 * np.pi / abs(h["w"][0]) / DT)
            for j, i in enumerate(np.linspace(0, n_putar, 9)[:-1].astype(int)):
                th = h["theta"][i]
                ax.annotate("", xy=(0.18 * np.cos(th), 0.18 * np.sin(th)), xytext=(0, 0),
                            arrowprops=dict(arrowstyle="-|>", lw=1.4,
                                            color=plt.cm.Greys(0.35 + 0.08 * j)))
                ax.text(0.23 * np.cos(th), 0.23 * np.sin(th), f"{h['t'][i]:.1f}s",
                        ha="center", va="center", fontsize=7, color=ABU)
            ax.set_aspect("equal", adjustable="box")
            ax.set_xlim(-0.3, 0.3); ax.set_ylim(-0.3, 0.3)
            ax.text(0, -0.285, "posisi tetap, hanya θ yang berubah",
                    ha="center", color=ABU, fontsize=9)
    axs.flat[0].legend(loc="upper left", fontsize=8, frameon=False)
    fig.suptitle(f"Lintasan robot differential-drive untuk berbagai mode gerak\n"
                 f"r = {r} m, L = {L} m, batas " + r"$|\dot\varphi| \leq$" + f" {PHI_MAX} rad/s, "
                 f"pose awal [0, 0, 0]", fontsize=12)
    fig.tight_layout()
    fig.savefig(os.path.join(FOLDER, "lintasan_semua_mode.png"))
    plt.close(fig)

    # --- Grafik terhadap waktu untuk tiap mode --------------------------
    for kunci, (judul, nama, h) in hasil_semua.items():
        fig, axs = plt.subplots(4, 1, figsize=(8, 9), sharex=True)
        axs[0].plot(h["t"], h["x"], color=BIRU);   axs[0].set_ylabel("x (m)")
        axs[1].plot(h["t"], h["y"], color=BIRU);   axs[1].set_ylabel("y (m)")
        axs[2].plot(h["t"], np.degrees(h["theta"]), color=BIRU)
        axs[2].set_ylabel("θ (derajat)")
        axs[3].plot(h["t"], h["phiR"], color=BIRU, label=r"$\dot\varphi_R$ (kanan)")
        axs[3].plot(h["t"], h["phiL"], color=ORANYE, label=r"$\dot\varphi_L$ (kiri)", ls="--")
        for s in (+1, -1):
            axs[3].axhline(s * PHI_MAX, color="#ec4647", lw=1, ls=":")
        axs[3].text(h["t"][-1], PHI_MAX, " batas", va="center", color="#ec4647", fontsize=8)
        axs[3].set_ylabel("kec. roda (rad/s)"); axs[3].set_xlabel("waktu t (s)")
        axs[3].set_ylim(-PHI_MAX * 1.2, PHI_MAX * 1.7)
        axs[3].legend(loc="upper left", fontsize=8, frameon=False, ncol=2)
        fig.suptitle(f"Respons terhadap waktu: {judul}", fontsize=11)
        fig.tight_layout()
        fig.savefig(os.path.join(FOLDER, f"waktu_{kunci}.png"))
        plt.close(fig)

    # --- Tabel pose akhir -------------------------------------------------
    print("\nPOSE AKHIR TIAP MODE")
    print(f"{'Mode':32s} {'T (s)':>7s} {'x (m)':>8s} {'y (m)':>8s} {'theta(deg)':>10s} {'max|phi|':>8s}")
    with open(os.path.join(FOLDER, "ringkasan_mode.csv"), "w", newline="", encoding="utf-8-sig") as f:
        tulis = csv.writer(f)
        tulis.writerow(["mode", "T_s", "x_akhir_m", "y_akhir_m", "theta_akhir_deg", "max_phi_rad_s"])
        for kunci, (judul, nama, h) in hasil_semua.items():
            baris = [nama, h["t"][-1], h["x"][-1], h["y"][-1],
                     np.degrees(h["theta"][-1]), max(abs(h["phiR"]).max(), abs(h["phiL"]).max())]
            tulis.writerow([baris[0]] + [round(b, 4) for b in baris[1:]])
            print(f"{nama:32s} {baris[1]:7.2f} {baris[2]:8.3f} {baris[3]:8.3f} "
                  f"{baris[4]:10.2f} {baris[5]:8.2f}")
    return hasil_semua


# ===========================================================================
# BAGIAN D. EFEK BATAS KECEPATAN RODA
# ===========================================================================
# Perintah yang sengaja "terlalu cepat": v* = 0,45 m/s, ω* = 1,5 rad/s.
# IK -> φ̇R = 13,5 rad/s dan φ̇L = 4,5 rad/s. φ̇R melebihi batas 10 rad/s.
V_CEPAT, W_CEPAT, T_CEPAT = 0.45, 1.5, 4.0

def jalankan_saturasi():
    profil = lambda t: (V_CEPAT, W_CEPAT)
    metode_list = [("tanpa", "Tanpa batas (ideal)", ABU, "-"),
                   ("clip",  "Clipping per roda",   ORANYE, "-"),
                   ("skala", "Penskalaan (rasio tetap)", BIRU, "--")]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.5),
                                   gridspec_kw={"width_ratios": [1.15, 1]})
    ringkasan = []
    for metode, label, wr, gaya in metode_list:
        h = km.simulasi(profil, T_CEPAT, DT, jenis="perintah", metode=metode)
        ax1.plot(h["x"], h["y"], color=wr, ls=gaya, label=label)
        ax1.plot(h["x"][-1], h["y"][-1], "s", color=wr, ms=7, markeredgecolor="white")
        pR, pL, v, w = h["phiR"][0], h["phiL"][0], h["v"][0], h["w"][0]
        ringkasan.append([label, pR, pL, v, w, v / w,
                          h["x"][-1], h["y"][-1], np.degrees(h["theta"][-1])])
    ax1.plot(0, 0, "o", color="#191919", ms=7)
    ax1.set_aspect("equal", adjustable="datalim")
    ax1.set_xlabel("x (m)"); ax1.set_ylabel("y (m)")
    ax1.set_title(f"Lintasan selama {T_CEPAT:.0f} s untuk perintah "
                  f"v* = {V_CEPAT} m/s, ω* = {W_CEPAT} rad/s", fontsize=10, loc="left")
    ax1.legend(loc="upper left", fontsize=9, frameon=False)

    # Diagram batang kecepatan roda tiap metode
    posisi = np.arange(len(ringkasan))
    lebar = 0.36
    bR = ax2.bar(posisi - lebar / 2 - 0.01, [b[1] for b in ringkasan], lebar,
                 color=BIRU, label=r"$\dot\varphi_R$ (kanan)")
    bL = ax2.bar(posisi + lebar / 2 + 0.01, [b[2] for b in ringkasan], lebar,
                 color=ORANYE, label=r"$\dot\varphi_L$ (kiri)")
    ax2.bar_label(bR, fmt="%.2f", fontsize=8, color="#191919")
    ax2.bar_label(bL, fmt="%.2f", fontsize=8, color="#191919")
    ax2.axhline(PHI_MAX, color="#ec4647", lw=1.2, ls=":")
    ax2.text(len(ringkasan) - 0.5, PHI_MAX + 0.2, f"batas {PHI_MAX:.0f} rad/s",
             ha="right", color="#ec4647", fontsize=9)
    ax2.set_xticks(posisi, [b[0].replace(" (", "\n(") for b in ringkasan], fontsize=9)
    ax2.set_ylabel("kecepatan roda (rad/s)")
    ax2.set_ylim(0, 15.5)
    ax2.grid(axis="x", visible=False)
    ax2.legend(loc="upper right", fontsize=9, frameon=False)
    ax2.set_title("Kecepatan roda setelah dibatasi", fontsize=10, loc="left")
    fig.suptitle("Efek batas kecepatan roda terhadap gerak robot", fontsize=12)
    fig.tight_layout()
    fig.savefig(os.path.join(FOLDER, "efek_batas_kecepatan.png"))
    plt.close(fig)

    kolom = ["metode", "phiR", "phiL", "v_m_s", "omega_rad_s", "R_m",
             "x_akhir_m", "y_akhir_m", "theta_akhir_deg"]
    with open(os.path.join(FOLDER, "ringkasan_saturasi.csv"), "w", newline="", encoding="utf-8-sig") as f:
        tulis = csv.writer(f); tulis.writerow(kolom)
        for b in ringkasan:
            tulis.writerow([b[0]] + [round(n, 4) for n in b[1:]])
    print("\nEFEK BATAS KECEPATAN RODA  (perintah v* = 0.45 m/s, omega* = 1.5 rad/s)")
    print(f"{'Metode':28s} {'phiR':>6s} {'phiL':>6s} {'v':>7s} {'omega':>7s} {'R=v/w':>7s}")
    for b in ringkasan:
        print(f"{b[0]:28s} {b[1]:6.2f} {b[2]:6.2f} {b[3]:7.3f} {b[4]:7.3f} {b[5]:7.3f}")


if __name__ == "__main__":
    jalankan_mode()
    jalankan_saturasi()
    print(f"\nSemua grafik dan tabel tersimpan di: {FOLDER}")
