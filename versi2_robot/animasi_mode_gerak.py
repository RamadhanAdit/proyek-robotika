"""
animasi_mode_gerak.py   (VERSI 2 - dengan gambar robot)
======================================================
Animasi robot differential-drive yang bergerak mengikuti lintasannya
untuk 6 mode gerak (sama dengan Tahap 2 di Versi 1).

Yang tampil:
  - kiri  : robot (badan, roda, caster, arah hadap), jejak lintasan,
            panah kecepatan roda kanan (oranye) & kiri (ungu),
            serta titik ICR (x merah) = pusat putar sesaat
  - kanan : grafik kecepatan roda terhadap waktu + panel angka
            (t, x, y, theta, v, omega, phiR, phiL)

Cara menjalankan:
  python animasi_mode_gerak.py                    -> muncul menu pilihan mode
  python animasi_mode_gerak.py angka8             -> langsung tampilkan mode angka8
  python animasi_mode_gerak.py angka8 --simpan gif   -> simpan ke hasil/animasi/
  python animasi_mode_gerak.py semua  --simpan gif   -> simpan semua mode
  (--simpan mp4 butuh ffmpeg terpasang; GIF tidak butuh apa-apa)

Nama mode: lurus, putar, belok, S, angka8, persegi
"""

import os
import sys
import argparse
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter, FFMpegWriter

import kinematika as km
from gambar_robot import RobotGambar

try:   # supaya aman di terminal Windows
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except AttributeError:
    pass

FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hasil", "animasi")
DT = 0.01               # langkah simulasi [s]
LANGKAH_FRAME = 5       # 1 frame = 5 langkah simulasi = 0,05 s  -> 20 fps = waktu nyata
FPS = 20
r, L, PHI_MAX = km.R_NOMINAL, km.L_NOMINAL, km.PHI_MAX

BIRU, ORANYE, UNGU, ABU, HITAM = "#257de0", "#f47230", "#6a4ce2", "#666666", "#191919"
plt.rcParams.update({
    "font.size": 10, "axes.edgecolor": "#bbbbbb", "axes.grid": True,
    "grid.color": "#e6e6e6", "xtick.color": ABU, "ytick.color": ABU,
    "axes.spines.top": False, "axes.spines.right": False,
})


# ===========================================================================
# DEFINISI MODE GERAK  (sama dengan tahap2_mode_gerak.py)
# ===========================================================================
V8, R8 = 0.25, 0.40
W8 = V8 / R8
T_LINGKARAN = 2 * np.pi / W8
T_MAJU, T_PUTAR = 4.0, 2.0

MODE = {
    # kunci:   (judul,                       jenis,      profil,                                        T)
    "lurus":   ("Lurus (6, 6) rad/s",        "roda",     lambda t: (6.0, 6.0),                          8.0),
    "putar":   ("Putar di tempat (4, -4)",   "roda",     lambda t: (4.0, -4.0),                         6.0),
    "belok":   ("Belok melingkar (8, 4)",    "roda",     lambda t: (8.0, 4.0),                          10.0),
    "S":       ("Lintasan S (6 +/- 2 sin)",  "roda",
                lambda t: (6 + 2 * np.sin(2 * np.pi * t / 10), 6 - 2 * np.sin(2 * np.pi * t / 10)), 10.0),
    "angka8":  ("Angka 8 (lewat IK, R = 0.4 m)", "perintah",
                lambda t: (V8, W8) if t < T_LINGKARAN else (V8, -W8),                               2 * T_LINGKARAN),
    "persegi": ("Persegi 1 m (lewat IK)",    "perintah",
                lambda t: (0.25, 0.0) if (t % (T_MAJU + T_PUTAR)) < T_MAJU - 1e-9 else (0.0, np.pi / 4),
                4 * (T_MAJU + T_PUTAR)),
}


# ===========================================================================
# MEMBUAT ANIMASI
# ===========================================================================
def buat_animasi(kunci):
    judul, jenis, profil, T = MODE[kunci]
    # 1) Simulasi dulu seluruh gerakan (memakai model dari kinematika.py)
    h = km.simulasi(profil, T, DT, jenis=jenis, metode="skala")
    idx_frame = np.arange(0, len(h["t"]), LANGKAH_FRAME)

    # 2) Siapkan kanvas
    fig = plt.figure(figsize=(13, 7))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.6, 1], height_ratios=[1, 1.1])
    ax = fig.add_subplot(gs[:, 0])
    ax_roda = fig.add_subplot(gs[0, 1])
    ax_info = fig.add_subplot(gs[1, 1]); ax_info.axis("off")

    # Batas sumbu dari seluruh lintasan + ruang untuk badan robot
    m = 0.45
    xmin, xmax = h["x"].min() - m, h["x"].max() + m
    ymin, ymax = h["y"].min() - m, h["y"].max() + m
    ax.set_xlim(xmin, xmax); ax.set_ylim(ymin, ymax)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_title(judul, loc="left", fontsize=11)

    # Lintasan lengkap (tipis) sebagai panduan + jejak yang sudah dilalui
    ax.plot(h["x"], h["y"], color="#cccccc", lw=1.2, ls="--", zorder=1)
    jejak, = ax.plot([], [], color=BIRU, lw=2.2, zorder=2)
    ax.plot(0, 0, "o", color=HITAM, ms=5, zorder=2)

    robot = RobotGambar(ax, r, L, warna=BIRU)
    # Legenda sederhana untuk panah & ICR
    ax.plot([], [], color=ORANYE, lw=2, label=r"$v_R$ (roda kanan)")
    ax.plot([], [], color=UNGU, lw=2, label=r"$v_L$ (roda kiri)")
    ax.plot([], [], "x", color="#ec4647", mew=2, label="ICR (pusat putar)")
    ax.legend(loc="upper left", fontsize=8, frameon=True, framealpha=0.9)

    # Grafik kecepatan roda terhadap waktu
    ax_roda.plot(h["t"], h["phiR"], color=ORANYE, lw=1.8, label=r"$\dot\varphi_R$ kanan")
    ax_roda.plot(h["t"], h["phiL"], color=UNGU, lw=1.8, ls="--", label=r"$\dot\varphi_L$ kiri")
    for s in (1, -1):
        ax_roda.axhline(s * PHI_MAX, color="#ec4647", lw=1, ls=":")
    ax_roda.set_ylim(-PHI_MAX * 1.15, PHI_MAX * 1.15)
    ax_roda.set_xlim(0, T)
    ax_roda.set_xlabel("t (s)"); ax_roda.set_ylabel("kec. roda (rad/s)")
    ax_roda.set_title(f"Kecepatan roda (garis titik = batas ±{PHI_MAX:.0f} rad/s)",
                      loc="left", fontsize=10)
    ax_roda.legend(fontsize=8, loc="lower left", ncol=2, frameon=False)
    kursor = ax_roda.axvline(0, color=HITAM, lw=1)

    teks = ax_info.text(0.02, 0.95, "", va="top", family="monospace", fontsize=11,
                        transform=ax_info.transAxes)
    fig.tight_layout()

    # 3) Fungsi yang dipanggil setiap frame
    def perbarui(n):
        k = idx_frame[n]
        x, y, th = h["x"][k], h["y"][k], h["theta"][k]
        robot.update(x, y, th, h["phiR"][k], h["phiL"][k])
        jejak.set_data(h["x"][:k + 1], h["y"][:k + 1])
        kursor.set_xdata([h["t"][k], h["t"][k]])
        v, w = h["v"][k], h["w"][k]
        R_txt = "tak hingga (lurus)" if abs(w) < 1e-6 else f"{v / w:7.3f} m"
        teks.set_text(
            f"t      = {h['t'][k]:6.2f} s\n\n"
            f"x      = {x:7.3f} m\n"
            f"y      = {y:7.3f} m\n"
            f"theta  = {np.degrees(th):7.1f} deg\n\n"
            f"phiR   = {h['phiR'][k]:7.2f} rad/s\n"
            f"phiL   = {h['phiL'][k]:7.2f} rad/s\n\n"
            f"v      = {v:7.3f} m/s\n"
            f"omega  = {w:7.3f} rad/s\n"
            f"R=v/w  = {R_txt}")
        return robot.artists() + [jejak, kursor, teks]

    anim = FuncAnimation(fig, perbarui, frames=len(idx_frame),
                         interval=1000 / FPS, blit=False, repeat=True)
    return fig, anim


def simpan(fig, anim, kunci, format_file):
    os.makedirs(FOLDER, exist_ok=True)
    path = os.path.join(FOLDER, f"animasi_{kunci}.{format_file}")
    if format_file == "gif":
        writer = PillowWriter(fps=FPS)
    else:
        if not FFMpegWriter.isAvailable():
            print("ffmpeg tidak ditemukan. Pasang ffmpeg atau gunakan --simpan gif.")
            return
        writer = FFMpegWriter(fps=FPS, bitrate=1800)
    print(f"Menyimpan {path} ... (bisa butuh beberapa puluh detik)")
    anim.save(path, writer=writer, dpi=80)
    print("Selesai.")


def pilih_dari_menu():
    kunci_list = list(MODE.keys())
    print("Pilih mode gerak:")
    for i, k in enumerate(kunci_list, 1):
        print(f"  {i}. {MODE[k][0]}")
    pilihan = input("Nomor mode [default 5 = angka 8]: ").strip() or "5"
    return kunci_list[int(pilihan) - 1]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Animasi robot differential-drive")
    parser.add_argument("mode", nargs="?", default=None,
                        help="lurus, putar, belok, S, angka8, persegi, atau semua")
    parser.add_argument("--simpan", choices=["gif", "mp4"], default=None,
                        help="simpan animasi ke file, bukan menampilkan jendela")
    args = parser.parse_args()

    mode = args.mode or pilih_dari_menu()
    daftar = list(MODE.keys()) if mode == "semua" else [mode]
    for kunci in daftar:
        if kunci not in MODE:
            sys.exit(f"Mode '{kunci}' tidak dikenal. Pilihan: {', '.join(MODE)} atau semua")
        fig, anim = buat_animasi(kunci)
        if args.simpan:
            simpan(fig, anim, kunci, args.simpan)
            plt.close(fig)
        else:
            plt.show()
