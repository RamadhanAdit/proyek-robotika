"""
animasi_perbandingan.py   (VERSI 2 - dengan gambar robot)
========================================================
Animasi beberapa robot sekaligus yang menerima PERINTAH SAMA, untuk
melihat secara langsung bagaimana lintasan mereka berpisah.

Skenario:
  sens_r   : persegi 1 m, robot asli dengan r = nominal, -10%, +10%
             (controller/IK tetap memakai r nominal)  -> Tahap 4
  sens_L   : persegi 1 m, robot asli dengan L = nominal, -10%, +10%  -> Tahap 4
  saturasi : angka 8 cepat (v = 0.45 m/s, R = 0.3 m) yang meminta roda
             13.5 rad/s > batas 10 rad/s: tanpa batas vs clipping vs
             penskalaan  -> Tahap 2 & 3

Cara menjalankan:
  python animasi_perbandingan.py                     -> muncul menu
  python animasi_perbandingan.py sens_r              -> tampilkan
  python animasi_perbandingan.py sens_r --simpan gif -> simpan ke hasil/animasi/
  python animasi_perbandingan.py semua  --simpan gif
"""

import os
import sys
import argparse
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter, FFMpegWriter

import kinematika as km
from gambar_robot import RobotGambar

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except AttributeError:
    pass

FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hasil", "animasi")
DT, LANGKAH_FRAME, FPS = 0.01, 5, 20
R_NOM, L_NOM, PHI_MAX = km.R_NOMINAL, km.L_NOMINAL, km.PHI_MAX

ABU, HITAM = "#666666", "#191919"
W_NOM, W_MIN, W_PLUS = "#9c9c9c", "#f47230", "#257de0"   # nominal, -10%, +10%
plt.rcParams.update({
    "font.size": 10, "axes.edgecolor": "#bbbbbb", "axes.grid": True,
    "grid.color": "#e6e6e6", "xtick.color": ABU, "ytick.color": ABU,
    "axes.spines.top": False, "axes.spines.right": False,
})

# --- Profil perintah --------------------------------------------------------
def profil_persegi(t):
    return (0.25, 0.0) if (t % 6.0) < 4.0 - 1e-9 else (0.0, np.pi / 4)

V8C, R8C = 0.45, 0.30
W8C = V8C / R8C
T8C = 2 * np.pi / W8C

def profil_angka8_cepat(t):
    return (V8C, W8C) if t < T8C else (V8C, -W8C)


def daftar_robot(skenario):
    """Mengembalikan judul, profil, T, dan daftar robot:
       (label, warna, r_asli, L_asli, metode_saturasi)"""
    if skenario == "sens_r":
        return ("Sensitivitas r: perintah sama, jari-jari roda asli berbeda", profil_persegi, 24.0,
                [("nominal (r = 0.050 m)", W_NOM, R_NOM, L_NOM, "skala"),
                 ("r -10% (0.045 m)", W_MIN, R_NOM * 0.9, L_NOM, "skala"),
                 ("r +10% (0.055 m)", W_PLUS, R_NOM * 1.1, L_NOM, "skala")])
    if skenario == "sens_L":
        return ("Sensitivitas L: perintah sama, jarak antarroda asli berbeda", profil_persegi, 24.0,
                [("nominal (L = 0.30 m)", W_NOM, R_NOM, L_NOM, "skala"),
                 ("L -10% (0.27 m)", W_MIN, R_NOM, L_NOM * 0.9, "skala"),
                 ("L +10% (0.33 m)", W_PLUS, R_NOM, L_NOM * 1.1, "skala")])
    if skenario == "saturasi":
        return ("Batas kecepatan roda: angka 8 cepat (IK minta 13.5 rad/s > 10)",
                profil_angka8_cepat, 2 * T8C,
                [("tanpa batas (ideal)", W_NOM, R_NOM, L_NOM, "tanpa"),
                 ("clipping per roda", W_MIN, R_NOM, L_NOM, "clip"),
                 ("penskalaan (rasio tetap)", W_PLUS, R_NOM, L_NOM, "skala")])
    raise ValueError(skenario)


SKENARIO = ["sens_r", "sens_L", "saturasi"]


def buat_animasi(skenario):
    judul, profil, T, robots = daftar_robot(skenario)

    # 1) Simulasi semua robot. IK selalu memakai parameter NOMINAL.
    hasil = []
    for label, warna, r_a, L_a, metode in robots:
        h = km.simulasi(profil, T, DT, jenis="perintah", r=r_a, L=L_a,
                        r_ctrl=R_NOM, L_ctrl=L_NOM, metode=metode)
        hasil.append(h)
    ref = hasil[0]                                   # robot pertama = acuan
    err = [np.hypot(h["x"] - ref["x"], h["y"] - ref["y"]) for h in hasil]
    idx_frame = np.arange(0, len(ref["t"]), LANGKAH_FRAME)

    # 2) Kanvas
    fig = plt.figure(figsize=(13, 7))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.6, 1], height_ratios=[1, 1])
    ax = fig.add_subplot(gs[:, 0])
    ax_err = fig.add_subplot(gs[0, 1])
    ax_info = fig.add_subplot(gs[1, 1]); ax_info.axis("off")

    m = 0.4
    semua_x = np.concatenate([h["x"] for h in hasil])
    semua_y = np.concatenate([h["y"] for h in hasil])
    ax.set_xlim(semua_x.min() - m, semua_x.max() + m)
    ax.set_ylim(semua_y.min() - m, semua_y.max() + m)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_title(judul, loc="left", fontsize=11)

    jejak, gambar = [], []
    for (label, warna, r_a, L_a, _), h in zip(robots, hasil):
        ax.plot(h["x"], h["y"], color=warna, lw=0.8, ls=":", alpha=0.45, zorder=1)   # rencana lintasan (samar)
        j, = ax.plot([], [], color=warna, lw=2.2, label=label, zorder=2)
        jejak.append(j)
        # ukuran gambar robot memakai r dan L asli masing-masing
        gambar.append(RobotGambar(ax, r_a, L_a, warna=warna,
                                  tampil_panah_roda=False, tampil_icr=False))
    ax.plot(0, 0, "o", color=HITAM, ms=5)
    ax.legend(loc="lower left", fontsize=9, framealpha=0.9)

    # Grafik error posisi terhadap robot acuan
    for (label, warna, *_), e in zip(robots[1:], err[1:]):
        ax_err.plot(ref["t"], e * 100, color=warna, lw=1.8, label=label)
    ax_err.set_xlim(0, T)
    ax_err.set_xlabel("t (s)"); ax_err.set_ylabel("jarak (cm)")
    ax_err.set_title(f"Jarak posisi dari robot '{robots[0][0]}'", loc="left", fontsize=10)
    ax_err.legend(fontsize=8, frameon=False, loc="upper left")
    kursor = ax_err.axvline(0, color=HITAM, lw=1)

    teks = ax_info.text(0.0, 0.95, "", va="top", family="monospace", fontsize=9,
                        transform=ax_info.transAxes)
    fig.tight_layout()

    def perbarui(n):
        k = idx_frame[n]
        baris = [f"t = {ref['t'][k]:6.2f} s\n",
                 f"{'robot':24s}{'theta':>7s}{'v':>7s}{'omega':>7s}{'jarak':>8s}",
                 f"{'':24s}{'(deg)':>7s}{'(m/s)':>7s}{'(r/s)':>7s}{'(cm)':>8s}"]
        for (label, *_), h, g, j, e in zip(robots, hasil, gambar, jejak, err):
            g.update(h["x"][k], h["y"][k], h["theta"][k], h["phiR"][k], h["phiL"][k])
            j.set_data(h["x"][:k + 1], h["y"][:k + 1])
            baris.append(f"{label[:23]:24s}{np.degrees(h['theta'][k]):7.0f}"
                         f"{h['v'][k]:7.3f}{h['w'][k]:7.3f}{e[k] * 100:8.1f}")
        kursor.set_xdata([ref["t"][k], ref["t"][k]])
        teks.set_text("\n".join(baris))
        return []

    anim = FuncAnimation(fig, perbarui, frames=len(idx_frame),
                         interval=1000 / FPS, blit=False, repeat=True)
    return fig, anim


def simpan(fig, anim, nama, format_file):
    os.makedirs(FOLDER, exist_ok=True)
    path = os.path.join(FOLDER, f"perbandingan_{nama}.{format_file}")
    if format_file == "gif":
        writer = PillowWriter(fps=FPS)
    else:
        if not FFMpegWriter.isAvailable():
            print("ffmpeg tidak ditemukan. Pasang ffmpeg atau gunakan --simpan gif.")
            return
        writer = FFMpegWriter(fps=FPS, bitrate=1800)
    print(f"Menyimpan {path} ... (bisa butuh 1-2 menit)")
    anim.save(path, writer=writer, dpi=80)
    print("Selesai.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Animasi perbandingan beberapa robot")
    parser.add_argument("skenario", nargs="?", default=None,
                        help="sens_r, sens_L, saturasi, atau semua")
    parser.add_argument("--simpan", choices=["gif", "mp4"], default=None)
    args = parser.parse_args()

    skenario = args.skenario
    if skenario is None:
        print("Pilih skenario:\n  1. sens_r   (variasi jari-jari roda)\n"
              "  2. sens_L   (variasi jarak antarroda)\n  3. saturasi (batas kecepatan roda)")
        skenario = SKENARIO[int(input("Nomor [default 1]: ").strip() or "1") - 1]
    daftar = SKENARIO if skenario == "semua" else [skenario]
    for s in daftar:
        if s not in SKENARIO:
            sys.exit(f"Skenario '{s}' tidak dikenal. Pilihan: {', '.join(SKENARIO)} atau semua")
        fig, anim = buat_animasi(s)
        if args.simpan:
            simpan(fig, anim, s, args.simpan)
            plt.close(fig)
        else:
            plt.show()
