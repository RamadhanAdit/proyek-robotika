"""
tahap4_sensitivitas.py   (VERSI 1 - garis saja)
===============================================
Tahap 4: Analisis sensitivitas perubahan jari-jari roda (r) dan jarak
antarroda (L) sebesar ±10% terhadap:
    - kecepatan linear v
    - kecepatan sudut  w
    - posisi akhir robot (x, y, theta)

SKENARIO
--------
Controller (IK) tetap menghitung kecepatan roda memakai nilai NOMINAL
r = 0,05 m dan L = 0,30 m. Tetapi robot "asli" punya r atau L yang berbeda
(misalnya ban aus, tekanan ban berubah, atau salah ukur). Robot asli
bergerak menurut FK dengan parameter aslinya:

    (v*, w*) --IK nominal--> (phiR, phiL) --FK asli--> (v, w) --> pose

Dari rumus Tahap 1, hasilnya bisa diprediksi secara analitik:
    v = (r_asli / r_nom) * v*                      -> hanya dipengaruhi r
    w = (r_asli / r_nom) * (L_nom / L_asli) * w*   -> dipengaruhi r dan L
Jika r_asli = r(1+dr) dan L_asli = L(1+dL):
    error v (%) = 100 * dr
    error w (%) = 100 * [ (1+dr)/(1+dL) - 1 ]

Yang dihasilkan (folder hasil/tahap4/):
  1. sens_kecepatan.png / .csv : error v dan w terhadap % perubahan r dan L
  2. sens_lintasan.png         : lintasan untuk tiap variasi r dan L
  3. sens_pose_akhir.png / .csv: error posisi & sudut akhir tiap lintasan
  4. sens_peta_rL.png          : error posisi akhir saat r dan L berubah bersamaan
  5. sens_akumulasi.png        : error posisi terhadap waktu (error menumpuk)

Cara menjalankan:  python tahap4_sensitivitas.py
"""

import os
import sys
import csv
import numpy as np
import matplotlib.pyplot as plt

import kinematika as km

try:   # supaya aman di terminal Windows
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except AttributeError:
    pass

# ---------------------------------------------------------------------------
# Pengaturan umum
# ---------------------------------------------------------------------------
FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hasil", "tahap4")
os.makedirs(FOLDER, exist_ok=True)

DT = 0.01
R_NOM, L_NOM = km.R_NOMINAL, km.L_NOMINAL
VARIASI = [-10, -5, 0, 5, 10]            # perubahan parameter dalam persen

# Warna divergen: oranye = parameter mengecil, biru = membesar, hitam = nominal
WARNA_VAR = {-10: "#c4501b", -5: "#f4a37a", 0: "#191919", 5: "#86b6ee", 10: "#1d5fb0"}
BIRU, ORANYE, ABU, HITAM = "#257de0", "#f47230", "#666666", "#191919"
plt.rcParams.update({
    "figure.dpi": 110, "savefig.dpi": 150, "font.size": 10,
    "axes.edgecolor": "#bbbbbb", "axes.labelcolor": HITAM,
    "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.8,
    "xtick.color": ABU, "ytick.color": ABU, "lines.linewidth": 2,
    "axes.spines.top": False, "axes.spines.right": False,
})


def tulis_csv(nama_file, kolom, baris_list):
    with open(os.path.join(FOLDER, nama_file), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(kolom)
        w.writerows(baris_list)


def parameter_asli(nama_param, persen):
    """Mengembalikan (r_asli, L_asli) bila salah satu parameter diubah persen %."""
    if nama_param == "r":
        return R_NOM * (1 + persen / 100), L_NOM
    return R_NOM, L_NOM * (1 + persen / 100)


def simulasi_asli(profil, T, r_asli, L_asli):
    """IK memakai nilai nominal, robot bergerak dengan parameter asli."""
    return km.simulasi(profil, T, DT, jenis="perintah",
                       r=r_asli, L=L_asli, r_ctrl=R_NOM, L_ctrl=L_NOM, metode="skala")


# ===========================================================================
# BAGIAN A. LINTASAN UJI  (perintah v*, w* yang sama untuk semua variasi)
# ===========================================================================
# 1) Lurus 2 m
def profil_lurus(t):
    return 0.25, 0.0

# 2) Lingkaran penuh, R = 0,4 m
V_LING, R_LING = 0.25, 0.40
W_LING = V_LING / R_LING

def profil_lingkaran(t):
    return V_LING, W_LING

# 3) Persegi 1 m (maju 4 s, putar 90 derajat 2 s, diulang 4x) - sama dengan Tahap 2
T_MAJU, T_PUTAR = 4.0, 2.0

def profil_persegi(t):
    return (0.25, 0.0) if (t % (T_MAJU + T_PUTAR)) < T_MAJU - 1e-9 else (0.0, np.pi / 4)

LINTASAN = [
    # (nama,                        kunci,        profil,            T)
    ("Lurus 2 m",                   "lurus",      profil_lurus,      8.0),
    ("Lingkaran R = 0.4 m",         "lingkaran",  profil_lingkaran,  2 * np.pi / W_LING),
    ("Persegi 1 m",                 "persegi",    profil_persegi,    4 * (T_MAJU + T_PUTAR)),
]


# ===========================================================================
# BAGIAN B. SENSITIVITAS KECEPATAN v DAN w
# ===========================================================================
def sensitivitas_kecepatan():
    # Perintah uji sembarang yang punya v dan w tidak nol
    v_cmd, w_cmd = 0.25, 1.0
    persen_halus = np.linspace(-10, 10, 81)   # untuk kurva analitik

    print("=" * 74)
    print("B. SENSITIVITAS KECEPATAN  (perintah v* = %.2f m/s, w* = %.2f rad/s)" % (v_cmd, w_cmd))
    print("=" * 74)
    print(f"{'param':>5s} {'ubah %':>7s} {'v (m/s)':>9s} {'err v %':>8s} "
          f"{'w (rad/s)':>10s} {'err w %':>8s} {'analitik w %':>13s}")
    baris_csv = []
    sim = {"r": [], "L": []}
    for p in ("r", "L"):
        for d in VARIASI:
            r_a, L_a = parameter_asli(p, d)
            # IK nominal lalu FK asli
            pR, pL = km.inverse_kinematics(v_cmd, w_cmd, R_NOM, L_NOM)
            v, w = km.forward_kinematics(pR, pL, r_a, L_a)
            ev = 100 * (v - v_cmd) / v_cmd
            ew = 100 * (w - w_cmd) / w_cmd
            dr = (r_a / R_NOM) - 1; dL = (L_a / L_NOM) - 1
            ew_analitik = 100 * ((1 + dr) / (1 + dL) - 1)
            sim[p].append((d, ev, ew))
            print(f"{p:>5s} {d:7d} {v:9.4f} {ev:8.2f} {w:10.4f} {ew:8.2f} {ew_analitik:13.2f}")
            baris_csv.append([p, d, round(r_a, 5), round(L_a, 5), round(v, 5), round(ev, 3),
                              round(w, 5), round(ew, 3), round(ew_analitik, 3)])
    tulis_csv("sens_kecepatan.csv",
              ["parameter", "perubahan_persen", "r_asli", "L_asli", "v", "error_v_persen",
               "w", "error_w_persen", "error_w_analitik_persen"], baris_csv)

    # Kurva analitik
    d = persen_halus / 100
    analitik = {
        ("v", "r"): 100 * d,              ("v", "L"): 0 * d,
        ("w", "r"): 100 * d,              ("w", "L"): 100 * (1 / (1 + d) - 1),
    }
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.8), sharey=True)
    for ax, (besaran, judul, kol) in zip(axs, [("v", "Kecepatan linear v", 1),
                                               ("w", r"Kecepatan sudut $\omega$", 2)]):
        for p, warna, label in (("r", BIRU, "variasi r (L tetap)"),
                                ("L", ORANYE, "variasi L (r tetap)")):
            ax.plot(persen_halus, analitik[(besaran, p)], color=warna, label=f"{label}: analitik")
            ax.plot([s[0] for s in sim[p]], [s[kol] for s in sim[p]], "o", color=warna, ms=8,
                    markeredgecolor="white", label=f"{label}: simulasi")
        ax.axhline(0, color=ABU, lw=0.8); ax.axvline(0, color=ABU, lw=0.8)
        ax.set_xlabel("perubahan parameter (%)")
        ax.set_title(judul, loc="left", fontsize=10)
        ax.set_xticks(VARIASI)
    axs[0].set_ylabel("error terhadap perintah (%)")
    axs[0].legend(fontsize=8, frameon=False, loc="upper left")
    axs[1].annotate("L +10% -> ω −9,09%\nL −10% -> ω +11,1%\n(tidak simetris: ω ∝ 1/L)",
                    xy=(10, -9.09), xytext=(1.0, -9.5), fontsize=8, color=HITAM,
                    arrowprops=dict(arrowstyle="->", color=ABU))
    fig.suptitle("Sensitivitas kecepatan robot terhadap perubahan r dan L\n"
                 r"$v \propto r$ (tidak bergantung L),   $\omega \propto r/L$", fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(FOLDER, "sens_kecepatan.png"))
    plt.close(fig)


# ===========================================================================
# BAGIAN C. SENSITIVITAS POSE AKHIR
# ===========================================================================
def sensitivitas_pose():
    print("\n" + "=" * 74)
    print("C. SENSITIVITAS POSE AKHIR")
    print("=" * 74)
    print(f"{'lintasan':22s} {'param':>5s} {'ubah %':>7s} {'x akhir':>8s} {'y akhir':>8s} "
          f"{'th akhir':>9s} {'err pos (m)':>11s} {'err th (deg)':>12s}")

    fig_l, axs_l = plt.subplots(len(LINTASAN), 2, figsize=(11, 14))
    baris_csv = []
    rekap = {}     # rekap[(kunci, p)] = list (persen, err_pos, err_th)
    for i, (nama, kunci, profil, T) in enumerate(LINTASAN):
        nominal = simulasi_asli(profil, T, R_NOM, L_NOM)
        for j, p in enumerate(("r", "L")):
            ax = axs_l[i, j]
            rekap[(kunci, p)] = []
            for d in VARIASI:
                r_a, L_a = parameter_asli(p, d)
                h = simulasi_asli(profil, T, r_a, L_a)
                ex = h["x"][-1] - nominal["x"][-1]
                ey = h["y"][-1] - nominal["y"][-1]
                e_pos = np.hypot(ex, ey)
                e_th = np.degrees(h["theta"][-1] - nominal["theta"][-1])
                # error < 1e-9 dianggap 0 (hanya sisa pembulatan komputer)
                e_pos = 0.0 if abs(e_pos) < 1e-9 else e_pos
                e_th = 0.0 if abs(e_th) < 1e-9 else e_th
                rekap[(kunci, p)].append((d, e_pos, e_th))
                baris_csv.append([nama, p, d, round(h["x"][-1], 4), round(h["y"][-1], 4),
                                  round(np.degrees(h["theta"][-1]), 3), round(ex, 4),
                                  round(ey, 4), round(e_pos, 4), round(e_th, 3)])
                print(f"{nama:22s} {p:>5s} {d:7d} {h['x'][-1]:8.3f} {h['y'][-1]:8.3f} "
                      f"{np.degrees(h['theta'][-1]):9.2f} {e_pos:11.4f} {e_th:12.2f}")
                label = "nominal" if d == 0 else f"{p} {d:+d}%"
                ax.plot(h["x"], h["y"], color=WARNA_VAR[d], lw=2.4 if d == 0 else 1.6,
                        ls="--" if d == 0 else "-", label=label, zorder=3 if d == 0 else 2)
                ax.plot(h["x"][-1], h["y"][-1], "s", color=WARNA_VAR[d], ms=6,
                        markeredgecolor="white", zorder=4)
            ax.plot(0, 0, "o", color=HITAM, ms=6)
            ax.set_aspect("equal", adjustable="datalim")
            ax.set_title(f"{nama}: variasi {p}", loc="left", fontsize=10)
            ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
            if i == 0:
                ax.legend(fontsize=8, frameon=False, ncol=5, loc="upper left")
    for ax in axs_l[0]:   # lintasan lurus: sumbu y diperbesar agar tidak terlalu pipih
        ax.set_aspect("auto"); ax.set_ylim(-0.05, 0.08)
    axs_l[0, 1].text(1.0, -0.025, "semua variasi L berimpit (L tidak memengaruhi v)",
                     ha="center", fontsize=8, color=HITAM)
    axs_l[1, 0].text(0, 0.4, "jari-jari tetap 0,4 m\n(R = v/ω, keduanya ∝ r)\n"
                     "hanya sudut tempuh berubah", ha="center", fontsize=8, color=HITAM)
    fig_l.suptitle("Lintasan robot bila r atau L asli berbeda dari nilai nominal controller\n"
                   "(kotak = posisi akhir; garis putus hitam = nominal)", fontsize=11)
    fig_l.tight_layout()
    fig_l.savefig(os.path.join(FOLDER, "sens_lintasan.png"))
    plt.close(fig_l)

    tulis_csv("sens_pose_akhir.csv",
              ["lintasan", "parameter", "perubahan_persen", "x_akhir", "y_akhir",
               "theta_akhir_deg", "error_x", "error_y", "error_posisi_m", "error_theta_deg"],
              baris_csv)

    # --- Grafik error vs % perubahan (small multiples) ---------------------
    fig, axs = plt.subplots(2, len(LINTASAN), figsize=(14, 7.5))
    for k, (nama, kunci, _, _) in enumerate(LINTASAN):
        for p, warna, label in (("r", BIRU, "variasi r"), ("L", ORANYE, "variasi L")):
            data = np.array(rekap[(kunci, p)])
            ls = "--" if p == "L" else "-"
            axs[0, k].plot(data[:, 0], data[:, 1] * 100, "o", color=warna, ls=ls,
                           ms=7, markeredgecolor="white", label=label)
            axs[1, k].plot(data[:, 0], data[:, 2], "o", color=warna, ls=ls,
                           ms=7, markeredgecolor="white", label=label)
        axs[0, k].set_title(nama, loc="left", fontsize=10)
        axs[0, k].set_ylabel("error posisi akhir (cm)")
        axs[1, k].set_ylabel("error sudut akhir θ (derajat)")
        axs[1, k].axhline(0, color=ABU, lw=0.8)
        for a in axs[:, k]:
            a.set_xticks(VARIASI); a.set_xlabel("perubahan parameter (%)")
    axs[0, 0].legend(fontsize=9, frameon=False)
    axs[1, 0].set_ylim(-5, 5)
    axs[1, 0].text(0, 2, "θ tidak berubah (selalu 0)\nkarena ω* = 0", ha="center", fontsize=8)
    fig.suptitle("Error pose akhir terhadap perubahan r dan L (dibanding lintasan nominal)",
                 fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(FOLDER, "sens_pose_akhir.png"))
    plt.close(fig)
    return rekap


# ===========================================================================
# BAGIAN D. r DAN L BERUBAH BERSAMAAN + AKUMULASI ERROR
# ===========================================================================
def peta_gabungan_dan_akumulasi():
    nama, kunci, profil, T = LINTASAN[2]          # persegi
    nominal = simulasi_asli(profil, T, R_NOM, L_NOM)
    persen = np.arange(-10, 10.1, 2.5)
    E = np.zeros((len(persen), len(persen)))
    for i, dL in enumerate(persen):
        for j, dr in enumerate(persen):
            h = simulasi_asli(profil, T, R_NOM * (1 + dr / 100), L_NOM * (1 + dL / 100))
            E[i, j] = np.hypot(h["x"][-1] - nominal["x"][-1], h["y"][-1] - nominal["y"][-1])

    fig, ax = plt.subplots(figsize=(7.5, 6.2))
    gambar = ax.pcolormesh(persen, persen, E * 100, cmap="Blues", shading="nearest")
    for i in range(len(persen)):
        for j in range(len(persen)):
            nilai = E[i, j] * 100
            ax.text(persen[j], persen[i], f"{nilai:.0f}", ha="center", va="center", fontsize=7,
                    color="white" if nilai > 0.6 * E.max() * 100 else HITAM)
    ax.plot(persen, persen, color=ORANYE, ls="--", lw=1.2)
    fig.text(0.02, 0.01, "Garis putus oranye (diagonal): r dan L berubah dengan % yang sama -> r/L tetap -> "
             "ω sama,\njadi persegi tetap tertutup (hanya panjang sisinya yang berubah).",
             fontsize=8, color=HITAM)
    ax.grid(False)
    cb = fig.colorbar(gambar, ax=ax); cb.set_label("error posisi akhir (cm)")
    ax.set_xlabel("perubahan r (%)"); ax.set_ylabel("perubahan L (%)")
    ax.set_title(f"{nama}: error posisi akhir saat r dan L berubah bersamaan",
                 fontsize=10, loc="left")
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(os.path.join(FOLDER, "sens_peta_rL.png"))
    plt.close(fig)

    # --- Akumulasi error terhadap waktu (persegi diulang 3 putaran) -------
    T3 = 3 * T
    nominal3 = simulasi_asli(profil, T3, R_NOM, L_NOM)
    fig, ax = plt.subplots(figsize=(10, 4.6))
    for p, d, warna, ls in (("r", 10, BIRU, "-"), ("r", -10, BIRU, ":"),
                            ("L", 10, ORANYE, "-"), ("L", -10, ORANYE, ":")):
        r_a, L_a = parameter_asli(p, d)
        h = simulasi_asli(profil, T3, r_a, L_a)
        e = np.hypot(h["x"] - nominal3["x"], h["y"] - nominal3["y"])
        ax.plot(h["t"], e * 100, color=warna, ls=ls, label=f"{p} {d:+d}%")
    for n in range(1, 3):
        ax.axvline(n * T, color=ABU, lw=0.8, ls="--")
    ax.set_xlabel("waktu t (s)"); ax.set_ylabel("jarak dari posisi nominal (cm)")
    ax.set_xlim(0, T3)
    ax.set_title("Error posisi terus menumpuk: persegi 1 m diulang 3 putaran "
                 "(garis putus = akhir tiap putaran)", fontsize=10, loc="left")
    ax.legend(fontsize=9, frameon=False, loc="upper left")
    fig.tight_layout()
    fig.savefig(os.path.join(FOLDER, "sens_akumulasi.png"))
    plt.close(fig)

    print("\n" + "=" * 74)
    print("D. PERSEGI: r dan L berubah bersamaan (error posisi akhir, cm)")
    print("=" * 74)
    print("   dL\\dr " + " ".join(f"{p:6.1f}" for p in persen))
    for i, dL in enumerate(persen):
        print(f"{dL:8.1f} " + " ".join(f"{E[i, j] * 100:6.1f}" for j in range(len(persen))))


if __name__ == "__main__":
    sensitivitas_kecepatan()
    sensitivitas_pose()
    peta_gabungan_dan_akumulasi()
    print(f"\nSemua grafik dan tabel tersimpan di: {FOLDER}")
