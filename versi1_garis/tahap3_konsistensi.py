"""
tahap3_konsistensi.py   (VERSI 1 - garis saja)
==============================================
Tahap 3: Evaluasi konsistensi model forward-inverse kinematics.

Ide dasarnya: kalau FK dan IK benar-benar saling invers, maka
    (v*, w*) --IK--> (phiR, phiL) --FK--> (v, w)
harus kembali ke (v*, w*) dengan error ~ 0 (hanya error pembulatan komputer,
sekitar 1e-16). Ada 3 tingkat pengujian:

  UJI 1. Tingkat MATRIKS  : Jw . Jw^-1 = I  dan  Jw^-1 . Jw = I
  UJI 2. Tingkat KECEPATAN: uji bolak-balik IK -> FK untuk beberapa kasus
                            (tanpa batas, clipping, penskalaan) + peta error
                            di seluruh bidang (v, w)
  UJI 3. Tingkat LINTASAN : lintasan angka 8 hasil IK -> FK dibandingkan
                            dengan lintasan referensi dari (v*, w*) langsung

Yang dihasilkan (folder hasil/tahap3/):
  1. uji_matriks.csv           : isi Jw.Jw^-1, Jw^-1.Jw, dan normanya
  2. uji_bolak_balik.csv       : tabel kasus uji IK -> FK
  3. peta_error_saturasi.png   : peta error v dan w di bidang (v*, w*)
  4. konsistensi_lintasan.png  : lintasan + error posisi terhadap waktu
  5. ringkasan_lintasan.csv    : error posisi akhir tiap kasus lintasan

Cara menjalankan:  python tahap3_konsistensi.py
"""

import os
import sys
import csv
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

import kinematika as km

# Supaya aman di terminal Windows (lihat penjelasan di tahap2_mode_gerak.py)
try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except AttributeError:
    pass

# ---------------------------------------------------------------------------
# Pengaturan umum
# ---------------------------------------------------------------------------
FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hasil", "tahap3")
os.makedirs(FOLDER, exist_ok=True)

DT = 0.01
r, L = km.R_NOMINAL, km.L_NOMINAL
PHI_MAX = km.PHI_MAX
EPS_MESIN = np.finfo(float).eps          # ~2.2e-16, ketelitian angka float64

BIRU, ORANYE, HIJAU_TOSKA, MERAH = "#257de0", "#f47230", "#00b894", "#ec4647"
ABU, HITAM = "#666666", "#191919"
plt.rcParams.update({
    "figure.dpi": 110, "savefig.dpi": 150, "font.size": 10,
    "axes.edgecolor": "#bbbbbb", "axes.labelcolor": HITAM,
    "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.8,
    "xtick.color": ABU, "ytick.color": ABU, "lines.linewidth": 2,
    "axes.spines.top": False, "axes.spines.right": False,
})


def tulis_csv(nama_file, kolom, baris_list):
    """Menulis tabel ke CSV (UTF-8 + BOM agar aman di Windows/Excel)."""
    with open(os.path.join(FOLDER, nama_file), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(kolom)
        w.writerows(baris_list)


# ===========================================================================
# UJI 1. KONSISTENSI TINGKAT MATRIKS
# ===========================================================================
def uji_matriks():
    Jw = km.matriks_Jw(r, L)
    Jw_inv = km.matriks_Jw_inv(r, L)
    I = np.eye(2)

    hasil1 = Jw @ Jw_inv          # harus = I
    hasil2 = Jw_inv @ Jw          # harus = I juga
    # Norma Frobenius dari selisih terhadap I: ukuran "seberapa jauh dari I"
    err1 = np.linalg.norm(hasil1 - I)
    err2 = np.linalg.norm(hasil2 - I)
    det = np.linalg.det(Jw)

    print("=" * 70)
    print("UJI 1. KONSISTENSI MATRIKS  (r = %.2f m, L = %.2f m)" % (r, L))
    print("=" * 70)
    print("Jw      =\n", Jw)
    print("Jw^-1   =\n", Jw_inv)
    print("det(Jw) = %.6f   (rumus: -r^2/L = %.6f)" % (det, -r**2 / L))
    print("Jw . Jw^-1 =\n", np.round(hasil1, 12), "\n  ||Jw.Jw^-1 - I|| = %.2e" % err1)
    print("Jw^-1 . Jw =\n", np.round(hasil2, 12), "\n  ||Jw^-1.Jw - I|| = %.2e" % err2)

    tulis_csv("uji_matriks.csv",
              ["besaran", "a11", "a12", "a21", "a22", "norma_selisih_dari_I"],
              [["Jw"] + list(np.round(Jw.ravel(), 6)) + [""],
               ["Jw_inv"] + list(np.round(Jw_inv.ravel(), 6)) + [""],
               ["Jw . Jw_inv"] + list(hasil1.ravel()) + [f"{err1:.2e}"],
               ["Jw_inv . Jw"] + list(hasil2.ravel()) + [f"{err2:.2e}"]])


# ===========================================================================
# UJI 2. KONSISTENSI TINGKAT KECEPATAN (bolak-balik IK -> FK)
# ===========================================================================
def bolak_balik(v_cmd, w_cmd, metode):
    """IK -> saturasi -> FK. Mengembalikan kecepatan roda dan (v, w) hasil."""
    pR, pL = km.inverse_kinematics(v_cmd, w_cmd, r, L)
    pR, pL = km.saturasi(pR, pL, PHI_MAX, metode)
    v, w = km.forward_kinematics(pR, pL, r, L)
    return pR, pL, v, w


# Kasus uji: (nama, v* [m/s], w* [rad/s])
KASUS = [
    ("Lurus maju",                0.30,  0.0),
    ("Mundur lurus",             -0.25,  0.0),
    ("Putar di tempat (CCW)",     0.00,  2.0),
    ("Belok kiri",                0.20,  1.0),
    ("Belok kanan",               0.20, -1.0),
    ("Contoh materi (8,4)",       0.30,  2 / 3),
    ("Melebihi batas: belok",     0.45,  1.5),
    ("Melebihi batas: putar",     0.00,  5.0),
    ("Melebihi batas: lurus",     0.70,  0.0),
]


def uji_bolak_balik():
    print("\n" + "=" * 70)
    print("UJI 2. BOLAK-BALIK  (v*, w*) -> IK -> [saturasi] -> FK -> (v, w)")
    print("=" * 70)
    print(f"{'Kasus':26s} {'v*':>6s} {'w*':>6s} {'phiR':>7s} {'phiL':>7s} "
          f"{'err tanpa':>10s} {'err clip':>9s} {'err skala':>9s}")

    baris_csv = []
    for nama, v_cmd, w_cmd in KASUS:
        data = {}
        for metode in ("tanpa", "clip", "skala"):
            pR, pL, v, w = bolak_balik(v_cmd, w_cmd, metode)
            # error = jarak antara (v, w) hasil dan (v*, w*) yang diminta
            data[metode] = (pR, pL, v, w, abs(v - v_cmd), abs(w - w_cmd))
        pR0, pL0 = data["tanpa"][:2]
        # ringkas: error total = |ev| + |ew|
        e = {m: data[m][4] + data[m][5] for m in data}
        print(f"{nama:26s} {v_cmd:6.2f} {w_cmd:6.2f} {pR0:7.2f} {pL0:7.2f} "
              f"{e['tanpa']:10.1e} {e['clip']:9.3f} {e['skala']:9.3f}")
        baris = [nama, v_cmd, round(w_cmd, 4), round(pR0, 4), round(pL0, 4),
                 "ya" if max(abs(pR0), abs(pL0)) > PHI_MAX else "tidak"]
        for m in ("tanpa", "clip", "skala"):
            _, _, v, w, ev, ew = data[m]
            baris += [round(v, 4), round(w, 4), f"{ev:.2e}", f"{ew:.2e}"]
        baris_csv.append(baris)

    kolom = ["kasus", "v_target", "w_target", "phiR_IK", "phiL_IK", "melebihi_batas"]
    for m in ("tanpa", "clip", "skala"):
        kolom += [f"v_{m}", f"w_{m}", f"err_v_{m}", f"err_w_{m}"]
    tulis_csv("uji_bolak_balik.csv", kolom, baris_csv)

    # --- Uji acak: 100.000 pasangan (v*, w*) tanpa batas ------------------
    rng = np.random.default_rng(1)
    v_acak = rng.uniform(-1, 1, 100_000)
    w_acak = rng.uniform(-10, 10, 100_000)
    U = km.matriks_Jw_inv(r, L) @ np.vstack([v_acak, w_acak])   # IK (sekaligus)
    Xi = km.matriks_Jw(r, L) @ U                                # FK (sekaligus)
    err_v = np.abs(Xi[0] - v_acak).max()
    err_w = np.abs(Xi[1] - w_acak).max()
    print(f"\nUji acak 100.000 pasangan (tanpa batas): "
          f"error maks v = {err_v:.1e} m/s, error maks w = {err_w:.1e} rad/s")
    print(f"(sebagai pembanding, ketelitian float64 = {EPS_MESIN:.1e})")


def peta_error_saturasi():
    """Peta error |v - v*| dan |w - w*| di seluruh bidang (v*, w*)."""
    v_grid = np.linspace(-0.9, 0.9, 241)
    w_grid = np.linspace(-6.0, 6.0, 241)
    V, W = np.meshgrid(v_grid, w_grid)

    def hitung(metode):
        EV = np.zeros_like(V); EW = np.zeros_like(V)
        for i in range(V.shape[0]):
            for j in range(V.shape[1]):
                _, _, v, w = bolak_balik(V[i, j], W[i, j], metode)
                EV[i, j] = abs(v - V[i, j]); EW[i, j] = abs(w - W[i, j])
        return EV, EW

    peta = {m: hitung(m) for m in ("tanpa", "clip", "skala")}
    maks_tanpa = max(peta["tanpa"][0].max(), peta["tanpa"][1].max())

    # Daerah layak (feasible): |v +/- (L/2) w| <= r * PHI_MAX  -> belah ketupat
    vb, wb = r * PHI_MAX, r * PHI_MAX / (L / 2)
    ketupat = [(vb, 0), (0, wb), (-vb, 0), (0, -wb)]

    fig, axs = plt.subplots(2, 2, figsize=(12, 9.5), sharex=True, sharey=True)
    batas_warna = [max(peta["clip"][0].max(), peta["skala"][0].max()),
                   max(peta["clip"][1].max(), peta["skala"][1].max())]
    for baris, (metode, label) in enumerate([("clip", "Clipping per roda"),
                                             ("skala", "Penskalaan (rasio tetap)")]):
        for kol, (besaran, satuan) in enumerate([("v", "m/s"), (r"\omega", "rad/s")]):
            ax = axs[baris, kol]
            gambar = ax.pcolormesh(V, W, peta[metode][kol], cmap="Blues",
                                   vmin=0, vmax=batas_warna[kol], shading="auto")
            ax.add_patch(Polygon(ketupat, closed=True, fill=False,
                                 ec=MERAH, lw=1.5, ls="--"))
            ax.set_title(f"{label}: error ${besaran}$  (${besaran}-{besaran}^*$, {satuan})",
                         fontsize=10, loc="left")
            ax.grid(False)
            cb = fig.colorbar(gambar, ax=ax, shrink=0.9)
            cb.set_label(f"|error| ({satuan})")
            if baris == 1:
                ax.set_xlabel(r"$v^*$ yang diminta (m/s)")
            if kol == 0:
                ax.set_ylabel(r"$\omega^*$ yang diminta (rad/s)")
    axs[0, 0].text(0, 0, "daerah layak\n(error = 0)", ha="center", va="center",
                   fontsize=9, color=HITAM)
    fig.suptitle("Peta error bolak-balik IK -> saturasi -> FK di bidang perintah (v*, ω*)\n"
                 "Garis putus merah = batas daerah layak " + r"$|\dot\varphi_R|, |\dot\varphi_L| \leq$" + f" {PHI_MAX:.0f} rad/s.   "
                 f"Tanpa batas: error maks = {maks_tanpa:.1e} di seluruh bidang",
                 fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(FOLDER, "peta_error_saturasi.png"))
    plt.close(fig)
    print(f"Peta error: tanpa batas error maks = {maks_tanpa:.1e}; "
          f"clip maks ev = {peta['clip'][0].max():.3f}, ew = {peta['clip'][1].max():.3f}; "
          f"skala maks ev = {peta['skala'][0].max():.3f}, ew = {peta['skala'][1].max():.3f}")


# ===========================================================================
# UJI 3. KONSISTENSI TINGKAT LINTASAN
# ===========================================================================
def lintasan_referensi(profil, T):
    """Lintasan ideal: integrasi langsung dari (v*, w*), TANPA melewati roda."""
    n = int(round(T / DT))
    q = np.zeros((n + 1, 3))
    for k in range(n):
        v, w = profil(k * DT)
        q[k + 1] = km.langkah_pose(q[k], v, w, DT)
    return q


def buat_profil_angka8(v, R):
    w = v / R
    T1 = 2 * np.pi / w
    return (lambda t: (v, w) if t < T1 else (v, -w)), 2 * T1


def uji_lintasan():
    print("\n" + "=" * 70)
    print("UJI 3. LINTASAN  referensi (v*, w*) vs IK -> FK")
    print("=" * 70)
    kasus = [("Angka 8 normal (v=0.25, R=0.4)", 0.25, 0.40),
             ("Angka 8 cepat  (v=0.45, R=0.3)", 0.45, 0.30)]

    fig, axs = plt.subplots(2, 2, figsize=(12.5, 10),
                            gridspec_kw={"width_ratios": [1, 1.25]})
    baris_csv = []
    gaya = {"tanpa": ("IK -> FK tanpa batas", BIRU, "--"),
            "clip": ("IK -> clipping -> FK", ORANYE, "-"),
            "skala": ("IK -> penskalaan -> FK", HIJAU_TOSKA, "-")}
    for i, (nama, v, R) in enumerate(kasus):
        profil, T = buat_profil_angka8(v, R)
        q_ref = lintasan_referensi(profil, T)
        ax_l, ax_e = axs[i]
        ax_l.plot(q_ref[:, 0], q_ref[:, 1], color=ABU, lw=5, alpha=0.35,
                  label="Referensi (v*, ω*) langsung")
        for metode, (label, warna, ls) in gaya.items():
            h = km.simulasi(profil, T, DT, jenis="perintah", metode=metode)
            # error posisi pada setiap saat: jarak antara posisi hasil dan referensi
            e_pos = np.hypot(h["x"] - q_ref[:, 0], h["y"] - q_ref[:, 1])
            e_th = np.degrees(np.abs(h["theta"] - q_ref[:, 2]))
            maks_phi = max(abs(h["phiR"]).max(), abs(h["phiL"]).max())
            ax_l.plot(h["x"], h["y"], color=warna, ls=ls, label=label)
            # skala log tidak bisa menampilkan 0 -> beri lantai 1e-18
            ax_e.semilogy(h["t"], np.maximum(e_pos, 1e-18), color=warna, ls=ls, label=label)
            baris_csv.append([nama, metode, round(maks_phi, 3), f"{e_pos[-1]:.2e}",
                              f"{e_pos.max():.2e}", f"{e_th.max():.2e}"])
            print(f"{nama:32s} {metode:6s} max|phi| = {maks_phi:6.2f}  "
                  f"error posisi akhir = {e_pos[-1]:.2e} m  maks = {e_pos.max():.2e} m  "
                  f"error theta maks = {e_th.max():.2e} deg")
        ax_l.plot(0, 0, "o", color=HITAM, ms=7)
        ax_l.set_aspect("equal", adjustable="datalim")
        ax_l.set_xlabel("x (m)"); ax_l.set_ylabel("y (m)")
        ax_l.set_title(nama + ("   (semua garis berimpit)" if i == 0 else ""),
                       fontsize=10, loc="left")
        ax_e.axhline(1e-12, color=ABU, lw=1, ls=":")
        ax_e.text(0, 2e-12, " batas 'nol secara numerik' (1e-12)", color=ABU, fontsize=8)
        ax_e.set_ylim(1e-18, 10)
        ax_e.set_xlabel("waktu t (s)"); ax_e.set_ylabel("error posisi (m), skala log")
        ax_e.set_title("Jarak posisi terhadap lintasan referensi", fontsize=10, loc="left")
    axs[0, 0].legend(loc="upper left", fontsize=8, frameon=False)
    axs[0, 1].legend(loc="center right", fontsize=8, frameon=False)
    fig.suptitle("Konsistensi forward-inverse pada tingkat lintasan\n"
                 "Normal: semua roda di bawah batas.  Cepat: IK meminta 13,5 rad/s > batas 10 rad/s",
                 fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(FOLDER, "konsistensi_lintasan.png"))
    plt.close(fig)

    tulis_csv("ringkasan_lintasan.csv",
              ["kasus", "metode", "max_phi_rad_s", "error_posisi_akhir_m",
               "error_posisi_maks_m", "error_theta_maks_deg"], baris_csv)


if __name__ == "__main__":
    uji_matriks()
    uji_bolak_balik()
    peta_error_saturasi()
    uji_lintasan()
    print(f"\nSemua grafik dan tabel tersimpan di: {FOLDER}")
