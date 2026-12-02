"""
kinematika.py
=============
Modul MODEL kinematika robot differential-drive.

File ini berisi semua rumus dari Tahap 1 (penurunan FK & IK) dalam bentuk
fungsi Python. File lain (simulasi mode gerak, uji konsistensi, analisis
sensitivitas, dan versi animasi) cukup meng-import modul ini, sehingga
rumusnya hanya ditulis SATU kali.

Notasi (sama dengan materi kuliah):
    r        : jari-jari roda [m]
    L        : jarak pusat roda kanan-kiri [m]
    phiR,phiL: kecepatan sudut roda kanan/kiri [rad/s]   (φ̇R, φ̇L)
    v        : kecepatan linear robot [m/s]
    w        : kecepatan sudut robot  [rad/s]            (ω)
    q        : pose robot [x, y, theta] di koordinat dunia
"""

import numpy as np

# ---------------------------------------------------------------------------
# Parameter nominal robot (sama dengan contoh di materi kuliah)
# ---------------------------------------------------------------------------
R_NOMINAL = 0.05      # jari-jari roda 5 cm
L_NOMINAL = 0.30      # jarak antarroda 30 cm
PHI_MAX = 10.0        # batas kecepatan sudut roda [rad/s] (~95 rpm)


# ===========================================================================
# 1. MATRIKS JACOBIAN RODA  (persamaan 5 dan 10 di dokumen Tahap 1)
# ===========================================================================
def matriks_Jw(r, L):
    """Matriks forward kinematics Jw:  [v, w]^T = Jw @ [phiR, phiL]^T"""
    return np.array([[r / 2,  r / 2],
                     [r / L, -r / L]])


def matriks_Jw_inv(r, L):
    """Matriks inverse kinematics Jw^-1:  [phiR, phiL]^T = Jw^-1 @ [v, w]^T
    (hasil invers analitik, bukan np.linalg.inv, supaya sama dengan rumus)"""
    return np.array([[1 / r,  L / (2 * r)],
                     [1 / r, -L / (2 * r)]])


# ===========================================================================
# 2. FORWARD & INVERSE KINEMATICS
# ===========================================================================
def forward_kinematics(phiR, phiL, r=R_NOMINAL, L=L_NOMINAL):
    """Kecepatan roda -> kecepatan robot (v, w).  ξ = Jw · uφ"""
    v, w = matriks_Jw(r, L) @ np.array([phiR, phiL])
    return v, w


def inverse_kinematics(v, w, r=R_NOMINAL, L=L_NOMINAL):
    """Kecepatan robot (v, w) -> kecepatan roda.  uφ = Jw^-1 · ξ"""
    phiR, phiL = matriks_Jw_inv(r, L) @ np.array([v, w])
    return phiR, phiL


# ===========================================================================
# 3. BATAS KECEPATAN RODA (SATURASI)
# ===========================================================================
# Motor punya kecepatan maksimum |phi| <= PHI_MAX. Kalau hasil IK melebihi
# batas, ada dua cara umum untuk membatasinya:
#
#   a) CLIPPING  : tiap roda dipotong sendiri-sendiri ke ±PHI_MAX.
#                  Sederhana, TETAPI perbandingan phiR/phiL berubah, sehingga
#                  jari-jari belok R = v/w ikut berubah -> lintasan melenceng.
#
#   b) PENSKALAAN: kedua roda dikalikan faktor yang SAMA sehingga roda
#                  tercepat tepat = PHI_MAX. Perbandingan phiR/phiL tetap,
#                  jadi bentuk lintasan (R) tetap; robot hanya lebih lambat.
def saturasi(phiR, phiL, phi_max=PHI_MAX, metode="skala"):
    """Membatasi kecepatan roda. metode: 'tanpa', 'clip', atau 'skala'."""
    if metode == "tanpa":
        return phiR, phiL
    if metode == "clip":
        return (float(np.clip(phiR, -phi_max, phi_max)),
                float(np.clip(phiL, -phi_max, phi_max)))
    if metode == "skala":
        terbesar = max(abs(phiR), abs(phiL))
        if terbesar <= phi_max:          # masih di dalam batas: tidak diubah
            return phiR, phiL
        k = phi_max / terbesar           # faktor skala (< 1)
        return phiR * k, phiL * k
    raise ValueError("metode harus 'tanpa', 'clip', atau 'skala'")


# ===========================================================================
# 4. INTEGRASI POSE  (persamaan 13: integrasi eksak, v & w konstan per Δt)
# ===========================================================================
def langkah_pose(q, v, w, dt):
    """Menghitung pose berikutnya q_{k+1} dari q_k dengan integrasi eksak."""
    x, y, th = q
    if abs(w) < 1e-9:
        # w ≈ 0 -> gerak lurus (limit dari rumus eksak)
        x_baru = x + v * dt * np.cos(th)
        y_baru = y + v * dt * np.sin(th)
    else:
        x_baru = x + (v / w) * (np.sin(th + w * dt) - np.sin(th))
        y_baru = y - (v / w) * (np.cos(th + w * dt) - np.cos(th))
    th_baru = th + w * dt
    return np.array([x_baru, y_baru, th_baru])


# ===========================================================================
# 5. SIMULATOR
# ===========================================================================
def simulasi(profil, T, dt=0.01, jenis="roda", q0=(0.0, 0.0, 0.0),
             r=R_NOMINAL, L=L_NOMINAL, phi_max=PHI_MAX, metode="skala",
             r_ctrl=None, L_ctrl=None):
    """
    Menjalankan simulasi gerak robot dari t = 0 sampai T.

    profil : fungsi waktu.
             - jenis='roda'    -> profil(t) mengembalikan (phiR, phiL)
             - jenis='perintah'-> profil(t) mengembalikan (v*, w*), lalu
                                  dikonversi ke kecepatan roda dengan IK.
    r, L   : parameter robot "asli" (dipakai FK untuk menggerakkan robot).
    r_ctrl, L_ctrl : parameter yang dipakai controller untuk IK.
             Default = sama dengan r, L. (Nanti dipakai di analisis
             sensitivitas: controller pakai nilai nominal, robot asli beda.)
    metode : cara saturasi kecepatan roda ('tanpa', 'clip', 'skala').

    Mengembalikan dict berisi array t, x, y, theta, phiR, phiL, v, w.
    """
    r_ctrl = r if r_ctrl is None else r_ctrl
    L_ctrl = L if L_ctrl is None else L_ctrl

    n = int(round(T / dt))
    t = np.arange(n + 1) * dt
    q = np.zeros((n + 1, 3))
    q[0] = q0
    phiR = np.zeros(n + 1); phiL = np.zeros(n + 1)
    v = np.zeros(n + 1);    w = np.zeros(n + 1)

    for k in range(n + 1):
        # (1) tentukan kecepatan roda pada saat t_k
        if jenis == "roda":
            pR, pL = profil(t[k])
        else:  # jenis == "perintah": IK dari (v*, w*)
            v_cmd, w_cmd = profil(t[k])
            pR, pL = inverse_kinematics(v_cmd, w_cmd, r_ctrl, L_ctrl)
        # (2) batasi kecepatan roda sesuai kemampuan motor
        pR, pL = saturasi(pR, pL, phi_max, metode)
        # (3) FK: kecepatan roda -> kecepatan robot (pakai parameter asli)
        vk, wk = forward_kinematics(pR, pL, r, L)
        phiR[k], phiL[k], v[k], w[k] = pR, pL, vk, wk
        # (4) integrasi pose ke langkah berikutnya
        if k < n:
            q[k + 1] = langkah_pose(q[k], vk, wk, dt)

    return {"t": t, "x": q[:, 0], "y": q[:, 1], "theta": q[:, 2],
            "phiR": phiR, "phiL": phiL, "v": v, "w": w}
