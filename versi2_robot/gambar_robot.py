"""
gambar_robot.py
===============
Menggambar robot differential-drive (tampak atas) di matplotlib dan
menggerakkannya sesuai pose (x, y, theta).

Bagian robot yang digambar (koordinat BADAN robot, satuan meter):
    - badan (chassis)  : persegi panjang di tengah
    - roda kanan & kiri: persegi panjang hitam di y_b = -L/2 dan +L/2,
                         panjangnya 2r (diameter roda)
    - caster           : lingkaran kecil di depan (hanya penopang)
    - panah arah hadap : menunjukkan sumbu x_b (arah maju robot)
    - panah kecepatan roda (opsional): panjangnya sebanding vR dan vL,
                         sehingga terlihat kenapa robot berbelok
    - titik ICR (opsional): pusat putar sesaat, R = v / w

Cara kerja animasi: semua bagian dibuat SEKALI dalam koordinat badan.
Setiap frame, kita hanya mengganti transformasinya:
    koordinat dunia = Rotasi(theta) * koordinat badan + [x, y]
"""

import numpy as np
from matplotlib.patches import Rectangle, Circle, Polygon
from matplotlib.transforms import Affine2D


class RobotGambar:
    def __init__(self, ax, r, L, warna="#257de0", tampil_panah_roda=True,
                 tampil_icr=True, skala_panah=0.6, alpha=1.0):
        """
        ax         : axes matplotlib tempat robot digambar
        r, L       : jari-jari roda dan jarak antarroda (menentukan ukuran gambar)
        warna      : warna badan robot
        skala_panah: panjang panah kecepatan roda = skala_panah * v_roda [m per (m/s)]
        """
        self.ax = ax
        self.r, self.L = r, L
        self.skala = skala_panah
        self.tampil_panah_roda = tampil_panah_roda
        self.tampil_icr = tampil_icr

        # ---- ukuran badan (dibuat proporsional terhadap L) -----------------
        lebar_badan = 0.80 * L            # badan berada di antara kedua roda
        pjg_badan = 0.85 * L
        lebar_roda = 0.10 * L
        self.patches = []

        # Badan robot (titik asal = tengah poros roda)
        badan = Rectangle((-0.35 * pjg_badan, -lebar_badan / 2), pjg_badan, lebar_badan,
                          fc=warna, ec="#191919", lw=1.2, alpha=0.85 * alpha, zorder=5)
        # Roda kanan (y_b = -L/2) dan roda kiri (y_b = +L/2)
        roda_R = Rectangle((-r, -L / 2 - lebar_roda / 2), 2 * r, lebar_roda,
                           fc="#191919", ec="#191919", alpha=alpha, zorder=6)
        roda_L = Rectangle((-r, +L / 2 - lebar_roda / 2), 2 * r, lebar_roda,
                           fc="#191919", ec="#191919", alpha=alpha, zorder=6)
        # Caster di bagian depan
        caster = Circle((0.53 * pjg_badan, 0), 0.05 * L, fc="white", ec="#191919",
                        lw=1, alpha=alpha, zorder=6)
        # Segitiga penunjuk arah hadap (di atas badan)
        panah = Polygon([(0.38 * pjg_badan, 0), (-0.12 * pjg_badan, 0.11 * L),
                         (-0.12 * pjg_badan, -0.11 * L)], closed=True,
                        fc="white", ec="none", alpha=0.95 * alpha, zorder=7)
        # Titik tengah poros (titik yang posisinya = (x, y))
        pusat = Circle((0, 0), 0.03 * L, fc="#191919", alpha=alpha, zorder=8)

        for p in (badan, roda_R, roda_L, caster, panah, pusat):
            ax.add_patch(p)
            self.patches.append(p)

        # ---- panah kecepatan roda (vR merah-oranye, vL ungu) ----------------
        self.panah_roda = None
        if tampil_panah_roda:
            self.panah_roda = ax.quiver([0, 0], [0, 0], [0, 0], [0, 0],
                                        color=["#f47230", "#6a4ce2"],
                                        angles="xy", scale_units="xy", scale=1,
                                        width=0.006, zorder=9)

        # ---- titik ICR + garis ke pusat robot ------------------------------
        self.icr_titik, = ax.plot([], [], "x", color="#ec4647", ms=9, mew=2, zorder=9)
        self.icr_garis, = ax.plot([], [], ":", color="#ec4647", lw=1, zorder=4)

    def update(self, x, y, th, phiR=0.0, phiL=0.0):
        """Memindahkan robot ke pose (x, y, th) dan memperbarui panah/ICR."""
        T = Affine2D().rotate(th).translate(x, y) + self.ax.transData
        for p in self.patches:
            p.set_transform(T)

        c, s = np.cos(th), np.sin(th)
        vR, vL = self.r * phiR, self.r * phiL           # kecepatan tangensial roda

        if self.panah_roda is not None:
            # posisi roda di dunia: pusat +/- (L/2) * arah y_b, dengan y_b = (-s, c)
            xR, yR = x + (self.L / 2) * s, y - (self.L / 2) * c
            xL, yL = x - (self.L / 2) * s, y + (self.L / 2) * c
            self.panah_roda.set_offsets([[xR, yR], [xL, yL]])
            self.panah_roda.set_UVC([self.skala * vR * c, self.skala * vL * c],
                                    [self.skala * vR * s, self.skala * vL * s])

        if self.tampil_icr:
            v = (vR + vL) / 2
            w = (vR - vL) / self.L
            if abs(w) > 1e-6 and abs(v / w) < 3.0:      # ICR hanya digambar jika dekat
                R = v / w
                xi, yi = x - R * s, y + R * c           # ICR berada di sumbu y_b
                self.icr_titik.set_data([xi], [yi])
                self.icr_garis.set_data([x, xi], [y, yi])
            else:
                self.icr_titik.set_data([], [])
                self.icr_garis.set_data([], [])

    def artists(self):
        a = list(self.patches) + [self.icr_titik, self.icr_garis]
        if self.panah_roda is not None:
            a.append(self.panah_roda)
        return a
