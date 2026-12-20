"""
Pengendali PID diskret (dipakai juga sebagai P dan PI: cukup isi ki=0 / kd=0).

    u(t) = Kp*e(t) + Ki*∫e dt + Kd*de/dt

Dibuat untuk loop kamera yang lambat dan tidak teratur (Pi 3: ~1-6 FPS), jadi:
  - dt diukur dari waktu nyata antar-update (bukan dianggap tetap)
  - jeda terlalu lama (> dt_maks, mis. robot sempat putar di tempat / target hilang)
    -> integral & turunan dimulai ulang, supaya tidak ada lonjakan
  - anti-windup: integral dibatasi (i_maks) dan berhenti menumpuk saat output jenuh
  - turunan diberi low-pass filter karena posisi box YOLO bergetar dari frame ke frame
"""


class PID:
    def __init__(self, kp, ki=0.0, kd=0.0, u_maks=100.0, i_maks=None, d_filter=0.5, dt_maks=1.5):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.u_maks = u_maks
        self.i_maks = u_maks if i_maks is None else i_maks
        self.d_filter = d_filter          # 0 = tanpa filter, 0.9 = sangat halus (lebih lambat bereaksi)
        self.dt_maks = dt_maks
        self.reset()

    @property
    def mode(self):
        return "P" + ("I" if self.ki else "") + ("D" if self.kd else "")

    def reset(self):
        self.i = 0.0                      # kontribusi integral (sudah dalam satuan output, % PWM)
        self.d = 0.0                      # turunan error yang sudah difilter (satuan error/detik)
        self.e_lama = None
        self.t_lama = None
        self.terakhir = None              # dict suku P, I, D, u (untuk log)

    def update(self, e, now):
        dt = None if self.t_lama is None else now - self.t_lama
        if dt is not None and (dt <= 0 or dt > self.dt_maks):
            self.reset()
            dt = None

        p = self.kp * e
        i_baru = self.i
        if dt is not None:
            i_baru = max(-self.i_maks, min(self.i_maks, self.i + self.ki * e * dt))
            d_mentah = (e - self.e_lama) / dt
            self.d = self.d_filter * self.d + (1 - self.d_filter) * d_mentah
        d = self.kd * self.d

        u = p + i_baru + d
        jenuh = abs(u) > self.u_maks
        u = max(-self.u_maks, min(self.u_maks, u))
        # anti-windup (conditional integration): kalau output jenuh dan error masih mendorong ke arah yang
        # sama, integral TIDAK ditambah
        if not (jenuh and e * u > 0):
            self.i = i_baru

        self.e_lama, self.t_lama = e, now
        self.terakhir = {"mode": self.mode, "e": e, "p": p, "i": self.i, "d": d, "u": u,
                         "dt": dt if dt is not None else 0.0}
        return u
