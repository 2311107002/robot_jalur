# =====================================================================
#  KONFIGURASI ROBOT DETEKSI DAUN BERJALUR (Raspberry Pi 3B+, C270, 2 servo pan-tilt, L298N, 4WD)
#  Gabungan: logika servo + webcam dari tracking_daun, pin motor & model dari robot_daun.
#  Satuan: cm, derajat, detik. Kecepatan motor: perintah 0..100.
# =====================================================================

# ---------------------------------------------------------------------
# 1. KAMERA
# ---------------------------------------------------------------------
CAMERA_INDEX = 0
FRAME_W, FRAME_H = 320, 240
CAMERA_FPS = 30
JEDA_KAMERA_S = 0.3            # setelah robot berhenti, hanya deteksi dari frame sesudah jeda ini yang dipakai
CAM_TINGGI_CM = 18.0           # tinggi lensa dari lantai (untuk memperkirakan jarak daun)   <-- UKUR
CAM_DFOV_DEG = 55.0            # sudut pandang diagonal C270 (spesifikasi Logitech)

# ---------------------------------------------------------------------
# 2. MODEL YOLO (NCNN)
# ---------------------------------------------------------------------
MODEL_DIR = "models/daun_mark"           # daun + mark, model utama (dipakai saat mengunci daun / mark)
MODEL_CARI_DIR = "models/daun_192x256"   # model kecil saat MENJELAJAH (lebih cepat). None = pakai MODEL_DIR
COCO_MODEL = "models/coco"               # Manusia + Object (halangan). None = tanpa penghindaran
THREADS = 3                              # thread NCNN (1 core Pi 3 disisakan untuk kamera, servo, motor)
CONF_DAUN = 0.40
CONF_MARK = 0.40
CONF_COCO = 0.40
IOU_NMS = 0.50
# Kelas COCO yang dianggap HALANGAN ("Object"). 'person' selalu dianggap "Manusia".
# 'bottle' sengaja tidak dimasukkan (mark = botol), 'potted plant' tidak (sering tertukar dengan daun).
COCO_OBJECT_CLASSES = ["chair", "couch", "bench", "dining table", "bicycle", "motorcycle", "car",
                       "dog", "cat", "backpack", "handbag", "suitcase", "umbrella"]

# ---------------------------------------------------------------------
# 3. SERVO KAMERA (dari tracking_daun, PWM hardware)
# ---------------------------------------------------------------------
SERVO_PAN_PIN  = 12            # servo BAWAH (geleng). GPIO 12 = pin fisik 32, GPIO 13 = pin fisik 33. Atur: python kalibrasi_rumah.py
SERVO_TILT_PIN = 13            # servo ATAS  (angguk)
SERVO_MIN_PULSE = 0.0005
SERVO_MAX_PULSE = 0.0025
PAN_RUMAH  = 115               # TIDAK dipakai untuk posisi awal lagi -> lihat POSISI_PAN di servo.py
TILT_RUMAH = 170               # TIDAK dipakai untuk posisi awal lagi -> lihat POSISI_TILT di servo.py
PAN_BATAS  = (60, 170)
TILT_BATAS = (160, 180)
PAN_TAMBAH_KE_KANAN = True
TILT_TAMBAH_KE_ATAS = True
JEDA_SETELAH_GERAK_S = 0.15    # tunggu servo berhenti sebelum frame dipakai

# --- 5 KOLOM + KOTAK TENGAH (sama dengan tracking_daun)
JUMLAH_KOLOM = 5
KOTAK_TENGAH_LEBAR = 0.6
KOTAK_TENGAH_TINGGI = 0.30
LANGKAH_KOLOM_LUAR = 6         # derajat pan, daun di kolom 1/5
LANGKAH_KOLOM_DALAM = 3        # derajat pan, daun di kolom 2/4
LANGKAH_HALUS = 2              # derajat pan, daun di kolom 3 belum di kotak tengah
LANGKAH_DERAJAT = 3            # derajat tilt per langkah (kolom 3)
# --- template matching saat mengunci (sama dengan tracking_daun)
TEMPLATE_SKOR_MIN = 0.55
TEMPLATE_RADIUS_PX = 40
TEMPLATE_UKURAN_MIN = 12

# ---------------------------------------------------------------------
# 4. MOTOR (L298N, hasil kalibrasi robot_daun 19 Des 2026)
# ---------------------------------------------------------------------
MOTOR_KIRI  = {"maju": 10, "mundur": 9,  "enable": 11}   # motor B (IN3, IN4, ENB) = sisi KIRI
MOTOR_KANAN = {"maju": 22, "mundur": 27, "enable": 23}   # motor A (IN2, IN1, ENA) = sisi KANAN, arah dibalik
MOTOR_REM = True               # kecepatan 0 = motor direm (berhenti lebih tepat)
MOTOR_PWM_HZ = 1000
MOTOR_PWM_MIN = 45             # % duty terkecil yang membuat robot berjalan   <-- kalibrasi_motor.py: cari
MOTOR_KICK_S = 0.15            # 100 % sebentar saat mulai bergerak (lawan gesek statis). 0 = mati
MOTOR_KICK_PUTAR = False       # kick juga saat putar di tempat? False: putar 90° tidak kebablasan (hasil uji: 90 -> 135)
MOTOR_SKALA_KIRI = 1.0         # koreksi supaya jalan lurus                     <-- kalibrasi_motor.py: lurus
MOTOR_SKALA_KANAN = 1.0

# ---------------------------------------------------------------------
# 5. KECEPATAN TIAP KONDISI + HASIL UKUR (isi lewat: python kalibrasi_motor.py)
#    HASIL KALIBRASI 20 Des 2026:
#      ukur j 3 pada kecepatan 50 = 131 cm  -> 43.7 cm/s pada kecepatan 50 (dipakai keruk & buang yang juga 50)
#      ukurputar 2 = 2 putaran + 90° (810°) -> 405 °/s pada kecepatan putar 75
#      jelajah diturunkan ke 5 (50 terlalu cepat untuk kamera) -> cm/s pada 5 BELUM DIUKUR (perkiraan)
#    Robot tidak punya encoder: jarak dihitung dari WAKTU x kecepatan terukur. Ukur ulang tiap kali
#    kecepatan diubah, kalau tidak jarak jalur dan sudut belok akan meleset.
# ---------------------------------------------------------------------
SPEED_JELAJAH = 5              # berjalan di jalur (pelan). Cek robot tetap bergerak di lantai, tidak macet
JELAJAH_CM_S = 5.0             # cm/detik pada SPEED_JELAJAH   <-- PERKIRAAN, WAJIB UKUR: kalibrasi_motor -> ukur j 3
SPEED_KERUK = 50               # maju menyerok daun (cepat dan kuat)
KERUK_CM_S = 43.7              # cm/detik pada SPEED_KERUK (131 cm / 3 s pada kecepatan 50)
SPEED_BUANG = 50               # maju-mundur saat menumpahkan daun di mark
BUANG_CM_S = 43.7              # cm/detik pada SPEED_BUANG (sama dengan kecepatan 50)
SPEED_PUTAR = 75               # putar di tempat (butuh torsi lebih besar)
PUTAR_DERAJAT_S = 430.0        # derajat/detik pada SPEED_PUTAR setelah motor berputar penuh
PUTAR_TUNDA_S = 0.12           # waktu motor mulai berputar (hilang di awal tiap putaran). Uji 20 Des: kanan 90 -> 45°.
                               # Lama putar = derajat / PUTAR_DERAJAT_S + PUTAR_TUNDA_S. Masih kurang -> naikkan
SPEED_DEKATI = 20              # kecepatan DASAR saat mendekati daun / mark dengan sistem kendali (PID).
                               # cm/s dihitung dengan interpolasi dari titik ukur (5 -> JELAJAH_CM_S, 50 -> 43.7)
PUTAR_JEDA_S = 0.3             # diam sebentar sesudah tiap putaran

# ---------------------------------------------------------------------
# 5b. SISTEM KENDALI ARAH BADAN (motor) saat MAJU MENDEKATI mark / daun   (folder kendali/)
#     error = sudut target di gambar (derajat), output w = kecepatan belok (derajat/detik),
#     diubah ke motor: u = w x SPEED_PUTAR / PUTAR_DERAJAT_S, kiri = dasar + u, kanan = dasar - u
#     Hanya dipakai saat target terlihat kamera. Saat berjalan di jalur tidak ada umpan balik arah (tanpa encoder).
# ---------------------------------------------------------------------
KENDALI_MODE = "PID"           # "PID" | "PI" | "P" | "TANPA" (putar sekali lalu maju lurus) -> bandingkan di laporan
KP_BELOK_P = 0.8               # Kp mode "P" (1/s): belok 0.8 °/s per 1° error
KP_BELOK = 0.8                 # mode PI/PID (1/s). Robot zig-zag / berbelok terlalu tajam -> kecilkan
KI_BELOK = 0.2                 # mode PI/PID (1/s²): menghapus sisa error (motor kiri-kanan tidak sama kuat)
KD_BELOK = 0.1                 # mode PID (tanpa satuan): meredam zig-zag / overshoot
BELOK_I_MAKS = 5               # batas suku integral, dalam perintah motor (anti-windup)
BELOK_U_MAKS = 15              # batas koreksi u, dalam perintah motor (dasar SPEED_DEKATI 20: roda 5..35)
BELOK_D_FILTER = 0.5           # 0..1 low-pass suku D (kotak YOLO bergetar)
KENDALI_TARGET_HILANG_S = 1.0  # target tidak terlihat selama ini -> koreksi dinolkan (maju lurus), PID di-reset

# ---------------------------------------------------------------------
# 6. JALUR (9 jalur, berulang). Titik (x, y) dalam cm, (0, 0) = titik awal robot di TENGAH, menghadap ke ATAS.
#    x positif = kanan, y positif = atas (depan robot saat mulai).
#    LEBAR / TINGGI = jarak antar garis jalur yang dilewati TITIK TENGAH robot (bukan ukuran ruangan):
#    sisakan jarak aman dari tembok.
# ---------------------------------------------------------------------
AREA_LEBAR_CM = 200            # jarak garis kiri ke garis kanan
AREA_TINGGI_CM = 200           # jarak garis bawah ke garis atas


def buat_jalur(lebar=None, tinggi=None):
    """9 jalur sesuai gambar. Jalur 5 diteruskan sampai atas-tengah karena jalur 6 dimulai dari sana."""
    w = (AREA_LEBAR_CM if lebar is None else lebar) / 2
    h = (AREA_TINGGI_CM if tinggi is None else tinggi) / 2
    tengah, atas, bawah = (0, 0), (0, h), (0, -h)
    atas_kiri, bawah_kiri, atas_kanan, bawah_kanan = (-w, h), (-w, -h), (w, h), (w, -h)
    return [
        (1, tengah, atas),               # naik dari titik awal
        (2, atas, atas_kiri),            # ke kiri
        (3, atas_kiri, bawah_kiri),      # turun
        (4, bawah_kiri, bawah),          # ke kanan
        (5, bawah, atas),                # naik, melewati titik tengah, sampai atas
        (6, atas, atas_kanan),           # ke kanan
        (7, atas_kanan, bawah_kanan),    # turun
        (8, bawah_kanan, bawah),         # ke kiri
        (9, bawah, tengah),              # naik ke titik tengah, lalu ulang dari jalur 1
    ]


JALUR = buat_jalur()
JALUR_MULAI = 1                # nomor jalur saat program mulai (robot harus di titik awal jalur itu)
TOLERANSI_GARIS_CM = 10        # setelah menghindar/menyerok: lebih jauh dari ini -> kembali ke garis jalur dulu
KEMBALI_LIHAT_DEPAN_CM = 40    # saat kembali ke garis, tuju titik di garis sejauh ini di depan

# ---------------------------------------------------------------------
# 7. HALANGAN (Manusia + Object dari COCO) -> MENGHINDAR
#    Tanpa sensor jarak: "dekat" ditentukan dari posisi tepi bawah kotak di gambar (kamera datar, tinggi ±18 cm:
#    tepi bawah gambar ≈ 58 cm di depan, 80 % tinggi gambar ≈ 95 cm, 75 % ≈ 115 cm).
# ---------------------------------------------------------------------
HALANGAN_Y_BAWAH = 0.75        # tepi bawah kotak lebih rendah dari 75 % tinggi gambar -> dianggap dekat
HALANGAN_KOLOM = (2, 4)        # halangan menyentuh kolom 2..4 (jalur depan robot) -> harus dihindari
HINDAR_LANGKAH_DEG = 30        # putar menjauh sebesar ini, diulang sampai jalur depan bebas
HINDAR_BEBAS_S = 2.0           # jalur depan harus BEBAS selama ini (tidak ada halangan) sebelum robot maju lagi
HINDAR_MAJU_CM = 40            # maju menjauh setelah jalur bebas
HINDAR_LEWAT_CM = 60           # lalu kembali ke garis jalur sambil melewati halangan (titik tuju di depan)
HINDAR_MAKS_DEG = 120          # sudah berputar sejauh ini dan masih terhalang -> diam menunggu
HINDAR_TUNGGU_S = 5.0          # lama menunggu sebelum mencoba lagi

# ---------------------------------------------------------------------
# 8. DAUN -> KUNCI DENGAN SERVO -> PUTAR BADAN -> KERUK
# ---------------------------------------------------------------------
DAUN_KONFIRMASI = 2            # daun harus terlihat di N deteksi berturut-turut sebelum robot berhenti
DAUN_JARAK_MAKS_CM = 120       # hanya daun yang diperkirakan sedekat ini yang dikejar (jauh = diabaikan dulu,
                               # nanti terlihat lagi saat robot lewat lebih dekat). Butuh CAM_TINGGI_CM yang benar
KUNCI_STABIL = 3               # daun harus di kotak tengah N frame berturut-turut -> terkunci
KUNCI_HILANG_S = 3.0           # daun tidak terlihat selama ini saat mengunci -> batal, lanjut jalan
KUNCI_MAKS_S = 12.0            # mengunci lebih lama dari ini -> batal
KERUK_S = 2.0                  # lama maju menyerok (detik) pada SPEED_KERUK (2 s x 43.7 = ±87 cm)
# Daun yang terlihat jauh tidak terjangkau keruk 3 detik (KERUK_S x KERUK_CM_S cm). Jarak daun diperkirakan dari
# sudut tilt saat terkunci + tinggi kamera; kalau lebih jauh, robot MAJU DULU (kecepatan jelajah) sampai daun berada
# di KERUK_TITIK x jarak keruk, baru menyerok KERUK_S detik. False = langsung menyerok di tempat.
KERUK_DEKATI_DULU = True
KERUK_TITIK = 0.6              # daun dicapai pada 60 % jarak keruk (sisanya mendorong daun masuk rake)
KERUK_JARAK_MAKS_CM = 200      # perkiraan jarak lebih dari ini dianggap tidak tepat -> dibatasi
ABAIKAN_DAUN_SETELAH_KERUK_S = 1.5   # daun diabaikan sebentar sesudah menyerok
PRIORITAS_SAAT_MEMBAWA = "daun"      # membawa daun & melihat daun + mark: "daun" = serok dulu, "mark" = buang dulu

# ---------------------------------------------------------------------
# 9. MARK (botol berisi kain di dekat tembok) -> DEKATI -> BUANG (hanya saat MEMBAWA daun)
# ---------------------------------------------------------------------
MARK_KONFIRMASI = 2            # mark harus terlihat di N deteksi berturut-turut
MARK_LANGKAH_CM = 15           # mendekati mark selangkah demi selangkah (dicek kamera tiap langkah)
MARK_KOREKSI_LUAR_DEG = 12     # mark di kolom 1/5 saat mendekat -> putar badan sebesar ini
MARK_KOREKSI_DALAM_DEG = 6     # mark di kolom 2/4 saat mendekat
MARK_Y_DEKAT = 0.92            # tepi bawah mark di bawah 92 % tinggi gambar -> sudah dekat (±60 cm)
MARK_MAJU_AKHIR_CM = 35        # lalu maju sejauh ini lagi (mark sudah di bawah pandangan kamera)
MARK_HILANG_DETEKSI = 3        # mark tidak terlihat di N deteksi berturut-turut saat mendekat -> batal
BUANG_ULANG = 3                # jumlah maju-mundur saat menumpahkan daun
BUANG_MAJU_CM = 10             # jarak tiap maju (dan mundur)
BUANG_MUNDUR_AKHIR_CM = 15     # mundur menjauhi tumpukan setelah selesai
ABAIKAN_DAUN_SETELAH_BUANG_S = 8.0   # daun diabaikan sesudah membuang (tumpukan di mark tidak diserok lagi)
ABAIKAN_DAUN_DEKAT_MARK = 1.0  # daun di sekitar mark (dalam 1x lebar/tinggi kotak mark) selalu diabaikan
