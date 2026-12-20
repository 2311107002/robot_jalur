# Robot Deteksi Daun Berjalur

Raspberry Pi 3B+, webcam Logitech C270 di 2 servo pan-tilt, driver L298N, 4WD motor TT, rake (sisir) statis di depan.
Gabungan **tracking_daun** (logika servo 5 kolom + webcam, acuan utama) dan **robot_daun** (pin motor hasil kalibrasi,
model YOLOv8n daun/mark, model COCO).

## 1. Skenario

```
            2  ◄────────── ▲ ──────────►  6
   ┌───────────────────────┼───────────────────────┐
   │                       │1                      │
   3                       ● titik awal            7      robot mulai di ●, menghadap ke atas
   │                       │5 / 9                  │      urutan jalur: 1 2 3 4 5 6 7 8 9, lalu ulang
   ▼                       │                       ▼
   └───────────►  4  ──────┴──────  8  ◄───────────┘
```

| Jalur | Dari → ke | | Jalur | Dari → ke |
|---|---|---|---|---|
| 1 | tengah → atas-tengah | | 6 | atas-tengah → atas-kanan |
| 2 | atas-tengah → atas-kiri | | 7 | atas-kanan → bawah-kanan |
| 3 | atas-kiri → bawah-kiri | | 8 | bawah-kanan → bawah-tengah |
| 4 | bawah-kiri → bawah-tengah | | 9 | bawah-tengah → tengah |
| 5 | bawah-tengah → **atas-tengah** | | | |

Jalur 5 diteruskan sampai atas-tengah (melewati titik tengah) karena jalur 6 dimulai dari atas. Semua titik ada di
`buat_jalur()` di `config.py` dan bisa diubah. Ukuran diatur dengan `AREA_LEBAR_CM` dan `AREA_TINGGI_CM`.

### Perilaku (otak.py)

```
 JALAN (kecepatan jelajah) ──(ujung jalur)──► BELOK ──► JALAN jalur berikutnya
   │
   ├─ Manusia / Object dekat di jalur depan ──► HINDAR: putar menjauh 30° berulang sampai jalur depan BEBAS
   │      selama HINDAR_BEBAS_S detik ──► maju menjauh ──► KEMBALI ke garis jalur ──► lanjut jalur yang sama
   │
   ├─ daun (≤ DAUN_JARAK_MAKS_CM) ──► robot DIAM ──► KUNCI: servo membawa daun ke kotak tengah (5 kolom),
   │      jumlah langkah tiap kolom dihitung ──► servo kembali ke posisi default ──► PUTAR badan sebesar sudut pan
   │      ──► (daun jauh: maju dulu) ──► KERUK maju KERUK_S detik ──► MEMBAWA ──► KEMBALI ke jalur ──► JALAN
   │      (masih boleh menyerok lagi sebelum menemukan mark)
   │
   └─ HANYA kalau MEMBAWA: mark terlihat ──► KUNCI mark ──► putar badan ──► DEKATI selangkah demi selangkah
          ──► BUANG: maju-mundur BUANG_ULANG kali, mundur ──► kosong lagi ──► KEMBALI ke jalur ──► JALAN
```

- Robot hanya mengingat **nomor jalur** dan posisinya sendiri. Letak mark tidak diingat.
- Saat **mencari** (JALAN), yang dipakai model kecil `daun_192x256` (lebih cepat) dan COCO. Saat **mengunci**, yang dipakai model utama `daun_mark`.
- YOLO berjalan di thread terpisah (`deteksi_latar.py`). Loop utama, motor, dan servo tidak pernah menunggu YOLO.
- **Servo kamera TANPA sistem kendali**: langkah tetap per kolom (logika tracking_daun), template matching di antara
  deteksi YOLO. Kalau daun keluar pandangan saat robot mengerem, servo menoleh ke arah tempat daun terakhir terlihat.
- **Motor memakai sistem kendali arah P / PI / PID** (`kendali/`, `KENDALI_MODE`) saat MAJU MENDEKATI target yang
  terlihat kamera: mendekati daun sebelum menyerok, dan mendekati mark. Error = sudut target di gambar (derajat),
  output = kecepatan belok (°/s), diubah ke motor dengan hasil ukur putar: u = w × SPEED_PUTAR / PUTAR_DERAJAT_S,
  kiri = SPEED_DEKATI + u, kanan = SPEED_DEKATI − u. Saat berjalan di jalur tidak ada umpan balik arah (tidak ada encoder
  / sensor arah), jadi di jalur tetap berdasarkan waktu. `KENDALI_MODE = "TANPA"` = putar badan sekali lalu maju lurus
  (pembanding untuk laporan). Nilai e, P, I, D, u setiap frame tercatat di `log_robot.csv`.

## 2. File

| File | Isi |
|---|---|
| `main.py` | program utama: kamera, deteksi latar, otak, stream (JEDA/LANJUT, peta mini), log |
| `otak.py` | state machine (jalan, belok, hindar, kunci, keruk, dekati mark, buang, kembali ke jalur) |
| `jalur.py` | 9 jalur titik ke titik, posisi robot terhadap garis jalur |
| `gerak.py` | pelaksana gerak 100 Hz (maju X cm, putar Y°, maju N detik) + odometri dari waktu |
| `motor.py` | driver L298N (kompensasi zona mati, skala kiri/kanan) |
| `deteksi_latar.py`, `deteksi.py` | YOLO daun/mark + COCO di thread terpisah |
| `kendali/` | sistem kendali arah badan P / PI / PID (dari robot_daun) |
| `kolom.py`, `pelacak.py`, `servo.py`, `kamera.py`, `stream.py` | dari tracking_daun |
| `kalibrasi_motor.py` | **kecepatan menjelajah, mengeruk, membuang, berputar** + ukur cm/s dan °/s (browser) |
| `kalibrasi_servo.py`, `servo_default.py`, `pasang_servo_default.sh`, `aktifkan_pwm_hw.sh` | dari tracking_daun |
| `pasang_otomatis.sh` | jalan otomatis saat Pi menyala (layanan `robot`) |

## 3. Wiring

| Fungsi | GPIO | Pin fisik |
|---|---|---|
| Motor kiri (motor B): maju / mundur / EN | 10 / 9 / 11 | 19 / 21 / 23 |
| Motor kanan (motor A): maju / mundur / EN | 22 / 27 / 23 | 15 / 13 / 16 |
| Servo pan (bawah) | 12 | 32 |
| Servo tilt (atas) | 13 | 33 |

Pin motor sesuai hasil kalibrasi robot_daun (kiri-kanan tertukar dan arah kanan dibalik sudah dibetulkan).
Jumper ENA/ENB di L298N harus dilepas. SPI harus mati (GPIO 9/10/11). GND Pi, driver, dan regulator servo harus disatukan.

## 4. Urutan persiapan

```bash
source ~/robot_env/bin/activate
cd ~/robot_jalur
sudo systemctl disable --now robot 2>/dev/null   # matikan layanan robot lama (robot_daun), kalau ada
```

| # | Perintah | Untuk |
|---|---|---|
| 1 | `bash aktifkan_pwm_hw.sh` lalu reboot | sekali saja (lewati kalau sudah dari tracking_daun) |
| 2 | `python kalibrasi_servo.py` | posisi default (rumah), batas, arah servo |
| 3 | ukur tinggi lensa dari lantai | `CAM_TINGGI_CM` (untuk perkiraan jarak daun) |
| 4 | `python kalibrasi_motor.py` | PWM MIN, lurus, **kecepatan + cm/s jelajah, keruk, buang, °/s putar**, keruk & buang |
| 5 | ukur area | `AREA_LEBAR_CM`, `AREA_TINGGI_CM` (jarak antar garis yang dilewati tengah robot, sisakan jarak dari tembok) |
| 6 | `python main.py --tanpa-motor` | motor diam: cek deteksi daun, mark, orang, kursi, penguncian servo di browser |
| 7 | letakkan robot di titik awal, menghadap ke "atas", lalu `python main.py --tunda 10` | jalan sungguhan |
| 8 | `bash pasang_otomatis.sh` | (opsional) jalan sendiri setiap Pi menyala |

Di browser (`http://<ip-pi>:8080`):
- Kamera dengan 5 kolom, kotak deteksi (hijau daun, merah mark, ungu manusia, oranye object), dan garis putus merah sebagai batas "dekat" halangan.
- Peta mini jalur di kanan atas: kuning = jalur sekarang, titik merah = sedang membawa daun.
- Tombol **JEDA / LANJUT**, dan catatan peristiwa (daun terkunci dan jumlah langkah kolom, hindar, buang, dan lain-lain).
- Semua frame tercatat di `log_robot.csv` (state, jalur, posisi, muatan, perintah motor, jumlah deteksi).

## 5. Pengaturan penting (`config.py`)

| Parameter | Bawaan | Arti |
|---|---|---|
| `SPEED_JELAJAH` / `SPEED_KERUK` / `SPEED_BUANG` / `SPEED_PUTAR` | 5 / 50 / 50 / 75 | kecepatan tiap kondisi (kalibrasi 20 Des) |
| `JELAJAH_CM_S` / `KERUK_CM_S` / `BUANG_CM_S` / `PUTAR_DERAJAT_S` | 5 / 43.7 / 43.7 / 405 | jelajah 5 **belum diukur** (perkiraan) |
| `SPEED_DEKATI` | 20 | kecepatan dasar saat mendekati daun / mark dengan PID |
| `MOTOR_KICK_PUTAR` | False | tanpa sentakan 100 % saat putar (putar 90° tidak kebablasan) |
| `HALANGAN_Y_BAWAH` | 0.75 | tepi bawah kotak halangan di bawah 75 % tinggi gambar = dekat (±115 cm) |
| `HINDAR_BEBAS_S` | 2.0 | jalur depan harus bebas selama ini sebelum robot maju lagi |
| `DAUN_JARAK_MAKS_CM` | 120 | daun lebih jauh diabaikan dulu |
| `KERUK_S` | 2 | lama menyerok (2 s × 43.7 cm/s ≈ 87 cm) |
| `KERUK_DEKATI_DULU` | True | daun lebih jauh dari jangkauan keruk: maju dulu, baru menyerok 3 detik |
| `PRIORITAS_SAAT_MEMBAWA` | "daun" | membawa dan melihat daun + mark: serok dulu ("daun") atau buang dulu ("mark") |
| `MARK_Y_DEKAT`, `MARK_MAJU_AKHIR_CM` | 0.92, 35 | mark sudah dekat (±60 cm), lalu maju 35 cm lagi sebelum membuang |
| `BUANG_ULANG`, `BUANG_MAJU_CM`, `BUANG_MUNDUR_AKHIR_CM` | 3, 10, 15 | cara menumpahkan daun |
| `KENDALI_MODE` | "PID" | "PID", "PI", "P", atau "TANPA" (bandingkan di laporan) |
| `KP_BELOK`, `KI_BELOK`, `KD_BELOK` | 0.8, 0.2, 0.1 | penguatan PID dalam °/s per ° error (P: `KP_BELOK_P`). Zig-zag -> kecilkan KP / naikkan KD |

## 6. Servo bergetar / berdengung / bergeser sendiri

Cara menggerakkan servo sama persis dengan tracking_daun (`servo.py` identik, servo ditahan di posisi default).
Cari penyebabnya dengan:
```bash
python cek_servo.py            # servo ditahan 15 detik sambil pulsa PWM yang keluar dipantau
python cek_servo.py --motor    # sama, sambil motor maju-mundur pelan
```
- **Pulsa berubah-ubah**: ada program lain yang ikut menggerakkan servo (layanan `robot` lama dari robot_daun,
  `tracking_daun.py` atau kalibrasi di terminal lain). Matikan: `sudo systemctl disable --now robot`, `kill <PID>`.
- **Pulsa tetap tapi servo bergetar**: masalah listrik atau servo. Regulator servo sendiri 5–6 V (bukan pin 5V Pi),
  kapasitor 470–1000 µF di dekat servo, GND disatukan di satu titik, kabel sinyal jauh dari kabel motor.
- Tilt di 180 adalah ujung putaran servo dan bisa berdengung: coba `TILT_RUMAH = 177` lewat kalibrasi_servo.py.

## 7. Batasan yang perlu diketahui

- **Tanpa encoder**, jarak dan sudut dihitung dari waktu × kecepatan terukur. Kesalahan menumpuk sepanjang putaran
  (roda selip, baterai melemah, lantai berbeda). Ukur ulang kecepatan kalau baterai atau lantai berganti. Kalau robot
  makin melenceng setelah beberapa putaran, hentikan dan letakkan lagi di titik awal.
- **Titik buta kamera**: dengan kamera datar setinggi ±18 cm, lantai baru terlihat mulai ±58 cm di depan robot. Daun
  yang muncul lebih dekat (misalnya tepat setelah tikungan atau setelah menghindar) tidak terlihat. Memasang tilt sedikit
  menunduk memperkecil titik buta, tapi `HALANGAN_Y_BAWAH` dan `MARK_Y_DEKAT` harus disesuaikan lagi.
- **Perkiraan jarak daun** memakai `CAM_TINGGI_CM` dan menganggap tilt posisi default = kamera datar. Kalau salah,
  robot berhenti terlalu dekat atau terlalu jauh dari daun sebelum menyerok.
- **Tembok tidak terdeteksi** (tidak ada sensor jarak). Pastikan ukuran area di config lebih kecil dari ruangan.
- Halangan dikenali dari model COCO (orang, kursi, meja, tas, dan lain-lain, lihat `COCO_OBJECT_CLASSES`). Benda lain
  (batu, kardus) tidak dihindari.

## Kalibrasi rumah dari nol (kalau kamera tidak lurus / servo mentok ke samping)

```bash
sudo systemctl stop robot
python kalibrasi_rumah.py            # tambah --kamera untuk melihat gambar + garis silang di browser
```
Kedua servo mulai dalam keadaan MATI. Langkah: (1) tiap GPIO digoyang, kamu jawab servo mana yang bergerak ->
pin pan/tilt ditentukan dari jawabanmu; (2) atur tilt sampai datar; (3) atur pan sampai lurus; (4) simpan ke
config.py (SERVO_PAN_PIN, SERVO_TILT_PIN, PAN_RUMAH, TILT_RUMAH, batas, arah). Semua program lain langsung memakai
hasilnya.

## Uji kamera + servo saja (seperti tracking_daun, motor tidak bergerak)

```bash
python uji_kamera_servo.py                 # ikuti daun, lihat di http://<ip-pi>:8080
python uji_kamera_servo.py --target mark   # ikuti mark
python uji_kamera_servo.py --diam          # servo diam: cek kamera + deteksi saja
python uji_kamera_servo.py --coco          # tampilkan juga Manusia / Object
```
