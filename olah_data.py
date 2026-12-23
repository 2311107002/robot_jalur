"""
OLAH DATA LAPORAN: membaca data_laporan/ (dari ambil_data.py), menghitung semua nilai, lalu mengisi tabel
percobaan.xlsx dan menyimpannya sebagai hasil_percobaan.xlsx. Yang datanya belum ada dibiarkan kosong seperti semula.

  pip install scipy openpyxl        # sekali saja (boleh di laptop: salin folder data_laporan, percobaan.xlsx, file ini)
  python olah_data.py

Cara menghitung:
  RMSE            akar rata-rata kuadrat sudut target dari tengah gambar, semua deteksi selama robot mendekat
  Uji statistik   data P dan PID dicek normalitasnya (Shapiro-Wilk). Keduanya normal -> uji t Welch, kalau tidak ->
                  Mann-Whitney. Tingkat keberhasilan -> Fisher. Signifikan kalau p < 0,05
  Waktu           hanya percobaan yang sampai di target
  Precision       kotak YOLO yang benar / semua kotak YOLO        (benar = kelas sama dan IoU >= 0,5 dengan anotasi)
  Recall          kotak YOLO yang benar / semua daun & mark yang sebenarnya ada (anotasi)
"""
import csv
import json
import statistics
from pathlib import Path

HERE = Path(__file__).resolve().parent
DATA = HERE / "data_laporan"
IOU_MIN = 0.5
ALFA = 0.05
BARIS = {"terang": 46, "redup": 47, "jarak50": 48, "jarak100": 49, "jarak200": 50, "res1": 51, "res2": 52, "res3": 53,
         "gangguan": 54, "pwm_rendah": 55, "pwm_sedang": 56, "pwm_tinggi": 57}


def baca_csv(nama):
    try:
        with open(DATA / nama, newline="") as f:
            return list(csv.DictReader(f))
    except FileNotFoundError:
        return []


def baca_json(nama, bawaan):
    try:
        return json.loads((DATA / nama).read_text())
    except FileNotFoundError:
        return bawaan


def koma(v, n=1):
    return f"{v:.{n}f}".replace(".", ",")


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    i = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i
    return i / u if u > 0 else 0.0


def cocokkan(pred, gt):
    """pred [[kelas, skor, x1, y1, x2, y2]], gt [[kelas, x1, y1, x2, y2]] -> (TP, FP, FN)"""
    sisa, tp = list(gt), 0
    for p in sorted(pred, key=lambda x: -x[1]):
        calon = [(iou(p[2:6], g[1:5]), i) for i, g in enumerate(sisa) if g[0] == p[0]]
        if calon and max(calon)[0] >= IOU_MIN:
            sisa.pop(max(calon)[1])
            tp += 1
    return tp, len(pred) - tp, len(sisa)


def uji_beda(a, b):
    """-> (nama uji, nilai p) atau None kalau datanya kurang."""
    from scipy import stats
    if len(a) < 3 or len(b) < 3:
        return None

    def normal(x):
        return max(x) > min(x) and stats.shapiro(x).pvalue >= ALFA
    if normal(a) and normal(b):
        return "Welch", float(stats.ttest_ind(a, b, equal_var=False).pvalue)
    return "Mann-Whitney", float(stats.mannwhitneyu(a, b, alternative="two-sided").pvalue)


def main():
    try:
        import openpyxl
        from scipy import stats
    except ImportError as e:
        raise SystemExit(f"Belum terpasang: {e.name}. Jalankan:  pip install scipy openpyxl")
    wb = openpyxl.load_workbook(HERE / "percobaan.xlsx")
    s = wb.active
    kurang = []

    def isi(sel, nilai, fmt=None):
        s[sel].value = nilai
        if fmt:
            s[sel].number_format = fmt

    # ---- 1. kinerja komputasi
    k = {b["keadaan"]: b for b in baca_csv("komputasi.csv")}
    for baris, kode in ((4, "jelajah"), (5, "kunci"), (6, "dekati"), (7, "aman")):
        if kode not in k:
            kurang.append(f"komputasi: {kode}")
            continue
        for kol, nama, fmt in (("D", "latensi_ms", "0.0"), ("E", "fps_deteksi", "0.00"), ("F", "cpu_persen", "0.0"),
                               ("G", "ram_mb", "0")):
            isi(f"{kol}{baris}", float(k[kode][nama]), fmt)

    # ---- 2. kalibrasi gerak
    g = {b["gerak"]: b for b in baca_csv("gerak.csv")}
    if "jelajah" not in g:
        kurang.append("gerak: jelajah")
    for baris, kode in ((12, "keruk"), (13, "putar"), (14, "jelajah")):
        if kode in g:
            b, putar = g[kode], kode == "putar"
            isi(f"C{baris}", float(b["perintah"]), "0")
            isi(f"D{baris}", f"{koma(float(b['hasil']))}{'°' if putar else ' cm'} dalam {float(b['detik']):g} detik")
            isi(f"E{baris}", f"{koma(float(b['laju']))} {'°/s' if putar else 'cm/s'}")

    # ---- 3. kendali P dan PID
    d = baca_csv("kendali.csv")
    per = {m: {int(b["nomor"]): b for b in d if b["mode"] == m} for m in ("P", "PID")}
    kolom = {"P": ("C", "E"), "PID": ("D", "F")}
    for m in ("P", "PID"):
        for no in range(1, 11):
            b = per[m].get(no)
            if b is None:
                continue
            isi(f"{kolom[m][0]}{18 + no}", float(b["rmse_deg"]), "0.00")
            if b["simpangan_cm"] != "":
                isi(f"{kolom[m][1]}{18 + no}", float(b["simpangan_cm"]), "0.0")
            else:
                isi(f"{kolom[m][1]}{18 + no}", "-")
        if len(per[m]) < 10:
            kurang.append(f"kendali: {m} baru {len(per[m])}/10")
        for kol, nama, fmt in ((kolom[m][0], "rmse_deg", "0.00"), (kolom[m][1], "simpangan_cm", "0.0")):
            if sum(b[nama] != "" for b in per[m].values()) >= 2:
                isi(f"{kol}29", f"=AVERAGE({kol}19:{kol}28)", fmt)
                isi(f"{kol}30", f"=STDEV({kol}19:{kol}28)", fmt)

    def ambil(m, nama, sampai=False):
        return [float(b[nama]) for b in per[m].values() if b[nama] != "" and (not sampai or b["sampai"] == "1")]

    print("KENDALI P vs PID")
    for baris, judul, nama, sampai, fmt in ((36, "RMSE (°)", "rmse_deg", False, "0.00"),
                                            (37, "Simpangan akhir (cm)", "simpangan_cm", False, "0.0"),
                                            (38, "Waktu penyelesaian (s)", "waktu_s", True, "0.0")):
        x, y = ambil("P", nama, sampai), ambil("PID", nama, sampai)
        for kol, v in (("C", x), ("D", y)):
            if v:
                isi(f"{kol}{baris}", statistics.mean(v), fmt)
        u = uji_beda(x, y)
        if u:
            isi(f"E{baris}", u[0])
            isi(f"F{baris}", u[1] if u[1] >= 0.001 else "< 0,001", "0.000")
            isi(f"G{baris}", "signifikan" if u[1] < ALFA else "tidak signifikan")
            print(f"  {judul:24s} P {statistics.mean(x):7.2f} (n={len(x)}) | PID {statistics.mean(y):7.2f} (n={len(y)}) | "
                  f"{u[0]}, p {'= ' + format(u[1], '.3f') if u[1] >= 0.001 else '< 0.001'} -> {'signifikan' if u[1] < ALFA else 'tidak signifikan'}")
    if per["P"] and per["PID"]:
        n = {m: (sum(b["berhasil"] == "1" for b in per[m].values()), len(per[m])) for m in per}
        for kol, m in (("C", "P"), ("D", "PID")):
            isi(f"{kol}39", 100 * n[m][0] / n[m][1], "0")
        p = float(stats.fisher_exact([[n[m][0], n[m][1] - n[m][0]] for m in ("P", "PID")])[1])
        isi("E39", "Fisher")
        isi("F39", p if p >= 0.001 else "< 0,001", "0.000")
        isi("G39", "signifikan" if p < ALFA else "tidak signifikan")
        print(f"  {'Tingkat keberhasilan':24s} P {n['P'][0]}/{n['P'][1]} | PID {n['PID'][0]}/{n['PID'][1]} | Fisher, p = {p:.3f}")
        lambat = sum(int(b["reset"]) >= (int(b["n_deteksi"]) - 1) / 2 for b in per["PID"].values() if int(b["n_deteksi"]) > 2)
        if lambat:
            print(f"  PERINGATAN: di {lambat} percobaan PID, deteksi terlalu lambat sehingga I dan D hampir tidak bekerja.")

    # ---- 4. ketahanan
    uji, foto, info = baca_csv("ketahanan.csv"), baca_json("ketahanan_foto.json", []), baca_json("ketahanan_info.json", {})
    print("\nKETAHANAN")
    for kode, baris in BARIS.items():
        if kode in info:
            v = info[kode]
            isi(f"C{baris}", f"{kode.capitalize()} ({v:g} lux)" if kode in ("terang", "redup") else v if kode == "gangguan"
                else f"{v[0]} × {v[1]}" if kode.startswith("res") else f"PWM {v[1]}% ({kode[4:]})")
        punya = [x for x in foto if x["kode"] == kode]
        siap = [x for x in punya if x["gt"] is not None]
        teks = f"  {kode:11s}"
        if siap:
            tp, fp, fn = (sum(z) for z in zip(*(cocokkan(x["pred"], x["gt"]) for x in siap)))
            isi(f"D{baris}", tp / (tp + fp) if tp + fp else "-", "0.00")
            isi(f"E{baris}", tp / (tp + fn) if tp + fn else "-", "0.00")
            teks += (f" precision {koma(tp / (tp + fp), 2) if tp + fp else '-'} recall {koma(tp / (tp + fn), 2) if tp + fn else '-'}"
                     f" (TP {tp}, FP {fp}, FN {fn}, {len(siap)} foto)")
        coba = [b for b in uji if b["kode"] == kode]
        jalan = [b for b in coba if b["berhasil"] != ""]
        if jalan and kode != "jarak200":
            n = sum(b["berhasil"] == "1" for b in jalan)
            isi(f"F{baris}", f"{n}/{len(jalan)}")
            teks += f" | berhasil {n}/{len(jalan)}"
        if len(coba) < 10:
            kurang.append(f"ketahanan: {kode} baru {len(coba)}/10")
        if len(siap) < len(punya):
            kurang.append(f"ketahanan: {kode} {len(punya) - len(siap)} foto belum dianotasi")
        if siap or jalan:
            print(teks)

    keluar = HERE / "hasil_percobaan.xlsx"
    wb.save(keluar)
    print(f"\nTersimpan: {keluar}")
    if kurang:
        print("Belum lengkap (sel-nya dibiarkan):\n  - " + "\n  - ".join(kurang))


if __name__ == "__main__":
    main()
