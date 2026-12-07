# Kalung Pelacak Kucing — ESP32 + GPS NEO-6M + SIM800L

Kucingmu kabur, kamu tidak tahu dia di mana. Kalung ini mengirim lokasinya
lewat SMS ke HP kamu: GPS membaca posisi, modul GSM mengirim tautan peta
yang langsung bisa dibuka di HP.

Video Short-nya: https://www.youtube.com/shorts/J0_ECCUW4O4

## Cara kerja

1. GPS NEO-6M mengirim kalimat NMEA lewat Serial2. Sketch membaca kalimat
   `$GPGGA` dan mengurainya sendiri (tanpa library tambahan), lalu mengubah
   format DDMM.MMMM menjadi derajat desimal.
2. LED menyala terus saat GPS sudah fix, berkedip saat belum fix.
3. ESP32 menghitung jarak kucing dari rumah dengan rumus haversine.
   Koordinat rumah disimpan di `HOME_LAT` / `HOME_LON` (contoh: Bandung).
4. Kucing keluar radius 100 meter dari rumah — SMS peringatan langsung
   dikirim ke nomor di `TARGET_PHONE` (paling sering tiap 5 menit).
5. Tombol kirim ditekan — SMS lokasi dikirim saat itu juga.
6. SMS berisi tautan Google Maps + jarak dari rumah + status DI DALAM atau
   DI LUAR radius. Sesudah SMS terkirim, buzzer aktif berbunyi singkat
   satu kali.
7. SIM800L dikendalikan perintah AT langsung: `AT+CMGF=1` (mode teks),
   lalu `AT+CMGS` ke nomor tujuan.

## Wiring

| Komponen | Pin ESP32 | Keterangan |
|---|---|---|
| GPS NEO-6M | TX -> GPIO16 (RX Serial2), RX -> GPIO17 (TX Serial2), VCC 3V3, GND | Baud 9600, kalimat $GPGGA |
| SIM800L | TX -> GPIO27 (RX Serial1), RX -> GPIO26 (TX Serial1), VCC 4V, GND | Baud 9600, perintah AT |
| LED penanda fix | GPIO2 (anoda), GND | Seri resistor 220 ohm |
| Tombol kirim SMS | GPIO33, GND | INPUT_PULLUP, ditekan = LOW |
| Buzzer aktif | GPIO25 (+), GND (−) | HIGH = bunyi |
| Catu | Li-ion 3,7V + step-up 5V ke VIN ESP32 + buck 4V ke SIM800L | SIM800L butuh 4V dan arus puncak 2 A |

Skema lengkap: [schematic.png](schematic.png)

Catatan catu: JANGAN memberi SIM800L 5V langsung dan JANGAN mengambil
dayanya dari pin 3V3 ESP32 — modul ini butuh 3,7–4,4 V dan menarik arus
puncak sampai 2 A saat mengirim SMS. Pakai regulator/buck ke 4V yang kuat.

## Konfigurasi (di sketch)

- `TARGET_PHONE "+6281234567890"` — ganti dengan nomor HP tujuan SMS,
  format internasional diawali kode negara.
- `HOME_LAT -6.9175`, `HOME_LON 107.6191` — koordinat rumah (derajat
  desimal, contoh Bandung). Ganti dengan koordinat rumahmu.
- `RADIUS_GEOFENCE_M 100.0` — radius aman dari rumah (meter).
- `COOLDOWN_SMS_MS 300000` — jeda antar SMS peringatan geofence (5 menit).

## Compile terverifikasi

- arduino-cli 1.6.0, ESP32 core 4.0.0, FQBN `esp32:esp32:esp32`
- Sketch memakai 312.597 byte (23%) program storage, maksimum 1.310.720 byte
- Variabel global memakai 23.384 byte (7%) dynamic memory, maksimum 327.680 byte
- Terverifikasi 7 Desember 2026

## Library

Tidak ada library tambahan — sketch hanya memakai `Arduino.h` dan `math.h`
bawaan core. Kalimat NMEA `$GPGGA` diurai manual, SMS dikirim lewat
perintah AT langsung. Jadi folder `libraries/` tidak diperlukan.

## Lisensi

MIT — lihat [LICENSE](LICENSE).
