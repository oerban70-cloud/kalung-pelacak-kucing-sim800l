/*
 * Video YouTube (Short): https://www.youtube.com/shorts/J0_ECCUW4O4
 * Channel: Sagalana — https://www.youtube.com/@sagalana8347
 */

// Kalung Pelacak Kucing — ESP32 + GPS NEO-6M + SIM800L
//
// Kalung hewan peliharaan yang mengirim lokasi kucing lewat SMS.
// GPS NEO-6M membaca posisi, ESP32 menghitung jarak dari rumah,
// modul GSM SIM800L mengirim SMS berisi tautan Google Maps.
//
// Cara kerja:
//  - GPS NEO-6M mengirim kalimat NMEA lewat Serial2. Sketch membaca
//    kalimat $GPGGA dan mengurai sendiri (tanpa library tambahan —
//    TinyGPS++ dan TinyGSM tidak dipakai), lalu mengubah format
//    DDMM.MMMM menjadi derajat desimal.
//  - LED menyala terus saat GPS sudah fix, berkedip saat belum fix.
//  - Jarak kucing dari rumah dihitung dengan rumus haversine.
//    Bila jarak melewati radius geofence 100 meter, SMS peringatan
//    langsung dikirim (paling sering tiap 5 menit).
//  - Tombol kirim ditekan -> SMS lokasi dikirim saat itu juga.
//  - SMS berisi tautan Google Maps + jarak dari rumah + status
//    DI DALAM atau DI LUAR radius. Sesudah SMS terkirim, buzzer
//    aktif berbunyi singkat satu kali.
//  - Modul SIM800L dikendalikan perintah AT langsung:
//    AT+CMGF=1 (mode teks), AT+CMGS (kirim ke nomor tujuan).
//
// Wiring (ESP32 DevKit, pin UART hardware):
//  - GPS NEO-6M   : TX modul -> GPIO16 (RX Serial2), RX modul ->
//    GPIO17 (TX Serial2), VCC 3V3, GND. Baud 9600.
//  - SIM800L      : TX modul -> GPIO27 (RX Serial1), RX modul ->
//    GPIO26 (TX Serial1), VCC 4V (JANGAN 5V langsung — modul
//    SIM800L butuh catu 3,7-4,4 V, pakai regulator/buck ke 4V),
//    GND digabung. Baud 9600. SIM800L menarik arus puncak sampai
//    2 A saat mengirim — catu harus kuat, jangan dari pin 3V3 ESP32.
//  - LED          : anoda -> GPIO2 (seri resistor 220 ohm ke GND).
//  - Tombol kirim : satu kaki -> GPIO33, kaki lain -> GND
//    (INPUT_PULLUP, ditekan = LOW).
//  - Buzzer aktif : + -> GPIO25, - -> GND (HIGH = bunyi).
//  - Baterai       : Li-ion 3,7 V ke modul step-up/buck sesuai catu
//    SIM800L 4V dan pin VIN ESP32 (lihat skema).
//
// Konfigurasi (ubah sebelum upload):
//  - TARGET_PHONE : nomor HP tujuan SMS, format internasional
//    diawali kode negara, contoh Indonesia +62.
//  - HOME_LAT / HOME_LON : koordinat rumah (derajat desimal).
//    Contoh di bawah adalah titik Bandung.
//  - RADIUS_GEOFENCE_M : radius aman dari rumah (meter).
//
// Compile: arduino-cli compile --fqbn esp32:esp32:esp32 KalungPelacakKucing
// (terverifikasi 7 Des 2026: lihat README.md untuk angka pastinya,
//  ESP32 core 4.0.0, arduino-cli 1.6.0)

#include <Arduino.h>
#include <math.h>

// ---------- KONFIGURASI PIN ----------
#define PIN_GPS_RX 16     // RX Serial2 <- TX GPS NEO-6M
#define PIN_GPS_TX 17     // TX Serial2 -> RX GPS NEO-6M
#define PIN_GSM_RX 27     // RX Serial1 <- TX SIM800L
#define PIN_GSM_TX 26     // TX Serial1 -> RX SIM800L
#define PIN_LED 2         // LED penanda GPS fix (seri resistor 220 ohm)
#define PIN_TOMBOL 33     // tombol kirim SMS manual (INPUT_PULLUP)
#define PIN_BUZZER 25     // buzzer aktif HIGH

// ---------- KONFIGURASI LOKASI & SMS ----------
#define BAUD_GPS 9600        // baud GPS NEO-6M
#define BAUD_GSM 9600        // baud SIM800L
#define BAUD_SERIAL 115200   // baud monitor serial USB

const char *TARGET_PHONE = "+6281234567890";  // nomor HP tujuan SMS

const float HOME_LAT = -6.9175f;  // lintang rumah (derajat desimal, Bandung)
const float HOME_LON = 107.6191f; // bujur rumah (derajat desimal, Bandung)
const float RADIUS_GEOFENCE_M = 100.0f;  // radius aman dari rumah (meter)
const float RADIUS_BUMI_M = 6371000.0f;  // jari-jari bumi (meter)

const unsigned long COOLDOWN_SMS_MS = 300000UL;  // jeda SMS geofence (5 menit)
const unsigned long BEEP_SMS_MS = 150UL;          // bunyi buzzer sesudah SMS
const unsigned long KEDIP_LED_MS = 500UL;         // periode kedip LED saat belum fix
const unsigned long DEBOUNCE_TOMBOL_MS = 50UL;    // anti-bouncing tombol
const unsigned long TUNGGU_AT_MS = 3000UL;        // tunggu balasan perintah AT
const unsigned long TUNGGU_PROMPT_MS = 5000UL;    // tunggu prompt ">" AT+CMGS
const unsigned long TUNGGU_KIRIM_MS = 10000UL;    // tunggu hasil kirim SMS
const int PANJANG_BARIS_NMEA = 128;               // buffer satu kalimat NMEA

// ---------- STATE GLOBAL ----------
float latSekarang = 0.0f;        // lintang terakhir (derajat desimal)
float lonSekarang = 0.0f;        // bujur terakhir (derajat desimal)
bool gpsFix = false;             // GPS sudah mengunci satelit atau belum
float jarakDariRumahM = 0.0f;    // jarak kucing dari rumah (meter)
unsigned long smsGeofenceKapan = 0;  // millis() SMS geofence terakhir
bool tombolSebelumnya = HIGH;    // status tombol pada loop sebelumnya
unsigned long tombolBerubahKapan = 0;  // millis() status tombol berubah
bool ledKedipNyala = false;      // status LED saat berkedip
unsigned long ledKedipKapan = 0; // millis() LED terakhir berganti

// ---------- FUNGSI BANTU ----------

// Ubah koordinat NMEA DDMM.MMMM menjadi derajat desimal.
// Contoh: 0655.1234 -> 6 derajat + 55,1234 menit = 6,9187 derajat.
float konversiKoordinat(const char *teks, char belahan) {
  float nilai = atof(teks);
  int derajat = (int)(nilai / 100.0f);
  float menit = nilai - (float)derajat * 100.0f;
  float desimal = (float)derajat + menit / 60.0f;
  if (belahan == 'S' || belahan == 'W') desimal = -desimal;
  return desimal;
}

// Ambil field ke-n (mulai 0) dari kalimat NMEA yang dipisah koma.
// Mengembalikan true bila field ditemukan.
bool ambilField(const char *kalimat, int nomorField, char *keluar, int ukuran) {
  int field = 0;
  const char *awal = kalimat;
  while (field < nomorField) {
    const char *koma = strchr(awal, ',');
    if (koma == NULL) return false;
    awal = koma + 1;
    field++;
  }
  const char *akhir = strchr(awal, ',');
  if (akhir == NULL) akhir = awal + strlen(awal);
  int panjang = (int)(akhir - awal);
  if (panjang >= ukuran) panjang = ukuran - 1;
  memcpy(keluar, awal, panjang);
  keluar[panjang] = '\0';
  return true;
}

// Urai kalimat $GPGGA: field 2 lintang, 3 belahan N/S, 4 bujur,
// field 5 belahan E/W, field 6 kualitas fix (0 = belum fix).
// Mengembalikan true bila kalimat valid dan fix didapat.
bool uraiGpgga(const char *kalimat) {
  if (strncmp(kalimat, "$GPGGA,", 7) != 0) return false;
  char latTeks[16], latBelahan[4], lonTeks[16], lonBelahan[4], fixTeks[4];
  if (!ambilField(kalimat, 2, latTeks, sizeof(latTeks))) return false;
  if (!ambilField(kalimat, 3, latBelahan, sizeof(latBelahan))) return false;
  if (!ambilField(kalimat, 4, lonTeks, sizeof(lonTeks))) return false;
  if (!ambilField(kalimat, 5, lonBelahan, sizeof(lonBelahan))) return false;
  if (!ambilField(kalimat, 6, fixTeks, sizeof(fixTeks))) return false;
  if (latTeks[0] == '\0' || lonTeks[0] == '\0') return false;
  int kualitasFix = atoi(fixTeks);
  gpsFix = (kualitasFix > 0);
  if (!gpsFix) return false;
  latSekarang = konversiKoordinat(latTeks, latBelahan[0]);
  lonSekarang = konversiKoordinat(lonTeks, lonBelahan[0]);
  return true;
}

// Jarak dua titik di permukaan bumi (rumus haversine), dalam meter.
float hitungJarakMeter(float lat1, float lon1, float lat2, float lon2) {
  float dLat = radians(lat2 - lat1);
  float dLon = radians(lon2 - lon1);
  float a = sin(dLat / 2.0f) * sin(dLat / 2.0f)
          + cos(radians(lat1)) * cos(radians(lat2))
          * sin(dLon / 2.0f) * sin(dLon / 2.0f);
  float c = 2.0f * atan2(sqrt(a), sqrt(1.0f - a));
  return RADIUS_BUMI_M * c;
}

// Baca balasan SIM800L sampai batas waktu, kembalikan true bila
// teks yang dicari muncul di balasan.
bool tungguBalasan(const char *dicari, unsigned long batasMs) {
  String balasan = "";
  unsigned long mulai = millis();
  while (millis() - mulai < batasMs) {
    while (Serial1.available()) {
      char c = (char)Serial1.read();
      balasan += c;
      if (balasan.indexOf(dicari) >= 0) return true;
    }
    delay(10);
  }
  return false;
}

// Kirim satu perintah AT dan tunggu balasan "OK".
bool kirimPerintahAt(const char *perintah) {
  while (Serial1.available()) Serial1.read();  // buang sisa balasan lama
  Serial1.println(perintah);
  return tungguBalasan("OK", TUNGGU_AT_MS);
}

// Kirim SMS berisi tautan Google Maps + jarak + status geofence.
// Mengembalikan true bila SIM800L membalas OK sesudah pengiriman.
bool kirimSmsLokasi() {
  if (!gpsFix) {
    Serial.println("SMS batal: GPS belum fix.");
    return false;
  }
  char isi[200];
  const char *status = (jarakDariRumahM > RADIUS_GEOFENCE_M)
                         ? "DI LUAR radius" : "DI DALAM radius";
  snprintf(isi, sizeof(isi),
           "Kucingmu di sini: https://maps.google.com/?q=%.6f,%.6f "
           "Jarak dari rumah: %.0f m (%s 100 m).",
           latSekarang, lonSekarang, jarakDariRumahM, status);
  Serial.print("Kirim SMS ke ");
  Serial.print(TARGET_PHONE);
  Serial.print(": ");
  Serial.println(isi);

  if (!kirimPerintahAt("AT+CMGF=1")) {
    Serial.println("SIM800L tidak menjawab AT+CMGF=1.");
    return false;
  }
  while (Serial1.available()) Serial1.read();
  Serial1.print("AT+CMGS=\"");
  Serial1.print(TARGET_PHONE);
  Serial1.println("\"");
  if (!tungguBalasan(">", TUNGGU_PROMPT_MS)) {
    Serial.println("SIM800L tidak memberi prompt kirim SMS.");
    return false;
  }
  Serial1.print(isi);
  Serial1.write(26);  // Ctrl-Z = akhir isi SMS
  bool terkirim = tungguBalasan("OK", TUNGGU_KIRIM_MS);
  Serial.println(terkirim ? "SMS terkirim." : "SMS gagal terkirim.");
  return terkirim;
}

// Bunyi singkat buzzer aktif (tanda SMS terkirim).
void bunyiBuzzer() {
  digitalWrite(PIN_BUZZER, HIGH);
  delay(BEEP_SMS_MS);
  digitalWrite(PIN_BUZZER, LOW);
}

// Perbarui LED: menyala terus saat GPS fix, berkedip saat belum fix.
void perbaruiLed() {
  if (gpsFix) {
    digitalWrite(PIN_LED, HIGH);
    return;
  }
  if (millis() - ledKedipKapan >= KEDIP_LED_MS) {
    ledKedipKapan = millis();
    ledKedipNyala = !ledKedipNyala;
    digitalWrite(PIN_LED, ledKedipNyala ? HIGH : LOW);
  }
}

// Baca satu baris NMEA dari GPS bila tersedia, lalu urai.
void bacaGps() {
  static char baris[PANJANG_BARIS_NMEA];
  static int posisi = 0;
  while (Serial2.available()) {
    char c = (char)Serial2.read();
    if (c == '\n') {
      baris[posisi] = '\0';
      posisi = 0;
      if (uraiGpgga(baris)) {
        jarakDariRumahM = hitungJarakMeter(HOME_LAT, HOME_LON,
                                           latSekarang, lonSekarang);
        Serial.print("GPS fix: ");
        Serial.print(latSekarang, 6);
        Serial.print(", ");
        Serial.print(lonSekarang, 6);
        Serial.print(" jarak ");
        Serial.print(jarakDariRumahM, 0);
        Serial.println(" m dari rumah.");
      }
    } else if (c != '\r' && posisi < PANJANG_BARIS_NMEA - 1) {
      baris[posisi++] = c;
    }
  }
}

// Tombol ditekan (dengan debounce) -> kirim SMS lokasi saat itu juga.
void cekTombol() {
  bool tombol = digitalRead(PIN_TOMBOL);
  if (tombol != tombolSebelumnya) {
    tombolBerubahKapan = millis();
    tombolSebelumnya = tombol;
  }
  if (millis() - tombolBerubahKapan < DEBOUNCE_TOMBOL_MS) return;
  static bool tombolStabil = HIGH;
  if (tombol != tombolStabil) {
    tombolStabil = tombol;
    if (tombol == LOW) {  // ditekan (INPUT_PULLUP: LOW = ditekan)
      Serial.println("Tombol ditekan, kirim SMS lokasi.");
      if (kirimSmsLokasi()) bunyiBuzzer();
    }
  }
}

void setup() {
  Serial.begin(BAUD_SERIAL);
  Serial2.begin(BAUD_GPS, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  Serial1.begin(BAUD_GSM, SERIAL_8N1, PIN_GSM_RX, PIN_GSM_TX);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_TOMBOL, INPUT_PULLUP);
  digitalWrite(PIN_LED, LOW);
  digitalWrite(PIN_BUZZER, LOW);
  delay(1000);  // beri waktu SIM800L menyala dan daftar ke jaringan
  Serial.println("Kalung pelacak kucing siap. GPS + SIM800L aktif.");
}

void loop() {
  bacaGps();
  perbaruiLed();
  cekTombol();

  // Kucing keluar radius aman -> SMS peringatan (cooldown 5 menit).
  if (gpsFix && jarakDariRumahM > RADIUS_GEOFENCE_M
      && millis() - smsGeofenceKapan >= COOLDOWN_SMS_MS) {
    Serial.println("Kucing keluar radius, kirim SMS peringatan.");
    if (kirimSmsLokasi()) {
      smsGeofenceKapan = millis();
      bunyiBuzzer();
    }
  }
  delay(50);
}
