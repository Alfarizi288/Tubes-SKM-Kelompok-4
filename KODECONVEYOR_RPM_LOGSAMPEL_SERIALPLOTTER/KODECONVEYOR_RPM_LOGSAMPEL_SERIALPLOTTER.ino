#include <Wire.h>
#include "Adafruit_TCS34725.h"
#include <ESP32Servo.h>

// --- PENGATURAN TAMPILAN & LOGGING SERIAL ---
const bool MODE_SERIAL_PLOTTER   = false;
const bool MODE_LOG_CSV          = true;   // Cetak CSV RPM & Error (0..10 s)
const bool ADA_BEBAN             = true;   // false = tanpa beban, true = dengan beban
const bool TAMPILKAN_LOG_SAMPEL  = false;  // Cetak info sampel warna (pakai '#' saat CSV aktif)

// --- 1. KONFIGURASI PIN ---
const int ENA = 25;
const int IN1 = 27;
const int IN2 = 26;

const int ENC_A = 32;
const int ENC_B = 33;

const int TRIG_PIN = 13;
const int ECHO_PIN = 12;
const int JARAK_MIN_CM = 2;
const int JARAK_DETEKSI_CM = 12;

const int SERVO_PIN = 14;
const int SUDUT_NETRAL = 0;
const int SUDUT_MENTAH = 58;

// --- 2. PARAMETER PID & TENAGA MOTOR (JGA25-370 60 RPM) ---
const float PPR_OUTPUT = 1133.0;
const float TARGET_RPM = 55.0;
float aktualRPM = 0.0;

float Kp = 8.5;
float Ki = 6.0;
float Kd = 0.15;

const int MIN_PWM_JALAN = 26;
const unsigned long DURASI_TOTAL_MS = 10000;
const unsigned long DELAY_WARNA_MS  = 1000;  // Tunggu 1 detik setelah HC-SR04 sebelum klasifikasi warna

float errorSebelumnya = 0.0;
float integral = 0.0;
int pwmOutput = 0;

volatile long jumlahPulsa = 0;
unsigned long waktuPIDSebelumnya = 0;
unsigned long waktuCetakPID = 0;
const unsigned long INTERVAL_PID_MS = 50;

// --- 3. PENGATURAN SAMPLING WARNA ---
const int JUMLAH_SAMPEL_WARNA = 10;

// --- 4. STATUS SIKLUS & LOGGING ---
unsigned long nomorSiklus = 0;
unsigned long waktuMulaiSiklusGlobal = 0;
int detikLogBerikutnya = 0;
bool headerCSVSudahDicetak = false;

Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_50MS, TCS34725_GAIN_4X);
Servo servoPemilah;

void IRAM_ATTR hitungPulsaEncoder() {
  jumlahPulsa++;
}

void resetStatePIDDanEncoder() {
  noInterrupts();
  jumlahPulsa = 0;
  interrupts();

  aktualRPM = 0.0;
  integral = 0.0;
  errorSebelumnya = 0.0;
  pwmOutput = 0;
  detikLogBerikutnya = 0;
}

void motorBerhenti() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 0);
  resetStatePIDDanEncoder();
}

void cetakHeaderCSV() {
  if (!headerCSVSudahDicetak) {
    Serial.println("Waktu (s),RPM tanpa beban,RPM dengan beban,Error tanpa beban,Error dengan beban");
    headerCSVSudahDicetak = true;
  }
}

void catatBarisCSVJikaPerlu(unsigned long waktuSekarang) {
  if (!MODE_LOG_CSV || MODE_SERIAL_PLOTTER) return;
  if (detikLogBerikutnya > 10) return;

  unsigned long targetMs = (unsigned long)detikLogBerikutnya * 1000UL;
  if (waktuSekarang - waktuMulaiSiklusGlobal >= targetMs) {
    float errorRPM = TARGET_RPM - aktualRPM;

    Serial.print(detikLogBerikutnya);
    Serial.print(",");

    if (!ADA_BEBAN) {
      Serial.print(aktualRPM, 2);
      Serial.print(",,");
      Serial.print(errorRPM, 2);
      Serial.println(",");
    } else {
      Serial.print(",");
      Serial.print(aktualRPM, 2);
      Serial.print(",,");
      Serial.println(errorRPM, 2);
    }

    detikLogBerikutnya++;
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), hitungPulsaEncoder, RISING);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  servoPemilah.attach(SERVO_PIN);
  servoPemilah.write(SUDUT_NETRAL);

  if (!tcs.begin()) {
    if (!MODE_SERIAL_PLOTTER) {
      Serial.println("# ERROR: Sensor warna TCS34725 tidak terdeteksi! Cek pin SDA (21) & SCL (22).");
    }
    while (1);
  }

  motorBerhenti();

  if (MODE_LOG_CSV && !MODE_SERIAL_PLOTTER) {
    cetakHeaderCSV();
  } else if (!MODE_SERIAL_PLOTTER) {
    Serial.println("====================================================");
    Serial.println("SISTEM SIAP: Menunggu pisang baru di sensor HC-SR04...");
    Serial.println("====================================================");
  }
}

float bacaJarakTunggal() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long durasi = pulseIn(ECHO_PIN, HIGH, 25000);
  if (durasi == 0) return 999.0;
  return (durasi * 0.0343) / 2.0;
}

bool cekObjekValid() {
  int hitunganValid = 0;
  for (int i = 0; i < 3; i++) {
    float d = bacaJarakTunggal();
    if (d >= JARAK_MIN_CM && d <= JARAK_DETEKSI_CM) {
      hitunganValid++;
    }
    delay(15);
  }
  return (hitunganValid == 3);
}

void updateMotorPID(bool tampilkanInfo) {
  unsigned long waktuSekarang = millis();
  unsigned long selisihWaktu = waktuSekarang - waktuPIDSebelumnya;

  if (selisihWaktu >= INTERVAL_PID_MS) {
    noInterrupts();
    long pulsaTerbaca = jumlahPulsa;
    jumlahPulsa = 0;
    interrupts();

    float menit = selisihWaktu / 60000.0;
    float rpmTerukur = (pulsaTerbaca / PPR_OUTPUT) / menit;

    if (rpmTerukur <= 80.0) {
      aktualRPM = (0.7 * rpmTerukur) + (0.3 * aktualRPM);
    }

    float error = TARGET_RPM - aktualRPM;

    if (pwmOutput < 255 && pwmOutput > MIN_PWM_JALAN) {
      integral += error * (selisihWaktu / 1000.0);
      integral = constrain(integral, -250.0, 250.0);
    }

    float derivative = (error - errorSebelumnya) / (selisihWaktu / 1000.0);
    float hasilPID = (Kp * error) + (Ki * integral) + (Kd * derivative);
    pwmOutput = constrain((int)hasilPID, MIN_PWM_JALAN, 255);

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, pwmOutput);

    if (MODE_SERIAL_PLOTTER) {
      float persenPWM = (pwmOutput / 255.0) * 100.0;
      Serial.print("Target_RPM:");
      Serial.print(TARGET_RPM);
      Serial.print(",Aktual_RPM:");
      Serial.print(aktualRPM);
      Serial.print(",Tenaga_PWM_Persen:");
      Serial.println(persenPWM);
    } else if (!MODE_LOG_CSV && tampilkanInfo && (waktuSekarang - waktuCetakPID >= 500)) {
      Serial.print("   [PID] RPM: "); Serial.print(aktualRPM, 1);
      Serial.print(" / "); Serial.print(TARGET_RPM, 0);
      Serial.print(" | Tenaga PWM: "); Serial.println(pwmOutput);
      waktuCetakPID = waktuSekarang;
    }

    errorSebelumnya = error;
    waktuPIDSebelumnya = waktuSekarang;
  }

  catatBarisCSVJikaPerlu(waktuSekarang);
}

String ambilSampelWarna() {
  int skorKuning = 0;
  int skorHijau = 0;

  if (!MODE_SERIAL_PLOTTER && TAMPILKAN_LOG_SAMPEL) {
    Serial.println(MODE_LOG_CSV ? "# [2] SAMPEL WARNA PISANG:" : "\n[2] SAMPEL WARNA PISANG:");
  }

  for (int i = 1; i <= JUMLAH_SAMPEL_WARNA; i++) {
    unsigned long mulaiJeda = millis();
    while (millis() - mulaiJeda < 60) {
      updateMotorPID(false);
    }

    uint16_t r, g, b, c;
    tcs.getRawData(&r, &g, &b, &c);
    if (c == 0) {
      if (!MODE_SERIAL_PLOTTER && TAMPILKAN_LOG_SAMPEL) {
        Serial.print(MODE_LOG_CSV ? "#   - Sampel " : "   - Sampel ");
        Serial.print(i);
        Serial.println(" | Clear=0 (diabaikan)");
      }
      continue;
    }

    float red   = (float)r / c;
    float green = (float)g / c;
    float blue  = (float)b / c;

    float maxVal = max(red, max(green, blue));
    float minVal = min(red, min(green, blue));
    float delta  = maxVal - minVal;

    float hue = 0;
    if (delta > 0) {
      if (maxVal == red) {
        hue = 60.0 * fmod(((green - blue) / delta), 6.0);
      } else if (maxVal == green) {
        hue = 60.0 * (((blue - red) / delta) + 2.0);
      } else {
        hue = 60.0 * (((red - green) / delta) + 4.0);
      }
    }
    if (hue < 0) hue += 360.0;

    String label = "DIABAIKAN";
    if (hue >= 66 && hue <= 150) {
      skorHijau++;
      label = "HIJAU";
    } else if (hue >= 30 && hue < 66) {
      skorKuning++;
      label = "KUNING";
    }

    if (!MODE_SERIAL_PLOTTER && TAMPILKAN_LOG_SAMPEL) {
      Serial.print(MODE_LOG_CSV ? "#   - Sampel " : "   - Sampel ");
      Serial.print(i);
      Serial.print(" | Hue: "); Serial.print(hue, 1);
      Serial.print(" | C: "); Serial.print(c);
      Serial.print(" -> "); Serial.println(label);
    }
  }

  if (!MODE_SERIAL_PLOTTER && TAMPILKAN_LOG_SAMPEL) {
    Serial.print(MODE_LOG_CSV ? "#   Total Skor -> Kuning: " : "   Total Skor -> Kuning: ");
    Serial.print(skorKuning);
    Serial.print(" | Hijau: "); Serial.println(skorHijau);
  }

  return (skorHijau > skorKuning) ? "MENTAH" : "MASAK";
}

void loop() {
  if (cekObjekValid()) {
    nomorSiklus++;
    resetStatePIDDanEncoder();

    unsigned long waktuMulaiSiklus = millis();
    waktuMulaiSiklusGlobal = waktuMulaiSiklus;
    waktuPIDSebelumnya = waktuMulaiSiklus;
    waktuCetakPID = waktuMulaiSiklus;

    if (MODE_LOG_CSV && !MODE_SERIAL_PLOTTER) {
      Serial.print("# --- SIKLUS #");
      Serial.print(nomorSiklus);
      Serial.println(ADA_BEBAN ? " (DENGAN BEBAN) ---" : " (TANPA BEBAN) ---");
      catatBarisCSVJikaPerlu(waktuMulaiSiklus); // Detik 0
    } else if (!MODE_SERIAL_PLOTTER) {
      Serial.print("\n[1] SIKLUS #"); Serial.print(nomorSiklus);
      Serial.println(" -> Objek terdeteksi, tunggu 1 detik lalu klasifikasi warna...");
    }

    // Jeda 1 detik setelah HC-SR04 menerima input baru sebelum sensor warna mengklasifikasikan
    unsigned long waktuMulaiTungguWarna = millis();
    while (millis() - waktuMulaiTungguWarna < DELAY_WARNA_MS) {
      updateMotorPID(false);
    }

    String kesimpulan = ambilSampelWarna();

    if (!MODE_SERIAL_PLOTTER && !MODE_LOG_CSV) {
      Serial.print("\n[3] KESIMPULAN AKHIR: PISANG ");
      Serial.println(kesimpulan);
    }

    if (kesimpulan == "MENTAH") {
      servoPemilah.write(SUDUT_MENTAH);
    } else {
      servoPemilah.write(SUDUT_NETRAL);
    }

    while (millis() - waktuMulaiSiklus < DURASI_TOTAL_MS) {
      updateMotorPID(false);
    }
    catatBarisCSVJikaPerlu(millis()); // Detik 10

    servoPemilah.write(SUDUT_NETRAL);
    motorBerhenti();

    if (MODE_SERIAL_PLOTTER) {
      Serial.println("Target_RPM:0,Aktual_RPM:0,Tenaga_PWM_Persen:0");
    } else if (MODE_LOG_CSV) {
      Serial.println("# --- SELESAI SIKLUS ---");
    } else {
      Serial.println("[5] SELESAI (10 Detik) -> Motor DC berhenti. Menunggu pisang baru...\n");
      Serial.println("====================================================");
    }

    // Tunggu objek keluar dari zona deteksi agar siklus berikutnya tidak langsung terpicu
    unsigned long batasTungguKeluar = millis();
    while (cekObjekValid() && (millis() - batasTungguKeluar < 15000)) {
      delay(100);
    }
    delay(500);
  } else if (MODE_SERIAL_PLOTTER) {
    Serial.println("Target_RPM:0,Aktual_RPM:0,Tenaga_PWM_Persen:0");
    delay(100);
  }
}