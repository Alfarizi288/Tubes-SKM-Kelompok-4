# Tubes SKM Kelompok 4

Konveyor pemilah pisang berbasis ESP32. Kecepatan motor DC dijaga dengan kendali PID closed-loop, lalu pisang dipilah menjadi **masak** atau **mentah** berdasarkan warnanya.

## Cara kerja

1. Sensor HC-SR04 mendeteksi pisang pada jarak 2 sampai 12 cm, lalu motor konveyor mulai berjalan.
2. PID menjaga putaran motor di 55 RPM dengan umpan balik dari rotary encoder, dihitung setiap 50 ms.
3. Setelah 1 detik, sensor TCS34725 mengambil 10 sampel warna. Hue 30° sampai di bawah 66° dihitung kuning, dan 66° sampai 150° dihitung hijau.
4. Jika sampel hijau lebih banyak, pisang dianggap mentah dan servo bergerak ke 58°. Selain itu pisang dianggap masak dan servo tetap di 0°.
5. Setelah 10 detik, motor berhenti, servo kembali ke 0°, dan sistem menunggu pisang berikutnya.

### Diagram blok

![Diagram blok sistem kendali loop tertutup PID](diagram/Diagram%20blok%20sistem%20kendali%20loop%20tertutup%20PID.png)

### Flowchart kendali PID

![Flowchart sistem kendali loop tertutup PID](diagram/Flowchart%20sistem%20kendali%20loop%20tertutup%20PID.png)

## Komponen dan pin

| Komponen | Pin komponen | Pin ESP32 |
|---|---|---|
| Driver motor L298N | ENA | GPIO 25 |
| | IN1 | GPIO 27 |
| | IN2 | GPIO 26 |
| Encoder motor DC JGA25-370 (60 RPM) | A | GPIO 32 |
| | B | GPIO 33 |
| Sensor jarak HC-SR04 | TRIG | GPIO 13 |
| | ECHO | GPIO 12 |
| Servo pemilah | Sinyal | GPIO 14 |
| Sensor warna TCS34725 | SDA | GPIO 21 |
| | SCL | GPIO 22 |

## Parameter kendali

| Parameter | Nilai |
|---|---|
| Setpoint | 55 RPM |
| Kp | 8.5 |
| Ki | 6.0 |
| Kd | 0.15 |
| Pulsa per putaran output | 1133 |
| Batas PWM | 26 sampai 255 |

## Cara menjalankan

1. Pasang board **esp32 by Espressif Systems** lewat Boards Manager di Arduino IDE.
2. Pasang library **Adafruit TCS34725** dan **ESP32Servo** lewat Library Manager.
3. Buka `KODECONVEYOR_RPM_LOGSAMPEL_SERIALPLOTTER/KODECONVEYOR_RPM_LOGSAMPEL_SERIALPLOTTER.ino`. Nama folder harus tetap sama dengan nama file.
4. Pilih board dan port ESP32, lalu upload.
5. Buka Serial Monitor dengan baud rate **115200**.

## Mode tampilan serial

Atur konstanta di bagian atas kode sebelum upload.

| Konstanta | Bawaan | Fungsi |
|---|---|---|
| `MODE_LOG_CSV` | `true` | Mencetak RPM dan error tiap detik (0 sampai 10) dalam format CSV |
| `MODE_SERIAL_PLOTTER` | `false` | Mengirim data untuk grafik Serial Plotter, dan mematikan keluaran CSV |
| `ADA_BEBAN` | `true` | Menentukan data CSV masuk ke kolom dengan beban atau tanpa beban |
| `TAMPILKAN_LOG_SAMPEL` | `false` | Menampilkan hasil tiap sampel warna |

Jika `MODE_LOG_CSV` dan `MODE_SERIAL_PLOTTER` sama-sama `false`, Serial Monitor menampilkan pesan status dan hasil klasifikasi pisang.
