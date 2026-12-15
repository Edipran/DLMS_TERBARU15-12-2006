# HUDA AUDIO — DLMS 2-In 4-Out (ESP32-S3 N16R8)

Firmware Digital Loudspeaker Management System (DLMS) 2-Input 4-Output berbasis **ESP32-S3 N16R8** (48 kHz / I2S 32-bit).

## Jalur Audio
- PCM1808: 2 kanal input, diterima melalui I2S0 full-duplex.
- PCM1502/PCM5102A: 2 device stereo, masing-masing menerima output melalui I2S0 dan I2S1.
- I2S0 menjadi master untuk BCLK, LRCLK, dan MCLK.
- I2S1 menjadi slave TX menggunakan BCLK dan LRCLK dari I2S0.
- Format slot: 32-bit stereo I2S Philips.

## Struktur Folder
- `DLMS_ESP32S3_2x4.ino` : File utama untuk kompilasi menggunakan **Arduino IDE**.
- `src/main.cpp` & `platformio.ini` : Struktur proyek untuk **PlatformIO** & **GitHub Actions**.
- `.github/workflows/build.yml` : Otomatis meng-compile kode menjadi file `firmware.bin` setiap kali di-upload/push ke GitHub.

## Cara Mendapatkan File `.BIN` Otomatis di GitHub
1. Ekstrak file ZIP ini dan upload seluruh isinya ke repository baru di **GitHub**.
2. Buka tab **Actions** pada repository GitHub Anda.
3. Tunggu proses *Build ESP32-S3 Firmware (.BIN)* selesai (centang hijau).
4. Klik workflow yang selesai, lalu unduh file **`DLMS_ESP32S3_2x4_Firmware`** di bagian **Artifacts** yang berisi `firmware.bin`.
