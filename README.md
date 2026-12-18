# HUDA AUDIO — DLMS 2-In 4-Out (ESP32-S3 N16R8)

Firmware Digital Loudspeaker Management System (DLMS) 2-Input 4-Output berbasis **ESP32-S3 N16R8** (48 kHz / I2S 32-bit).

## Jalur Audio
- PCM1808: 2 kanal input, diterima melalui I2S0 full-duplex.
- PCM1502/PCM5102A: 2 device stereo, masing-masing menerima output melalui I2S0 dan I2S1.
- I2S0 menjadi master untuk BCLK, LRCLK, dan MCLK.
- I2S1 menjadi slave TX menggunakan BCLK dan LRCLK dari I2S0.
- Format slot: 32-bit stereo I2S Philips.
- Firmware/display wiring tetap untuk ST7789 240×320; tidak kompatibel langsung dengan ST7796 320×480.
- TFT: MATRIX mengatur sumber sinyal per output; menu Input menampilkan pilihan Input A dan Input B dan tiap kanal dapat disetel sendiri. Menu pengaturan memperbarui area terkait tanpa menghapus seluruh layar. Splash menampilkan `SHELIN_AUDIO` biru dengan animasi masuk dari kiri.

## Fitur DSP
- Input L/R: gain ±12 dB, mute, phase invert, input modes Stereo / B=A / A+B, 9-band parametric EQ, noise gate, limiter dengan threshold, ratio, attack, dan release.
- Output 1–4: matrix routing, gain ±12 dB, mute, phase invert, delay 0–300 ms, crossover HPF/LPF dengan Linkwitz–Riley/Butterworth/Bessel dan slope 12/24/48 dB per octave, 9-band parametric EQ, noise gate, limiter, serta master volume 0 sampai -60 dB.
- Preset menyimpan parameter semua kanal; input/output link membagikan gain dan mute tanpa menggabungkan EQ atau crossover. Web UI menyediakan salin kanal ke kanal lain/semua output; TFT juga menyediakan salin output dengan konfirmasi klik.
- Buka web UI di `http://192.168.4.1`; perubahan tersimpan otomatis setelah jeda, dan tersedia tombol simpan preset aktif.

## Struktur Folder
- `DLMS_ESP32S3_2x4.ino` : File utama untuk kompilasi menggunakan **Arduino IDE**.
- `src/main.cpp` & `platformio.ini` : Struktur proyek untuk **PlatformIO** & **GitHub Actions**.
- `.github/workflows/build.yml` : Otomatis meng-compile kode menjadi file `firmware.bin` setiap kali di-upload/push ke GitHub.

## Cara Mendapatkan File `.BIN` Otomatis di GitHub
1. Ekstrak file ZIP ini dan upload seluruh isinya ke repository baru di **GitHub**.
2. Buka tab **Actions** pada repository GitHub Anda.
3. Tunggu proses *Build ESP32-S3 Firmware (.BIN)* selesai (centang hijau).
4. Klik workflow yang selesai, lalu unduh file **`DLMS_ESP32S3_2x4_Firmware`** di bagian **Artifacts** yang berisi `firmware.bin`.
