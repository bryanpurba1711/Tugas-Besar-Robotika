# Estimasi Torsi Tabrakan Eksternal Tanpa Sensor pada Manipulator Robot Planar

**EL4033 Robotika — Perbandingan Generalized Momentum Observer (GMO) dan Estimator Torsi Berbasis MLP (V3)**

Proyek ini menyimulasikan manipulator dua tautan dengan dua sendi (2R) pada bidang vertikal. Generalized Momentum Observer (GMO) dibandingkan dengan kompensasi ketidakpastian berbasis Multi-Layer Perceptron (MLP) dan ensemble tiga MLP. Istilah *sensorless* berarti torsi eksternal diperkirakan tanpa sensor gaya/torsi eksternal, berdasarkan posisi sendi, kecepatan sendi, dan torsi motor yang terukur.

Lihat [video animasi simulasi](demo/animasi%20robot.mp4) dan buka [simulator interaktif](demo/simulator.html) di peramban.

## Menjalankan ulang simulasi di Windows

Unduh atau klon repository, lalu buka PowerShell pada folder yang berisi `extended.py`. Eksperimen tervalidasi sebelumnya dijalankan dengan Python 3.14.0. Untuk menyiapkan lingkungan dan menjalankan pemeriksaan dasar:

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe main.py check
.\.venv\Scripts\python.exe extended.py --out outputs/reproduksi_ulang
```

Perintah terakhir melatih tiga MLP V3, mengalibrasi detektor, memilih metode menggunakan data pengembangan, lalu mengevaluasi lintasan uji baru. Proses dapat berlangsung beberapa menit.

Untuk menjalankan evaluasi dengan model V3 terlatih yang disertakan (tanpa melatih ulang), gunakan:

```powershell
.\.venv\Scripts\python.exe extended.py --reuse-models output --out outputs/reproduksi_ulang
```

`output/` berisi artefak hasil benchmark V3 Windows yang telah disertakan. Gunakan folder keluaran terpisah agar hasil tersebut tetap terjaga.

## Model dinamika robot

Manipulator 2R pada bidang vertikal dimodelkan dengan persamaan:

$$
M(q)\ddot q+C(q,\dot q)\dot q+g(q)+D\dot q=\tau_m+\tau_{\mathrm{ext}}.
$$

Di sini, $q$ adalah posisi sendi, $\dot q$ adalah kecepatan sendi, $M$ adalah matriks inersia, $C\dot q$ adalah torsi Coriolis dan sentrifugal, $g$ adalah torsi gravitasi, $D\dot q$ adalah gesekan viskos, $\tau_m$ adalah torsi motor, dan $\tau_{\mathrm{ext}}$ adalah torsi eksternal yang diinjeksi pada sendi. Pengendali menggunakan PD dengan kompensasi gravitasi nominal.

| Parameter nominal | Nilai |
|---|---:|
| Panjang tautan 1 / tautan 2 | 0,5 / 0,4 m |
| Massa tautan 1 / tautan 2 | 2,0 / 1,5 kg |
| Redaman viskos per sendi | 0,10 N·m·s/rad |
| Percepatan gravitasi | 9,81 m/s² |
| Waktu sampling | 1 ms |
| Sampel per lintasan simulasi | 10.000 |
| Simpangan baku noise posisi / kecepatan nominal | 0,001 rad / 0,01 rad/s |

Kedua estimator memakai pengukuran posisi sendi, kecepatan sendi, dan torsi motor. Pada saat inferensi, estimator tidak menerima percepatan sendi terukur ataupun torsi eksternal sebenarnya.

## Generalized Momentum Observer (GMO)

Momentum tergeneralisasi nominal didefinisikan sebagai $p=M_n(q)\dot q$. Kontribusi turunan momentum nominal adalah

$$
\beta=\tau_m+C_n(q,\dot q)^T\dot q-g_n(q)-D_n\dot q.
$$

Pada dinamika yang cocok dengan model nominal, residual observer memenuhi $\dot r=K(\tau_{\mathrm{ext}}-r)$. Implementasi diskret di kode menggunakan $r[0]=0$:

$$
r[k]=(1-K\Delta t)r[k-1]+K\big(p[k]-p[k-1]-\Delta t\,\beta[k-1]\big).
$$

Gain ditetapkan sebesar $K=40\ \mathrm{s}^{-1}$ dan dipertahankan sama dengan V2. Ketidakcocokan model dan noise pengukuran juga dapat memengaruhi residual.

Referensi torsi terfilter yang digunakan untuk evaluasi utama mengikuti respons ideal observer:

$$
y[0]=0,\qquad y[k]=(1-K\Delta t)y[k-1]+K\Delta t\,\tau_{\mathrm{ext}}[k-1].
$$

Galat terhadap torsi eksternal asli juga dilaporkan untuk memperlihatkan pengaruh keterlambatan observer.

## Estimator neural GMO + MLP

MLP mempelajari koreksi ketidakpastian $u[k]=r[k]-y[k]$ dari lintasan simulasi berlabel. Estimasi torsi tabrakan terkoreksi dihitung sebagai

$$
\widehat{\tau}_{\mathrm{ext},f}[k]=r[k]-f_\theta(x[k]).
$$

Masukan terdiri atas 22 fitur kausal: sinus dan kosinus sudut sendi terukur; kecepatan dan torsi motor terukur; residual GMO; rata-rata eksponensial residual dengan konstanta waktu 3, 15, 80, dan 450 ms; serta rata-rata eksponensial torsi motor tertunda dikurangi gesekan viskos nominal dengan konstanta waktu 80 dan 450 ms. Fitur tidak menggunakan label tabrakan, torsi sebenarnya, skala massa, atau sampel masa depan.

Jaringan memiliki dua lapisan tersembunyi berisi 64 unit ReLU dan dua keluaran torsi. Optimisasi menggunakan Adam dengan laju pembelajaran 0,001, ukuran batch 256, dan regularisasi L2 sebesar 0,001. Fitur distandardisasi berdasarkan data pelatihan saja. Model dilatih sampai 40 epoch dan checkpoint dengan MSE koreksi validasi terendah dipilih. Ensemble menghitung rata-rata prediksi dari tiga MLP yang dilatih dengan seed 11, 22, dan 33.

Model V2 digunakan sebagai pembanding. V3 memperluas keragaman pelatihan, pemilihan metode pada data pengembangan, kalibrasi detektor, dan evaluasi. Hasil V2 historis yang memakai protokol berbeda tidak dibandingkan langsung dengan hasil V3.

## Protokol pelatihan dan evaluasi

Pelatihan V3 menggunakan 56 seed lintasan independen. Setiap seed menghasilkan lintasan bebas tabrakan dan lintasan dengan tabrakan. Variasi mencakup massa dan noise, sebagian perubahan massa antar-tautan dan redaman, serta pulsa lemah, kuat, pendek, sinusoidal, dan khusus untuk salah satu sendi. Validasi checkpoint menggunakan 14 lintasan terpisah dengan variasi serupa.

Pemilihan model memakai empat seed gerak pengembangan per skenario. GMO+MLP V2, model V3 seed 11, atau ensemble dipilih berdasarkan skor rata-rata RMSE pada jendela tabrakan ditambah 0,25 kali RMSE pada kondisi bersih. Seed 11 ditetapkan sebelumnya sebagai kandidat model tunggal. Data uji akhir tidak digunakan untuk pemilihan.

Kalibrasi memakai 30 lintasan tanpa tabrakan dengan skala massa 0,93, 1, dan 1,07 pada noise nominal. Alarm dikonfirmasi setelah sejumlah sampel berturut-turut melewati ambang. Untuk persistensi 1, 3, 5, 8, dan 12 sampel, ambang dikalibrasi terhadap persentil ke-95 dari skor maksimum pada blok kondisi bersih berdurasi satu detik. Persistensi dipilih pada data pengembangan dan semua pengaturan dibekukan sebelum evaluasi akhir. Ambang tambahan mengevaluasi target 1%, 5%, 10%, dan 20% blok kalibrasi yang menghasilkan alarm; angka ini adalah pilihan desain simulasi, bukan persyaratan keselamatan perangkat keras.

Pengujian akhir memakai delapan seed gerak baru per kondisi. Terdapat 14 skenario: nominal; massa seragam ±15%; noise tiga kali lipat; pulsa lemah, kuat, pendek, dan sinusoidal; tabrakan pada sendi 1 saja atau sendi 2 saja; perubahan massa ±15% bersama noise tiga kali lipat; massa/redaman asimetris; serta massa +25% yang berada di luar rentang pelatihan. Setiap lintasan tabrakan memuat tiga kejadian, sehingga keseluruhan pengujian mencakup 336 kejadian. Kejadian dalam lintasan dan antar-skenario berkorelasi; jumlah ini tidak boleh dianggap sebagai sampel statistik independen. Tabrakan dimodelkan sebagai injeksi torsi sendi, bukan simulasi mekanika kontak.

Recall kejadian menghitung tepi alarm naik baru yang berada di dalam jendela tabrakan fisik. Waktu tunda dihitung hanya untuk kejadian yang terdeteksi. Metrik kondisi bersih dihitung dari lintasan pasangan tanpa tabrakan. Alarm di luar jendela pada lintasan tabrakan juga dapat mencakup peluruhan residual observer. Seluruh hasil bersifat deskriptif untuk simulasi; belum ada validasi pada robot fisik.

Implementasi streaming mempertahankan state observer dan filter, kemudian menjalankan inferensi MLP satu sampel beserta penghitung persistensi. Keluaran dibandingkan secara numerik dengan estimasi batch. Waktu komputasi yang dicatat tidak mencakup I/O sensor, penjadwalan sistem operasi, jaringan robot, ataupun latensi aktuator. Waktu sampling 1 ms adalah acuan anggaran komputasi, bukan bukti jaminan waktu nyata keras.

## Hasil benchmark Windows terverifikasi

Keempat metode dievaluasi pada lintasan uji V3 berpasangan yang sama. Ensemble dipilih menggunakan data pengembangan independen sebelum hasil uji akhir dibuka.

| Metode | RMSE terfilter (N·m) | RMSE torsi asli (N·m) | RMSE bersih (N·m) | Terdeteksi | Tunda rata-rata (ms) | Okupansi alarm bersih (%) |
|---|---:|---:|---:|---:|---:|---:|
| GMO | 0,884 | 1,415 | 0,877 | 190/336 | 26,36 | 19,50 |
| GMO+MLP V2 | 0,341 | 1,151 | 0,046 | 327/336 | 10,64 | 2,48 |
| V3 seed 11 | 0,304 | 1,129 | 0,036 | 332/336 | 6,77 | 1,27 |
| V3 ensemble | 0,314 | 1,144 | 0,028 | 332/336 | 5,81 | 1,42 |

Waktu tunda rata-rata hanya dihitung untuk kejadian yang terdeteksi. Ensemble mendeteksi 332 dari 336 kejadian (98,81%) dan memiliki empat kejadian terlewat: dua pulsa lemah dan dua tabrakan yang hanya mengenai sendi 1. Dibandingkan V2, ensemble menurunkan RMSE bersih dan waktu tunda rata-rata, tetapi RMSE tabrakan terfilter sedikit lebih tinggi daripada V3 seed 11. Persentase blok bersih satu detik yang mengalami alarm adalah 15,54% untuk ensemble dan 11,07% untuk V2. Jadi, peningkatan hasil tidak berlaku pada semua metrik. Persentil ke-95 waktu komputasi streaming ensemble yang teramati pada satu komputer Windows adalah 144,21 µs; hasil tersebut bukan jaminan waktu nyata keras.

Hasil lengkap tersedia dalam `output/metrics_extended.json`, `output/per_rollout.csv`, `output/threshold_sweep.csv`, dan `output/manifest_extended.json`. Grafik benchmark dan trade-off ambang disimpan di folder `output/`. Ringkasan hasil juga tersedia di `HASIL_V3.md`.

## Isi repository

| Lokasi | Kegunaan |
|---|---|
| `dynamics.py` | Model plant 2R, injeksi torsi, dan pengukuran simulasi |
| `estimators.py` | GMO, torsi terfilter, fitur MLP, pelatihan, dan inferensi |
| `streaming.py` | Estimasi streaming per sampel |
| `main.py` | Pemeriksaan dinamika, observer, fitur kausal, dan isolasi label |
| `extended.py` | Pelatihan V3, pemilihan metode, kalibrasi, serta benchmark uji |
| `measure_streaming.py` | Pengukuran ulang waktu komputasi streaming |
| `plot_examples.py` | Pembuatan grafik lintasan uji contoh |
| `animate_robot.py` | Pembuatan animasi dari lintasan uji tetap dan model tersimpan |
| `export_interactive.py`, `interactive_template.html` | Pembentukan simulator offline untuk seluruh skenario |
| `baseline/` | Model dan metrik acuan V2 |
| `output/` | Checkpoint, konfigurasi, metrik, data, dan grafik hasil V3 |
| `demo/` | Video animasi dan simulator interaktif |

## Animasi dan simulator interaktif

Untuk membuat ulang animasi, instal FFmpeg dan pastikan programnya tersedia pada PATH, lalu jalankan:

```powershell
.\.venv\Scripts\python.exe animate_robot.py --out output
```

Animasi menunjukkan sudut sendi terukur dan sinyal torsi eksternal tersinkron pada seed uji tetap 11000: skenario nominal, gabungan dengan massa lebih besar, dan pulsa lemah. Sorotan sendi menunjukkan lokasi injeksi torsi simulasi; animasi tidak memperkirakan titik kontak fisik. Label alarm dihitung dari persistensi dan ambang yang dibekukan.

Untuk simulator interaktif, buka `demo/simulator.html` secara lokal di peramban. Pilih skenario, jalankan atau jeda, geser waktu simulasi, dan atur kecepatan pemutaran. Buat ulang berkas HTML setelah benchmark dengan:

```powershell
.\.venv\Scripts\python.exe export_interactive.py --out output
```

## Referensi

- A. De Luca dan R. Mattone, [Sensorless Robot Collision Detection and Hybrid Force/Motion Control](https://doi.org/10.1109/ROBOT.2005.1570247), IEEE ICRA, 2005.
- D. Lim, M.-J. Kim, J. Cha, dan J. Park, [MOB-Net: Limb-modularized Uncertainty Torque Learning of Humanoids for Sensorless External Torque Estimation](https://doi.org/10.1177/02783649241260428), *The International Journal of Robotics Research*, 2025. Lihat juga [pracetak terbuka](https://arxiv.org/html/2402.11221v2), Bagian 3.4 dan 4.3. V3 mengadaptasi kompensasi ketidakpastian untuk model 2R dengan ensemble MLP; proyek ini bukan reproduksi arsitektur GRU humanoid pada paper tersebut.

## Pernyataan penggunaan AI generatif

ChatGPT digunakan untuk membantu implementasi algoritma, rancangan eksperimen, revisi kode, analisis, dokumentasi, dan animasi. Benchmark Windows direproduksi oleh anggota proyek. Pekerjaan ini berbasis simulasi dan tidak mengklaim validasi pada robot fisik.
