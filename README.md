# Estimasi Torsi Tabrakan Eksternal Tanpa Sensor pada Manipulator Robot Planar

**EL4033 Robotika — Perbandingan Generalized Momentum Observer (GMO) dan Estimator Torsi Berbasis MLP (V3)**

Dalam proyek ini, kami menyimulasikan manipulator dua tautan dengan dua sendi (2R) pada bidang vertikal. Kami membandingkan Generalized Momentum Observer (GMO) dengan kompensasi ketidakpastian berbasis Multi-Layer Perceptron (MLP) dan ensemble tiga MLP. Kami menggunakan istilah *sensorless* karena memperkirakan torsi eksternal tanpa sensor gaya/torsi eksternal, berdasarkan posisi sendi, kecepatan sendi, dan torsi motor yang terukur.

Lihat [video animasi simulasi](demo/animasi%20robot.mp4) dan buka [simulator interaktif](demo/simulator.html) di peramban.

## Menjalankan ulang simulasi di Windows

Untuk menjalankan ulang simulasi, unduh atau klon repository, lalu buka PowerShell pada folder yang berisi `extended.py`. Kami menjalankan eksperimen terverifikasi menggunakan Python 3.14.0. Siapkan lingkungan dan jalankan pemeriksaan dasar dengan perintah berikut:

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe main.py check
.\.venv\Scripts\python.exe extended.py --out outputs/reproduksi_ulang
```

Dengan perintah terakhir, kami melatih tiga MLP V3, mengalibrasi detektor, memilih metode menggunakan data pengembangan, lalu mengevaluasi lintasan uji baru. Proses ini dapat berlangsung beberapa menit.

Untuk menjalankan evaluasi tanpa melatih ulang, kami menyertakan model V3 terlatih yang dapat digunakan dengan perintah berikut:

```powershell
.\.venv\Scripts\python.exe extended.py --reuse-models output --out outputs/reproduksi_ulang
```

Kami menyertakan artefak benchmark V3 hasil pengujian Windows pada folder `output/`. Gunakan folder keluaran baru agar hasil tersebut tetap terjaga.

## Model dinamika robot

Kami memodelkan manipulator 2R pada bidang vertikal menggunakan persamaan:

$$
M(q)\ddot q+C(q,\dot q)\dot q+g(q)+D\dot q=\tau_m+\tau_{\mathrm{ext}}.
$$

Di sini, $q$ adalah posisi sendi, $\dot q$ adalah kecepatan sendi, $M$ adalah matriks inersia, $C\dot q$ adalah torsi Coriolis dan sentrifugal, $g$ adalah torsi gravitasi, $D\dot q$ adalah gesekan viskos, $\tau_m$ adalah torsi motor, dan $\tau_{\mathrm{ext}}$ adalah torsi eksternal yang diinjeksi pada sendi. Kami menggunakan pengendali PD dengan kompensasi gravitasi nominal.

| Parameter nominal | Nilai |
|---|---:|
| Panjang tautan 1 / tautan 2 | 0,5 / 0,4 m |
| Massa tautan 1 / tautan 2 | 2,0 / 1,5 kg |
| Redaman viskos per sendi | 0,10 N·m·s/rad |
| Percepatan gravitasi | 9,81 m/s² |
| Waktu sampling | 1 ms |
| Sampel per lintasan simulasi | 10.000 |
| Simpangan baku noise posisi / kecepatan nominal | 0,001 rad / 0,01 rad/s |

Kami memberikan kedua estimator pengukuran posisi sendi, kecepatan sendi, dan torsi motor. Saat inferensi, estimator tidak menerima percepatan sendi terukur ataupun torsi eksternal sebenarnya.

## Generalized Momentum Observer (GMO)

Kami mendefinisikan momentum tergeneralisasi nominal sebagai $p=M_n(q)\dot q$. Kontribusi turunan momentum nominal kami tuliskan sebagai

$$
\beta=\tau_m+C_n(q,\dot q)^T\dot q-g_n(q)-D_n\dot q.
$$

Pada dinamika yang cocok dengan model nominal, residual observer memenuhi $\dot r=K(\tau_{\mathrm{ext}}-r)$. Dalam kode, kami menggunakan implementasi diskret dengan $r[0]=0$:

$$
r[k]=(1-K\Delta t)r[k-1]+K\big(p[k]-p[k-1]-\Delta t\,\beta[k-1]\big).
$$

Kami menetapkan gain sebesar $K=40\ \mathrm{s}^{-1}$ dan dipertahankan sama dengan V2. Ketidakcocokan model dan noise pengukuran juga dapat memengaruhi residual.

Untuk evaluasi utama, kami menggunakan referensi torsi terfilter yang mengikuti respons ideal observer:

$$
y[0]=0,\qquad y[k]=(1-K\Delta t)y[k-1]+K\Delta t\,\tau_{\mathrm{ext}}[k-1].
$$

Kami juga menghitung galat terhadap torsi eksternal asli agar pengaruh keterlambatan observer.

## Estimator neural GMO + MLP

Kami melatih MLP untuk mempelajari koreksi ketidakpastian $u[k]=r[k]-y[k]$ dari lintasan simulasi berlabel. Kami menghitung estimasi torsi tabrakan terkoreksi sebagai

$$
\widehat{\tau}_{\mathrm{ext},f}[k]=r[k]-f_\theta(x[k]).
$$

Kami menggunakan 22 fitur kausal sebagai masukan: sinus dan kosinus sudut sendi terukur; kecepatan dan torsi motor terukur; residual GMO; rata-rata eksponensial residual dengan konstanta waktu 3, 15, 80, dan 450 ms; serta rata-rata eksponensial torsi motor tertunda dikurangi gesekan viskos nominal dengan konstanta waktu 80 dan 450 ms. Kami tidak menggunakan label tabrakan, torsi sebenarnya, skala massa, atau sampel masa depan.

Kami menggunakan jaringan dengan dua lapisan tersembunyi berisi 64 unit ReLU dan dua keluaran torsi. Kami mengoptimalkan jaringan menggunakan Adam dengan laju pembelajaran 0,001, ukuran batch 256, dan regularisasi L2 sebesar 0,001. Kami menstandardisasi fitur berdasarkan data pelatihan saja. Kami melatih model hingga 40 epoch dan memilih checkpoint dengan MSE koreksi validasi terendah. Untuk ensemble, kami menghitung rata-rata prediksi dari tiga MLP yang dilatih dengan seed 11, 22, dan 33.

Kami menggunakan model V2 sebagai pembanding. Pada V3, kami memperluas keragaman pelatihan, pemilihan metode pada data pengembangan, kalibrasi detektor, dan evaluasi. Karena protokolnya berbeda, kami tidak membandingkan langsung hasil historis V2 dengan hasil V3.

## Protokol pelatihan dan evaluasi

Kami melatih model V3 menggunakan 56 seed lintasan independen. Setiap seed menghasilkan lintasan bebas tabrakan dan lintasan dengan tabrakan. Variasi mencakup massa dan noise, sebagian perubahan massa antar-tautan dan redaman, serta pulsa lemah, kuat, pendek, sinusoidal, dan khusus untuk salah satu sendi. Untuk memvalidasi checkpoint, kami menggunakan 14 lintasan terpisah dengan variasi serupa.

Kami memilih model menggunakan empat seed gerak pengembangan per skenario. GMO+MLP V2, model V3 seed 11, atau ensemble dipilih berdasarkan skor rata-rata RMSE pada jendela tabrakan ditambah 0,25 kali RMSE pada kondisi bersih. Kami menetapkan seed 11 sebelumnya sebagai kandidat model tunggal dan tidak menggunakan data uji akhir untuk pemilihan.

Kami mengalibrasi menggunakan 30 lintasan tanpa tabrakan dengan skala massa 0,93, 1, dan 1,07 pada noise nominal. Alarm dikonfirmasi setelah sejumlah sampel berturut-turut melewati ambang. Untuk persistensi 1, 3, 5, 8, dan 12 sampel, ambang dikalibrasi terhadap persentil ke-95 dari skor maksimum pada blok kondisi bersih berdurasi satu detik. Kami memilih persistensi pada data pengembangan dan membekukan semua pengaturan sebelum evaluasi akhir. Ambang tambahan mengevaluasi target 1%, 5%, 10%, dan 20% blok kalibrasi yang menghasilkan alarm; angka ini adalah pilihan desain simulasi, bukan persyaratan keselamatan perangkat keras.

Kami menguji delapan seed gerak baru per kondisi akhir dengan 14 skenario: nominal; massa seragam ±15%; noise tiga kali lipat; pulsa lemah, kuat, pendek, dan sinusoidal; tabrakan pada sendi 1 saja atau sendi 2 saja; perubahan massa ±15% bersama noise tiga kali lipat; massa/redaman asimetris; serta massa +25% yang berada di luar rentang pelatihan. Setiap lintasan tabrakan memuat tiga kejadian, sehingga keseluruhan pengujian mencakup 336 kejadian. Kejadian dalam lintasan dan antar-skenario berkorelasi; jumlah ini tidak boleh dianggap sebagai sampel statistik independen. Tabrakan dimodelkan sebagai injeksi torsi sendi, bukan simulasi mekanika kontak.

Kami menghitung recall kejadian tepi alarm naik baru yang berada di dalam jendela tabrakan fisik. Kami menghitung waktu tunda hanya untuk kejadian yang terdeteksi. Kami menghitung metrik kondisi bersih dari lintasan pasangan tanpa tabrakan. Alarm di luar jendela pada lintasan tabrakan juga dapat mencakup peluruhan residual observer. Hasil yang kami laporkan bersifat deskriptif untuk simulasi; kami belum memvalidasikannya pada robot fisik.

Dalam implementasi streaming, kami mempertahankan state observer dan filter, kemudian menjalankan inferensi MLP satu sampel beserta penghitung persistensi. Kami membandingkan keluaran secara numerik dengan estimasi batch. Pengukuran waktu komputasi kami tidak mencakup I/O sensor, penjadwalan sistem operasi, jaringan robot, ataupun latensi aktuator. Waktu sampling 1 ms adalah acuan anggaran komputasi, bukan bukti jaminan waktu nyata keras.

## Hasil benchmark Windows terverifikasi

Kami mengevaluasi keempat metode pada lintasan uji V3 berpasangan yang sama. Kami memilih ensemble menggunakan data pengembangan independen sebelum membuka hasil uji akhir.

| Metode | RMSE terfilter (N·m) | RMSE torsi asli (N·m) | RMSE bersih (N·m) | Terdeteksi | Tunda rata-rata (ms) | Okupansi alarm bersih (%) |
|---|---:|---:|---:|---:|---:|---:|
| GMO | 0,884 | 1,415 | 0,877 | 190/336 | 26,36 | 19,50 |
| GMO+MLP V2 | 0,341 | 1,151 | 0,046 | 327/336 | 10,64 | 2,48 |
| V3 seed 11 | 0,304 | 1,129 | 0,036 | 332/336 | 6,77 | 1,27 |
| V3 ensemble | 0,314 | 1,144 | 0,028 | 332/336 | 5,81 | 1,42 |

Kami menghitung waktu tunda rata-rata hanya untuk kejadian yang terdeteksi. Ensemble mendeteksi 332 dari 336 kejadian (98,81%) dan memiliki empat kejadian terlewat: dua pulsa lemah dan dua tabrakan yang hanya mengenai sendi 1. Dibandingkan V2, ensemble menurunkan RMSE bersih dan waktu tunda rata-rata, tetapi RMSE tabrakan terfilter sedikit lebih tinggi daripada V3 seed 11. Persentase blok bersih satu detik yang mengalami alarm adalah 15,54% untuk ensemble dan 11,07% untuk V2. Jadi, peningkatan hasil tidak berlaku pada semua metrik. Persentil ke-95 waktu komputasi streaming ensemble yang teramati pada satu komputer Windows adalah 144,21 µs; hasil tersebut bukan jaminan waktu nyata keras.

Kami menyimpan hasil lengkap dalam `output/metrics_extended.json`, `output/per_rollout.csv`, `output/threshold_sweep.csv`, dan `output/manifest_extended.json`. Kami menyimpan grafik benchmark dan trade-off ambang di folder `output/`. Ringkasan hasil kami juga tersedia di `HASIL_V3.md`.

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

Untuk membuat ulang animasi, kami memasang FFmpeg dan memastikan program tersedia pada PATH, lalu menjalankan:

```powershell
.\.venv\Scripts\python.exe animate_robot.py --out output
```

Dalam animasi, kami menampilkan sudut sendi terukur dan sinyal torsi eksternal tersinkron pada seed uji tetap 11000: skenario nominal, gabungan dengan massa lebih besar, dan pulsa lemah. Sorotan sendi memperlihatkan lokasi injeksi torsi simulasi; animasi tidak memperkirakan titik kontak fisik. Label alarm dihitung dari persistensi dan ambang yang dibekukan.

Untuk mencoba simulator interaktif, kami membuka `demo/simulator.html` secara lokal di peramban. Kita dapat memilih skenario, menjalankan atau menjeda simulasi, menggeser waktu, dan mengatur kecepatan pemutaran. Setelah benchmark, kita dapat membuat ulang HTML dengan:

```powershell
.\.venv\Scripts\python.exe export_interactive.py --out output
```

## Referensi

- A. De Luca dan R. Mattone, [Sensorless Robot Collision Detection and Hybrid Force/Motion Control](https://doi.org/10.1109/ROBOT.2005.1570247), IEEE ICRA, 2005.
- D. Lim, M.-J. Kim, J. Cha, dan J. Park, [MOB-Net: Limb-modularized Uncertainty Torque Learning of Humanoids for Sensorless External Torque Estimation](https://doi.org/10.1177/02783649241260428), *The International Journal of Robotics Research*, 2025. Lihat juga [pracetak terbuka](https://arxiv.org/html/2402.11221v2), Bagian 3.4 dan 4.3. V3 mengadaptasi kompensasi ketidakpastian untuk model 2R dengan ensemble MLP; proyek ini bukan reproduksi arsitektur GRU humanoid pada paper tersebut.

## Pernyataan penggunaan AI generatif

Kami menggunakan ChatGPT untuk membantu implementasi algoritma, rancangan eksperimen, revisi kode, analisis, dokumentasi, dan animasi. Kami mereproduksi benchmark Windows sebagai anggota proyek. Pekerjaan kami berbasis simulasi dan tidak mengklaim validasi pada robot fisik.
