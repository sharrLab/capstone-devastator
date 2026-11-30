# 🤖 ORION — Autonomous Tracked Mobile Robot (Odometry-Less)

**ORION** (*Obstacle-avoidance RPLiDAR Intelligence & Autonomous Navigation*) adalah robot tank otonom berbasis platform beroda rantai (*tracked vehicle*) yang mampu melakukan **pemetaan SLAM**, **navigasi titik tujuan (Nav2)**, **penghindaran rintangan reaktif**, dan **pengikut orang (*person following*)** di lingkungan *indoor* **tanpa menggunakan rotary encoder maupun sensor IMU**.

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white)
![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04_LTS-E95420?style=for-the-badge&logo=ubuntu&logoColor=white)
![ESP32-S3](https://img.shields.io/badge/MCU-ESP32--S3_Nano-E7352C?style=for-the-badge&logo=espressif&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?style=for-the-badge&logo=python&logoColor=white)

<p align="center">
  <img src="docs/images/fisik_robot_orion.png" alt="Fisik Robot ORION" width="46%">
  <img src="docs/images/desain_3d_orion.png" alt="Desain 3D CAD ORION" width="46%">
</p>

---

## ✨ Fitur Utama Sistem

* **Navigasi Tanpa Encoder & IMU:** Estimasi posisi dan kecepatan mengandalkan pencocokan pindaian laser (*LiDAR scan matching* via `rf2o_laser_odometry` & SLAM Toolbox) untuk mengatasi selip khas mekanisme *skid-steering* pada sasis tank.
* **Komputasi Terdistribusi (Onboard + Remote):**
  * **Raspberry Pi 3B+ (Onboard):** Akuisisi Slamtec RPLiDAR A2M12, jembatan serial ke mikrokontroler, penghindar rintangan reaktif, kompresi data scan Wi-Fi, dan mode *person follower*.
  * **Laptop Stasiun Kendali:** Pemetaan 2D (`slam_toolbox`), perencanaan jalur (`Nav2 Regulated Pure Pursuit`), teleoperasi joystick/keyboard, dan visualisasi `RViz2`.
* **Keamanan Berlapis (*Fail-Safe*):** Penghindar rintangan reaktif berjalan lokal di Raspberry Pi (tetap aman walau Wi-Fi terputus), disertai *watchdog timeout* (`500 ms`) dan proteksi *cutoff* baterai LiPo 3S pada firmware ESP32-S3 Nano.

---

## 🏗️ Arsitektur Perangkat Keras & Wiring

<p align="center">
  <img src="hardware/wiring/wiring_diagram_orion.png" alt="Diagram Wiring ORION" width="80%">
</p>

### Spesifikasi Komponen Utama
| Subsistem | Komponen | Keterangan |
| :--- | :--- | :--- |
| **Sasis & Aktuator** | DFRobot Devastator Tank + 2× Motor DC GA25370 (6V) | Dimensi `0,224 × 0,221 × 0,176 m`, massa `1,385 kg` |
| **Komputer Onboard** | Raspberry Pi 3 Model B+ | Ubuntu Server 24.04 LTS + ROS 2 Jazzy Base |
| **Mikrokontroler** | Waveshare ESP32-S3 Nano | Pembangkit PWM motor, *watchdog*, & pembaca tegangan baterai |
| **Driver Motor** | Dual H-Bridge L298N | Suplai motor `6 V` dari step-down XL4015 |
| **Sensor Utama** | Slamtec RPLiDAR A2M12 | Pemindaian 360° (mode Express), tinggi bidang scan `0,167 m` |
| **Sistem Daya** | Baterai LiPo 3S 11,1 V 2200 mAh 30C | Step-down XL4015 (`6 V` motor) & 2× MP1584 (`5 V` RPi & LiDAR) |

### Pemetaan Pin ESP32-S3 Nano ↔ L298N & Sensor Baterai
| Pin Board (GPIO) | Tujuan | Fungsi |
| :--- | :--- | :--- |
| `D5` (`GPIO 8`) | L298N `ENA` | Sinyal PWM motor kiri (`1 kHz`, 8-bit) |
| `D7` (`GPIO 10`) & `D8` (`GPIO 17`) | L298N `IN1` & `IN2` | Arah putaran motor kiri |
| `D6` (`GPIO 9`) | L298N `ENB` | Sinyal PWM motor kanan (`1 kHz`, 8-bit) |
| `D9` (`GPIO 18`) & `D10` (`GPIO 21`) | L298N `IN3` & `IN4` | Arah putaran motor kanan |
| `A0` (`GPIO 1`) | Pembagi Tegangan (`45 kΩ / 9,8 kΩ`) | Pemantauan tegangan baterai LiPo 3S & proteksi *cutoff* |

---

## 📂 Struktur Repositori

- **`firmware/esp32_s3_nano/`** — `esp32_s3_nano.ino` (kendali PWM motor, *watchdog*, & proteksi baterai LiPo 3S)
- **`pi/launch/`** — `robot.launch.py`, `robot_nav.launch.py`, `rplidar_a2m12.launch.py`
- **`pi/scripts/`** — `nano_bridge.py`, `obstacle_avoider.py`, `person_follower.py`, `scan_pack.py`, `scan_wifi_relay.py`
- **`pi/udev/`** — `98-nano.rules`, `99-rplidar.rules` (penamaan port serial tetap)
- **`laptop/`** — `nav.launch.py`, `manual.launch.py`, `scan_unpack.py`, `goal_keeper.py`, `teleop_manual.py`, `nav2_wifi.rviz`
- **`maps/`** — `ruang1.yaml` & `ruang1.pgm` (peta hasil SLAM resolusi `0,05 m/piksel`)
- **`hardware/`** — Rakitan desain 3D SolidWorks (`cad/`) & diagram kelistrikan (`wiring/`)
- **`docs/`** — Diagram blok arsitektur sistem & gambar dokumentasi

---

## 🚀 Cara Menjalankan Sistem

1. **Persiapan Awal:** Unggah `firmware/esp32_s3_nano/esp32_s3_nano.ino` via Arduino IDE (**Tools → USB CDC On Boot → Enabled**) dan salin aturan serial di Raspberry Pi:
   `sudo cp pi/udev/*.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger`
2. **Onboard Raspberry Pi 3B+:**
   - Navigasi penuh (SLAM / Nav2 / Person Follower / Teleop): `ros2 launch ~/robot_nav.launch.py`
   - Penghindar rintangan mandiri (tanpa laptop): `ros2 launch ~/robot.launch.py`
3. **Stasiun Kendali Laptop (Wi-Fi 5 GHz, `ROS_DOMAIN_ID` sama):**
   - Terminal 1 (dekompresi LiDAR): `python3 laptop/scan_unpack.py`
   - Terminal 2 (SLAM, Nav2 & RViz2): `ros2 launch laptop/nav.launch.py`
   - Terminal 3 (opsional kendali manual): `ros2 launch laptop/manual.launch.py`

---

## 📊 Hasil Pemetaan & Kinerja Pengujian

<p align="center">
  <img src="docs/images/peta_slam_ruang1.png" alt="Hasil Peta SLAM Ruang 1" width="65%">
</p>

| Parameter Uji | Hasil Terukur | Keterangan |
| :--- | :--- | :--- |
| **Kecepatan Linear (PWM 130–250)** | `0,091 – 0,194 m/s` | Regresi linear $R^2 = 0,991$, simpangan lateral $\le 0,10\text{ cm}$ |
| **Akurasi Jarak RPLiDAR A2M12** | Galat skala `0,509%` | Pembacaan valid `100%` (0,5–3,0 m), SD `0,41–1,29 mm` |
| **Jangkauan Kendali Wi-Fi (5 GHz)** | Hingga `30,0 m` lancar | Latensi RTT rata-rata `7,11 ms` (lebih stabil dibanding 2,4 GHz) |
| **Akurasi Dimensi Peta SLAM** | MAE `0,041 m` | Galat dimensi ruangan `< 1 piksel` (resolusi peta `0,05 m`) |
| **Jarak Berhenti Penghindar Rintangan** | `18,43 ± 0,25 cm` | Target teoretis `18,55 cm` (`0%` tabrakan dari 10 percobaan) |
| **Ketercapaian Titik Tujuan Nav2** | `100%` (15/15 uji) | Berhasil pada jarak `1 m`, `2 m`, dan `3 m` dalam toleransi `0,20 m` |

---

## 🏛️ Afiliasi & Proyek

* **Laboratorium:** Cyber Physical System (CPS) Lab, Teknik Fisika ITERA
* **Keterangan:** Proyek Akhir Mata Kuliah Capstone Design (TF25-40001) — Program Studi Teknik Fisika, Institut Teknologi Sumatera, 2026.

---

## 🏛️ Afiliasi & Proyek

* **Laboratorium:** Cyber Physical System (CPS) Lab, Teknik Fisika ITERA
* **Keterangan:** Proyek Akhir Mata Kuliah Capstone Design (TF25-40001) — Program Studi Teknik Fisika, Institut Teknologi Sumatera, 2026.

---

## 🏛️ Afiliasi & Proyek

* **Laboratorium:** Cyber Physical System (CPS) Lab, Teknik Fisika ITERA
* **Keterangan:** Proyek Akhir Mata Kuliah Capstone Design (TF25-40001) — Program Studi Teknik Fisika, Institut Teknologi Sumatera, 2026.
