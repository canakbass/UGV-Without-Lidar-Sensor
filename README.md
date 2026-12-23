# 🚜 Autonomous UGV — Zero-LiDAR Autonomy Stack & Digital Twin
### TEKNOFEST 2026 İnsansız Kara Aracı (İKA) Otonomi ve Dijital İkiz Sistemi

[![ROS 2](https://img.shields.io/badge/ROS_2-Humble%20%7C%20Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white)](https://docs.ros.org/)
[![Unity 3D](https://img.shields.io/badge/Unity-2022.3-000000?style=for-the-badge&logo=unity&logoColor=white)](https://unity.com/)
[![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?style=for-the-badge&logo=python&logoColor=white)](https://www.python.org/)
[![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?style=for-the-badge&logo=c%2B%2B&logoColor=white)](https://isocpp.org/)
[![ESP32](https://img.shields.io/badge/ESP32-PlatformIO-E7352C?style=for-the-badge&logo=espressif&logoColor=white)](https://platformio.org/)
[![React](https://img.shields.io/badge/Dashboard-React%20%2B%20Vite-61DAFB?style=for-the-badge&logo=react&logoColor=black)](https://vitejs.dev/)
[![License](https://img.shields.io/badge/License-MIT-green.svg?style=for-the-badge)](LICENSE)

---

<p align="center">
  <img src="docs/assets/simulation_demo.gif" alt="Autonomous UGV Simulation Demo" width="100%" style="border-radius: 8px;" />
  <br>
  <em><b>Canlı Otonomi Simülasyonu:</b> Unity 3D Dijital İkiz Parkuru, Kamera Algılama ve Web Telemetri Arayüzü. Kayıt Mart 2026 geliştirme sürümündendir; görüntüdeki YOLO ve taret panelleri bu depodaki panelde yoktur.</em>
</p>

---

## 📖 Proje Hakkında (Project Overview)

Bu proje, **TEKNOFEST 2026 İnsansız Kara Aracı (İKA)** yarışması için geliştirilmiş, maliyetli LiDAR sensörlerine ihtiyaç duymadan (**Zero-LiDAR**) çalışan, **Bilgisayarlı Görü (Computer Vision)** ile **ultrasonik/IMU verisine** dayalı bir otonom kara aracı yazılımıdır. Unity simülasyonu üzerinde geliştirilmiştir; gerçek araç bağlantısı tamamlanmamıştır (bkz. [Durum ve Sınırlar](#durum-ve-sınırlar)).

Sistem; bir **Unity 3D Dijital İkiz Simülasyonu**, modüler **ROS 2 Otonomi Yığını**, **ESP32 motor sürücü kodu** ve bir **Web Telemetri Paneli (Ground Control Station)** bileşenlerini tek bir çatı altında birleştirir.

---

## 🌟 Öne Çıkan Özellikler (Key Highlights)

- 👁️ **LiDAR'sız Bilgisayarlı Görü:**
  - Kırmızı maske + Hough Circle ile etap ve STOP tabelası, iç içe daire kontrolü ile HEDEF işareti arama. Rakamın kendisi okunmaz; "numara tabelası" görüldüğünde sıradaki etaba geçilir.
  - HSV renk uzayında turuncu koni ve beyaz kayar duvar segmentasyonu.
- 🎮 **Unity 3D Dijital İkiz (Digital Twin):**
  - TEKNOFEST İKA parkurunun etaplarını temsil eden 3D modeller (dik eğim, su geçişi, yan eğim, engebeli zemin, çakıllı yol).
  - WheelCollider tabanlı 4 tekerlekli araç, skid-steer dönüş tork desteği (`RoverController.cs`).
  - Unity <-> ROS 2 çift yönlü köprü (`rosbridge` WebSocket ve `RosBridgeClient.cs`).
- 🧠 **10 Etaplı Durum Makinesi (State Machine):**
  - Etap geçişlerini tabela, STOP ve HEDEF algılamalarına göre yöneten karar düğümü.
- ⚡ **Gömülü Sistem (Embedded):**
  - ESP32 için motor PWM, enkoder kesmesi ve UART paket protokolü taslağı.
- 📏 **Ultrasonik Koridor Ortalama:**
  - 3 ön + 4 köşe olmak üzere 7 sanal ultrasonik sensör; ön sol/sağ mesafe farkıyla PD ortalama ve yakın engelden kaçınma.
- 📊 **Web Yer Kontrol İstasyonu (GCS Web HUD):**
  - React + Vite + Tailwind ile robot durumu, hız, IMU açıları, kamera akışı ve ultrasonik mesafeler; klavyeyle manuel sürüş.

---

## 📐 Sistem ve Veri Akışı Mimarisi (Architecture)

```mermaid
flowchart TB
    subgraph SIMULATION ["Unity 3D Simulation (Digital Twin)"]
        UnityCamera["RGB Camera Streamer"]
        UnitySensors["IMU + 7x Ultrasonic + Encoders"]
        UnityRover["Physics & Skid-Steer Vehicle Model"]
    end

    subgraph ROS2_STACK ["ROS 2 Autonomy Stack (ros2_ws)"]
        subgraph PERCEPTION ["Perception"]
            VisionNode["ika_vision: Sign Detector"]
            ObstacleNode["ika_vision: Cone & Wall Detector"]
            SensorFusion["ika_sensors: Fusion Node (yer tutucu)"]
        end

        subgraph DECISION ["Decision & State Engine"]
            StateMachine["ika_decision: 10-Stage State Machine"]
        end

        subgraph CONTROL ["Motion Control"]
            Controller["ika_control: Stage Controller (PD + Obstacle Avoidance)"]
        end

        subgraph BRIDGES ["Communication Bridges"]
            RosBridge["rosbridge_server (WebSocket :9090)"]
            SerialBridge["ika_bridge: Mock Physics (UART yazılmadı)"]
        end
    end

    subgraph HARDWARE ["Embedded Hardware (Physical Rover)"]
        ESP32["ESP32 Motor Controller"]
        Sensors_HW["Physical IMU, Sonars & Motors"]
    end

    subgraph OPERATOR ["Ground Control Station (GCS)"]
        WebDashboard["React + Vite Telemetry HUD"]
    end

    UnityCamera -->|"/camera/image_base64"| RosBridge
    UnitySensors -->|"/sensors/ultrasonic, /unity/telemetry"| RosBridge
    RosBridge --> VisionNode
    RosBridge --> ObstacleNode
    RosBridge --> StateMachine
    RosBridge --> Controller

    VisionNode -->|"/vision/sign"| StateMachine
    ObstacleNode -->|"/vision/cone_steer, /vision/wall_steer"| Controller
    StateMachine -->|"/robot_state"| Controller
    Controller -->|"/cmd_vel"| RosBridge --> UnityRover
    RosBridge <-->|"WebSocket"| WebDashboard

    Controller -.->|"planlanan"| SerialBridge
    SerialBridge -.->|"UART, planlanan"| ESP32
    ESP32 <-.-> Sensors_HW
```

<details>
<summary><b>🧠 10 Etaplı Otonom Karar Verme Akış Şeması (Genişletmek için tıklayın)</b></summary>
<br>

```mermaid
flowchart LR
    subgraph S1_5 ["Faz 1: Giriş ve Parkur Engelleri"]
        direction LR
        S1["1. BASLA<br>PD Koridor Ortalama"] --> S2["2. TASLI YOL<br>Düşük Hız, PD Ortalama"]
        S2 --> S3["3. YAN EGIM<br>IMU Roll Sağa Yaslan"]
        S3 --> S4["4. DIK ENGEL<br>Ön Mesafeyle Kaçınma"]
        S4 --> S5["5. KONILER<br>HSV Turuncu Slalom"]
    end

    subgraph S6_10 ["Faz 2: Dinamik Engeller ve Rampa Etabı"]
        direction LR
        S6["6. KAYAR ENGEL<br>Duvarın Ters Yönüne Dön"] --> S7["7. ENGEBELI<br>Düşük Hız, PD Ortalama"]
        S7 --> S8["8. DIK TIRMANMA<br>STOP Görünce Dur"]
        S8 --> S9["9. PLATFORM<br>Dur, Hedefi Algıla"]
        S9 --> S10["10. DIK INIS<br>STOP Görünce Dur, 5 sn Sonra Bitir"]
    end

    S5 ==>|Geçiş| S6

    classDef stage fill:#1f2937,stroke:#3b82f6,stroke-width:1.5px,color:#fff;
    class S1,S2,S3,S4,S5,S6,S7,S8,S9,S10 stage;
```

</details>

---

## 🏆 TEKNOFEST 2026 Parkur Etapları ve Otonomi Stratejisi

Aşağıdaki tablo `state_machine_node.py`, `controller_node.py` ve `ika_vision` düğümlerindeki mevcut davranışı anlatır. Hızlar -1 ile 1 arasındaki komut değeridir.

| # | Etap Adı | Geçişi Tetikleyen | Kontrol |
|---|---|---|---|
| **1** | **Başlangıç & Düz Yol** | Panelden "AUTO" komutu | Hız 0.40, ön sol/sağ ultrasonik farkıyla PD ortalama |
| **2** | **Taşlı / Çakıllı Yol** | Numara tabelası | Hız 0.35, PD ortalama |
| **3** | **Yan Eğim Parkuru** | Numara tabelası | Hız 0.25, PD + sabit sağa yaslanma + IMU roll düzeltmesi (3° üstünde) |
| **4** | **Dik Engel** | Numara tabelası | Hız 0.25; ön mesafe 0.7 m altında yavaşlayıp açık tarafa dönme |
| **5** | **Trafik Konileri** | Numara tabelası | Hız 0.20; turuncu alanın yoğun olduğu tarafın tersine dönme |
| **6** | **Kayar Engel** | Numara tabelası | Hız 0.25; beyaz duvarın konumuna ve kareler arası kaymasına göre ters yöne dönme |
| **7** | **Engebeli Arazi** | Numara tabelası | Hız 0.30, PD ortalama |
| **8** | **Dik Eğim Çıkış** | Numara tabelası | Hız 0.25; STOP tabelasında tam duruş |
| **9** | **Platform & Hedef Atış** | Duruştayken numara tabelası | Tam duruş, hedef algılama; lazer hizalama yazılmadı |
| **10** | **Dik İniş & Bitiş** | Numara tabelası | Hız 0.20; STOP tabelasında duruş, 5 sn sonra görev biter |

---

## 📂 Dizin Yapısı (Project Structure)

```text
UGV-Without-Lidar-Sensor/
├── ros2_ws/                         # ROS 2 Otonomi Yığını (Colcon Workspace)
│   └── src/
│       └── ika_robot/
│           ├── ika_decision/        # 10 Etaplı Parkur Durum Makinesi (State Machine)
│           ├── ika_vision/          # Görüntü İşleme, Tabela ve Engel Algılama
│           ├── ika_control/         # Etap Bazlı Hız ve Yönelim Kontrolü
│           ├── ika_sensors/         # IMU + Enkoder + Ultrasonik Sensör Füzyonu (yer tutucu)
│           ├── ika_bridge/          # Sahte Fizik (mock) ve Seri Köprü Taslağı
│           ├── ika_interfaces/      # Özel ROS 2 Arayüz Tanımları (SignDetection.msg)
│           ├── ika_bringup/         # Başlatma Dosyaları (system.launch.py)
│           └── ika_web_bridge/      # Yer Tutucu (panel doğrudan rosbridge kullanır)
│
├── simulation/                      # Unity 3D Dijital İkiz Simülasyonu
│   ├── Assets/
│   │   ├── Parts3d/                 # Tabela, Koni ve Bariyer Modelleri
│   │   ├── Deneme/                  # Parkur 3D Modelleri (OBJ, STL, MTL)
│   │   ├── Scenes/                  # harita.unity (ana sahne), SampleScene.unity (eski), parkur.unity (boş)
│   │   ├── Scripts/                 # RoverController, RosBridgeClient, Sensör C# Scriptleri
│   │   ├── Prefab/                  # Lazer Noktası Prefabı
│   │   └── Materials/               # Kaplama ve Fizik Materyalleri
│   ├── Packages/
│   └── ProjectSettings/
│
├── firmware/                        # Gömülü Sistem Kodları
│   ├── esp32/                       # ESP32 Motor Sürücü & Telemetri Firmware (C++/PlatformIO)
│   └── stm32_legacy/                # STM32 HAL C Sürücüleri (İlk Donanım Prototipi)
│
├── dashboard/                       # Yer Kontrol İstasyonu (GCS)
│   ├── src/                         # React + Vite + Tailwind Canlı Telemetri HUD
│   ├── package.json
│   └── vite.config.js
│
├── docs/                            # Sistem Mimarisi ve Görseller
│   └── assets/                      # Canlı Simülasyon Animasyonu & HUD Ekran Görüntüleri
│
├── legacy/                          # İlk Prototip Arşivi
│   └── early_cv_prototype/          # İlk saf OpenCV ve Python test scriptleri
│
├── scripts/                         # Otomasyon ve Kurulum Araçları
│   ├── setup_wsl.sh                 # WSL/Ubuntu ortam kurulum betiği
│   ├── setup_ros_tcp.sh             # İsteğe bağlı ROS-TCP-Endpoint kurulumu
│   └── install_deps.sh              # rosbridge kurar ve sistemi başlatır
│
├── .gitignore                       # Unity, ROS 2, Python, Node, C++ için kapsamlı kurallar
├── .gitattributes                   # Unity modelleri (.stl, .obj, .fbx) için Git LFS kuralları
└── README.md
```

---

## 🚀 Hızlı Başlangıç (Quick Start Guide)

### 1. Ön Gereksinimler
- **Ubuntu 22.04 (ROS 2 Humble)** veya **Ubuntu 24.04 (ROS 2 Jazzy)** (WSL2 desteklenir)
- **ROS 2 apt deposu tanımlı olmalı** ([kurulum belgesi](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html))
- **Unity Hub & Unity Editor** (proje 2022.3.33f1 ile kaydedildi)
- **Node.js** (v18+) & **npm**
- **Git LFS** (`git lfs install`)

### 2. Depoyu Klonlama (Git LFS ile)
```bash
git clone https://github.com/canakbass/UGV-Without-Lidar-Sensor.git
cd UGV-Without-Lidar-Sensor
git lfs pull
```

### 3. ROS 2 Otonomi Yığınını Derleme & Başlatma
```bash
# ROS 2, rosbridge ve OpenCV kurulumu + ros2_ws derlemesi
bash scripts/setup_wsl.sh

# Tüm otonomi sistemini başlatma (rosbridge dahil, ws://localhost:9090)
source ros2_ws/install/setup.bash
ros2 launch ika_bringup system.launch.py
```

### 4. Unity Simülasyonunu Açma
1. Unity Hub'ı açın.
2. `Add project from disk` seçeneği ile bu depodaki `simulation/` klasörünü seçin.
3. `Assets/Scenes/harita.unity` sahnesini açıp **Play** butonuna basın.
4. Önce ROS 2 tarafı çalışıyor olmalıdır; Unity, sahne başlarken `ws://localhost:9090` adresine bir kez bağlanır.

### 5. Web Telemetri Dashboard'ını Başlatma
```bash
cd dashboard
npm install
npm run dev
```
Tarayıcınızda `http://localhost:3000` adresine giderek aracı anlık olarak izleyebilir ve telemetri verilerini görüntüleyebilirsiniz.

## 🖥️ Yer Kontrol İstasyonu (GCS Web HUD)

<p align="center">
  <img src="docs/assets/system_hud_preview.png" alt="ROS 2 & Web GCS Dashboard Preview" width="100%" style="border-radius: 8px;" />
  <br>
  <em><b>Yer Kontrol İstasyonu (GCS):</b> ROS 2 düğümleri, rosbridge ve telemetri paneli (Mart 2026 geliştirme sürümü)</em>
</p>

---

## Durum ve Sınırlar

- Sistem Unity simülasyonu için yazıldı. ESP32 kodu ile ROS 2 arasındaki UART bağlantısı yazılmadı; firmware IMU ve ultrasonik okumaz.
- `ika_sensors`, `ika_web_bridge` ve `acceleration` düğümleri yer tutucudur. Panelin "Acceleration" ve "Custom Stage" modları bu yüzden aracı hareket ettirmez.
- 9. etapta lazer hizalama ve atış mantığı yoktur. Araç 8. etaptaki duruştan sonra ancak bir sonraki tabelayı görürse devam eder.
- Tabela algılama görüntü boyutuna duyarlıdır; bazı boyutlarda tabelayı kaçırabilir ve "10" tabelasını STOP ile karıştırabilir.
- Panel `/vision/processed_frame_base64` ve `/vision/stage_trigger_frame_base64` konularını dinler, ancak mevcut algılama düğümü bunları yayınlamaz.
- `ika_control/navigation` eski ortalama düğümüdür; `controller` ile aynı anda `/cmd_vel` yayınladığı için başlatma dosyasına alınmadı.

---

## 👤 Geliştirici (Author)

- **Can Akbaş** — [GitHub (@canakbass)](https://github.com/canakbass) — [İletişim](mailto:canakbasforspecial@gmail.com)

---

## 📜 Lisans (License)

Bu proje [MIT Lisansı](LICENSE) altında korunmaktadır. Eğitim, araştırma ve TEKNOFEST yarışma çalışmaları için serbestçe kullanılabilir.
