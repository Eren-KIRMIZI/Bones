# BONES — Otonom İHA Simülasyonu

![Bones İHA](docs/hero_drone.png)

**ROS 2 Lyrical**, **Gazebo Sim 10 (Jetty)**, **C++17 (`rclcpp`)**, **Native `gz.transport`**, **EKF (`GPS-Denied` destekli)** ve yerel **HD Türkçe PySide6 Masaüstü Kontrol Paneli** üzerine kurulu otonom İHA simülasyonu.

Bu README, repoyu GitHub üzerinden inceleyen herkesin simülasyonu çalıştırmış gibi **tüm modülleri, 3B sahneleri, ışıklandırma önayarlarını, sensörleri, masaüstü panellerini ve sinematik VFX akışını** tek seferde baştan sona görebilmesi için hazırlanmıştır.

---

## Sinematik Tanıtım Videosu (LinkedIn / Demo)

Tüm modüllerin, canlı uçuşun, ışık geçişlerinin, `patrol_rover` dinamik engelinin, OpenCV algılamanın, 6 masaüstü panelinin ve bağımsız sinematik VFX oynatıcısının yer aldığı `1280×720` video:

- **[Tanıtım Videosunu İndir / İzle (`docs/bones_showcase.mp4`)](docs/bones_showcase.mp4)**

Canlı uçuş ve görsel takip (IBVS) GIF özeti:

![Bones Canlı Uçuş ve Görsel Takip Demosu](docs/bones_demo.gif)

---

## 1 · Bones (`BN-01`) İHA Modeli ve Donanım

Üst kapaktaki **Bones (`BN-01`)** quadcopter modeli `tools/gen_bones.py` ile tamamen prosedürel üretilmiştir ve Gazebo Sim 10 (OGRE 1) üzerinde gerçek kütle, atalet, motor hızlanması ve çarpışma fiziğiyle uçar:

- **Gövde & İtki:** Dört korumalı motor yuvası, yan soğutma menfezleri, karbon dokulu kollar, iniş kızakları, çift anten ve üst GPS modülü.
- **Kameralar (`lazy: true`):** Burun FPV kamerası (**`15 FPS`**, `/bones/front_camera/image`) ve `-30°..+60°` eğilebilen hareketli alt gimbal kamerası (**`12 FPS`**, `/bones/gimbal_pitch/cmd`).
- **Sensör Paketi:** 360° `gpu_lidar` (`/bones/scan`, 72 ışın), Gaussian gürültülü IMU (`50 Hz`), NavSat GPS (`10 Hz`), barometre ve pusula.
- **Fizik & Enerji:** 22 Ah batarya akım/voltaj modeli, `WindEffects` dinamik rüzgar (sabit esinti + 14 s sağanak) ve **`%20` bataryada otomatik `EVE DÖN` (RTH)**.

---

## 2 · Birleşik 3B Dünya — Kale Vadisi

`tools/gen_base.py` ile üretilen **Kale Vadisi** (`assets/worlds/bones_base.sdf`), düz kale avlusunu 360° vadi dağları, güney nehri, taş köprü ve çam ağaçlarıyla tek bir sahnede birleştirir.

### Gündüz (Day)

![Kale Vadisi Gündüz Genel Görünüm](docs/stage_world_overview.png)

### Alacakaranlık (Dusk) — Native `gz.transport` Işık Geçişi

Arayüzden tek tıkla `subprocess` olmadan doğrudan **`gz-transport15` / `gz-msgs12`** servisiyle tüm dünya ışıkları anlık değiştirilir:

![Kale Vadisi Alacakaranlık Işıklandırma](docs/stage_world_dusk.png)

### Gece (Night) — Düşük Işık Devriye Atmosferi

![Kale Vadisi Gece Işıklandırma](docs/stage_world_night.png)

### Üstten Hava Haritası (`assets/ui/citadel_map.png`)

Masaüstü panelindeki etkileşimli rota çizimi ve **A\*** engel kaçınma önizlemesi doğrudan bu üstten Gazebo render'ı üzerinde çalışır:

![Kale Vadisi Üstten Hava Haritası](assets/ui/citadel_map.png)

---

## 3 · Dinamik Hareketli Engel (`patrol_rover`)

`bones_base.sdf` içine eklenen **`patrol_rover`**, Gazebo Sim 10'un `TrajectoryFollower` eklentisiyle avlu güney koridorunda (`PAD-01` ve `PAD-02`'den güvenli uzaklıkta) sürekli devriye gezer ve **360° `gpu_lidar`** tarafından gerçek zamanlı algılanır:

![Dinamik Hareketli Engel patrol_rover](docs/stage_patrol_rover.png)

---

## 4 · MultiCam Taktik Devriye Figürleri

Avlu çevresine yerleştirilen **4 adet silahsız gözlem hedefi** (`soldier_01..04`), `tools/gen_soldier.py` ile prosedürel olarak üretilmiş `<static>true</static>` modellerdir (`8` mesh, `5812` üçgen):

![MultiCam Taktik Devriye Figürü Yakın Çekim](docs/stage_tactical_soldier.png)

- `1024×1024` prosedürel **MultiCam kamuflaj** kumaş dokusu (gövde ve FAST kask).
- **Coyote hücum yeleği**, kabartmalı **3B MOLLE şeritleri**, 3 ön cep, üst admin paneli, omuz askıları, bel kemeri ve yan cepler.
- Taktik gözlük, kulaklık ve boom mikrofon, NVG yuvası, telsiz anteni, siyah eldiven, bilek GPS'i, dizlikler ve askeri botlar.

---

## 5 · Bağımsız Sinematik VFX & `Target_Marker` Sahnesi

Uçuş fiziğinden ve kontrolcüden tamamen bağımsız çalışan [vfx_player.py](src/bones_sim/bones_sim/vfx_player.py) ve [waypoint_arrival.py](src/bones_sim/bones_sim/waypoint_arrival.py) modülleri, sahnedeki **`Target_Marker`** koordinatında zaman çizelgesine bağlı görsel/işitsel efekt oynatır:

![Sinematik VFX ve Target_Marker Gösterimi](docs/stage_vfx_showcase.png)

- **16 parçalı içi boş genişleyen şok dalgası halkası** (`r = 1.15 → 2.35 → 3.85 m`, içerideki alevi kapatmaz).
- **`fx_point` dinamik nokta ışığı** + çevresel `hero_key` ışık değişimi (temizlikte otomatik eski haline döner).
- **Çok katmanlı ateş, kıvılcım ve yükselen koyu gri duman** kümeleri (OGRE 1 uyumlu).
- **Kamera sarsıntısı + sentezlenmiş `.wav` ses efekti** (`pw-play` / `aplay`).
- **Yaklaşma nabzı (`12 / 6 / 3 m` veya `250 m`'ye kadar ayarlanabilir)** ve **`Senaryo Oynat (2 Olay)`**.
- **Otomatik temizlik (`active_entities=0`)** ve **`~/.local/share/bones/vfx_events.jsonl`** telemetri/FPS kaydı.

---

## 6 · Masaüstü Kontrol Paneli (Tüm 6 Sekme)

Tamamen Türkçe, yerel **PySide6** masaüstü uygulaması `gui_theme.py`, `gui_widgets.py`, `gui_ros.py` ve `desktop_gui.py` olmak üzere 4 modüle ayrılmıştır.

### 6.1 · Ana Kontrol

Kaydırılabilir (`QScrollArea`) düzen: uçuş komutları (`ARM`, `DISARM`, `KALKIŞ`, `İNİŞ`, `EVE DÖN`, `DURAKLAT`, `DEVAM ET`, `ACİL DUR`), `OTOMATİK MOD`, basılı tutulabilen/klavye `W/A/S/D · Q/E · Space/Shift` kontrolleri, görsel işaretleme ve anlık telemetri kartları:

![Ana Kontrol Paneli](docs/gui_main.png)

### 6.2 · Rotalar ve Otomatik Mod

Etkileşimli hava haritası üzerinde sol tıkla nokta ekleme, **sürükle-bırak** düzenleme, sağ tıkla silme; **A\*** duvar/bina dolaşma önizlemesi, çoklu tur (`0 = ∞`) ve kalıcı rota kaydı (`~/.local/share/bones/routes.json`):

![Rotalar ve Otomatik Mod Paneli](docs/gui_routes.png)

### 6.3 · Kamera ve Sensörler (`15 FPS` + OpenCV `~5 Hz` Ayrık Akış)

Canlı FPV / Gimbal görüntüsü (`lazy: true` abonelik), `-30°..+60°` hareketli gimbal eğim kaydırıcısı, tek tuşla **`Oto-Kadraj`**, **`OBS-01 Takip Et` (IBVS)**, fotoğraf kaydı ve IMU / GPS / barometre / pusula / **360° Lidar** telemetrisi:

![Kamera ve Sensörler Paneli](docs/gui_fpv_sensors.png)

### 6.4 · Canlı Hedef Algılama (`DÜŞMAN` & `OBS-01`)

OpenCV çoklu algılayıcı (`vision.py`), taktik devriye figürlerini kırmızı çerçeveyle (**`DÜŞMAN ALGILANDI · %XX`**), **`OBS-01`** panosunu ise yeşil çerçeveyle çakışmadan işaretler; minimapte 4 konum kırmızı elmas olarak görünür:

![Taktik Hedef Algılama ve Kırmızı Kutu Uyarısı](docs/gui_enemy_detection.png)

### 6.5 · Grafikler ve Görev Geçmişi

Canlı **İrtifa (AGL)**, **Yer Hızı**, **Batarya (%)** ve **Ortalama Motor RPM** grafikleri; kalıcı görev geçmişi ve tek tuşla **CSV / JSON / HTML Rapor** dışa aktarma (`~/.local/share/bones/reports/`):

![Canlı Telemetri Grafikleri ve Görev Geçmişi](docs/gui_charts_history.png)

### 6.6 · VFX, `Target_Marker`, `Ortam Işığı` ve Canlı EKF

Bağımsız **Demo VFX Oynat**, **Tekrar Oynat**, **VFX Temizle**, **Senaryo Oynat (2 Olay)**, **`Ortam Işığı`** (`Gündüz` / `Alacakaranlık` / `Gece`), **`GPS-Denied Testi`** düğmesi, canlı **EKF** belirsizlik (`σ`) göstergesi ve **`Target_Marker` → `Hedefe Git` → `Sıfırla (Reset)`** durum makinesi:

![VFX ve Target_Marker Paneli](docs/gui_vfx_target.png)

### 6.7 · Sistem Kayıtları

C++17 güvenlik monitörü, EKF geçişleri, dinamik Lidar engel tespitleri, VFX olayları ve uçuş uyarılarını zaman damgalı gösteren Türkçe günlük:

![Sistem Kayıtları Paneli](docs/gui_logs.png)

---

## 7 · Mühendislik Mimarisi ve Alt Modüller

```mermaid
flowchart LR
  GZ["Gazebo Sim 10 (OGRE 1)\nBones · Kale Vadisi · patrol_rover\n360° Lidar · WindEffects · Gimbal"] <-->|"ros_gz_bridge + native gz.transport"| FC["flight_controller (Python)\n20 Hz PID · Lidar Kaçınma\nCanlı 9-Durum EKF · Failsafe"]
  GZ <--> CPP["bones_cpp / safety_monitor (C++17)\n10 Hz Titreşim RMS · Geofence · Lidar"]
  FC <--> MM["mission_manager\nA* Rota Planlayıcı · Çoklu Tur"]
  FC <--> TF["tf_broadcaster\nworld → odom → base_link → sensörler"]
  FC <--> GUI["PySide6 Modüler Panel (TR)\ngui_theme · gui_widgets · gui_ros\nVFX Player · Target_Marker SM"]
  MM <--> GUI
```

### Öne Çıkan Modüller

- **Canlı EKF (`state_estimator.py` + `flight_controller.py`):** 9 boyutlu (`p, v, b_a`) Joseph-formlu Kalman filtresi; IMU, GPS, barometre ve **`GPS-Denied`** modunda optik akış füzyonu + `Mahalanobis` aykırı değer reddi.
- **C++17 `rclcpp` Güvenlik Monitörü (`src/bones_cpp/src/safety_monitor.cpp`):** `/bones/odometry`, `/bones/imu`, `/bones/scan` dinleyip 10 Hz hızda `/bones/cpp_safety_monitor` konusuna titreşim RMS, hız, geofence ve engel uyarısı yayınlar.
- **Native `gz.transport` (`gz_native.py`):** Subprocess açmadan doğrudan `gz-transport15` / `gz-msgs12` servisleriyle varlık spawn/remove ve canlı ışıklandırma değişimi.
- **`tf2` Dönüşüm Yayıncısı (`tf_broadcaster.py`):** `world → odom → base_link → lidar_link / front_camera_link / gimbal_link`.
- **A\* Rota Planlayıcı (`path_planner.py`):** Engel haritası üzerinde 8-komşulu A\* ve `string-pulling` yumuşatma.
- **Modüler Bilgisayarlı Görü (`vision.py`):** `OBS-01`, `PAD-H`, `MARK` ve MultiCam taktik hedef tespiti (ekran hızından ayrık `~5 Hz` çalışma).
- **MCAP Kayıt & Gözlemlenebilirlik:** `scripts/record_bag.sh` (Foxglove / PlotJuggler uyumlu `.mcap` bag), `config/foxglove_layout.json`, `config/plotjuggler_layout.xml`.
- **Docker & CI:** `Dockerfile`, `docker-compose.yml` ve `.github/workflows/ci.yml` (`py_compile`, `bash -n`, `pytest-cov` ile tüm `tests/` paketi).

---

## 8 · Hızlı Başlangıç ve Testler

### Simülasyonu Başlatma

```bash
# Tam mod: Gazebo Sim 10 (OGRE 1 + xcb) + ROS 2 + C++17 safety_monitor + HD Türkçe Panel
./scripts/start.sh

# Headless Gazebo + Masaüstü Paneli (düşük kaynaklı VM için)
./scripts/start.sh --headless

# Canlı MCAP bag kaydı (ayrı terminalde, Foxglove / PlotJuggler için)
./scripts/record_bag.sh

# Docker (headless simülasyon + Foxglove Bridge port 8765)
docker compose up --build
```

### Derleme ve Doğrulama

```bash
# ROS 2 paketlerini derle (Python + C++17 rclcpp)
colcon build --symlink-install --packages-select bones_cpp bones_sim

# Tüm birim testler (A*, OpenCV, mühimmat, VFX, varış, EKF & GPS-denied)
pytest -v tests/

# Uçtan uca canlı Gazebo + Lidar + Rüzgar + Çoklu Tur + Düşük Batarya testi
python3 scripts/test_integration.py --live
```

### Prosedürel Varlıkları Yeniden Üretme

```bash
python3 tools/gen_bones.py    # Bones İHA mesh ve SDF (gimbal + Lidar + 15 FPS kamera)
python3 tools/gen_soldier.py  # Silahsız MultiCam taktik devriye figürü (8 mesh)
python3 tools/gen_base.py     # Kale Vadisi dünyası (WindEffects + patrol_rover)
SDF_PATH=$PWD/assets/models gz sdf --check assets/worlds/bones_base.sdf
```

---

## 9 · Dizin Yapısı

```text
Bones/
├── .github/workflows/ci.yml          # GitHub Actions (py_compile, bash -n, pytest-cov)
├── Dockerfile & docker-compose.yml   # Tekrarlanabilir container + Foxglove Bridge
├── assets/
│   ├── models/Bones/                 # İHA mesh, SDF, motor, Lidar, hareketli gimbal
│   ├── models/ArmoredSoldier/        # Silahsız MultiCam taktik devriye figürü
│   ├── models/BaseEnvironment/       # Kale Vadisi ortam mesh ve çarpışmaları
│   ├── textures/                     # Prosedürel PBR ve kamuflaj kaplamaları
│   ├── ui/                           # Gerçek Gazebo drone portresi ve üstten harita
│   └── worlds/bones_base.sdf         # Ana Gazebo Sim 10 dünyası (WindEffects + patrol_rover)
├── config/                           # Gazebo GUI, RViz2, Foxglove & PlotJuggler profilleri
├── docs/                             # Tüm ekran görüntüleri, demo GIF ve showcase MP4
├── scripts/
│   ├── start.sh                      # Tek komut başlatıcı
│   ├── record_bag.sh                 # MCAP bag kaydedici
│   └── test_integration.py           # Canlı Gazebo entegrasyon testi
├── src/
│   ├── bones_cpp/                    # C++17 rclcpp safety_monitor paketi
│   └── bones_sim/                    # ROS 2 Python paketi (FC, EKF, VFX, modular GUI)
├── tests/                            # pytest birim test paketi (15 test)
└── tools/                            # Prosedürel 3D model ve doku üreticileri
```
