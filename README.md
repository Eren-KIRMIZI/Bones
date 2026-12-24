# BONES — Otonom İHA Simülasyonu

![Bones İHA](docs/hero_drone.png)

**ROS 2 Lyrical**, **Gazebo Sim 10 (Jetty)** ve yerel **HD Türkçe PySide6 Masaüstü Kontrol Paneli** üzerine kurulu otonom gözlem, A* rota planlama, bilgisayarlı görü ve sensör simülasyonu.

---

## Canlı Uçuş Demosu

Gazebo içinde gerçek fizik, dinamik rüzgar telafisi, canlı FPV kamera ve `OBS-01` görsel takip (visual servoing) uçuşundan kısa bir kayıt:

![Bones Canlı Uçuş ve Görsel Takip Demosu](docs/bones_demo.gif)

---

## Aşama 1 · Bones İHA Modeli ve Sensör Donanımı

Üstteki görselde görülen **Bones (`BN-01`)** quadcopter modeli `tools/gen_bones.py` ile tamamen prosedürel olarak üretilmiştir ve Gazebo Sim 10 (OGRE 1) üzerinde gerçek kütle, atalet, motor hızlanması ve çarpışma fiziğiyle uçar:

- **Gövde ve İtki:** Dört korumalı motor yuvası, yan soğutma menfezleri, karbon dokulu kollar, iniş kızakları, çift anten ve üst GPS modülü.
- **Optik Sistemler:** Burun FPV kamerası (`/bones/front_camera/image`) ve `-30°..+60°` eğilebilen hareketli alt gimbal kamerası (`/bones/gimbal_pitch/cmd`).
- **Sensörler:** 360° `gpu_lidar` (`/bones/scan`), IMU, NavSat GPS, barometre ve pusula.
- **Fizik:** Yerçekimi, motor RPM tepkisi, batarya tüketimi (22 Ah model), `WindEffects` dinamik rüzgar (sabit esinti + ani sağanak) ve `%20` bataryada otomatik **EVE DÖN** koruması.

---

## Aşama 2 · Birleşik 3D Dünya — Kale Vadisi

`tools/gen_base.py` ile üretilen **Kale Vadisi** (`assets/worlds/bones_base.sdf`), düz kale avlusunu 360° vadi dağları, güney nehri, taş köprü ve çam ağaçlarıyla tek bir sahnede birleştirir:

![Kale Vadisi 3D Genel Görünüm](docs/stage_world_overview.png)

- Kalkış/iniş platformları (`PAD-01`, `PAD-02`), görev işaretleme diskleri (`MARK-01..04`) ve optik gözlem panosu (`OBS-01`).
- Gerçekçi gündüz ışıklandırması, avlu fenerleri, kule/duvar çarpışma kutuları ve `WindEffects` rüzgar alanı.
- Masaüstü paneldeki hava haritası ve **A\*** rota planlayıcı, bu dünyanın doğrudan üstten alınan yüksek çözünürlüklü render'ını (`assets/ui/citadel_map.png`) kullanır:

![Kale Vadisi Üstten Hava Haritası](assets/ui/citadel_map.png)

---

## Aşama 3 · MultiCam Taktik Devriye Figürleri

Avlu çevresine yerleştirilen **4 adet silahsız taktik gözlem hedefi** (`soldier_01..04`), `tools/gen_soldier.py` ile prosedürel olarak üretilmiş `<static>true</static>` modellerdir (`8` mesh, `5812` üçgen):

![MultiCam Taktik Devriye Figürü Yakın Çekim](docs/stage_tactical_soldier.png)

- `1024×1024` prosedürel **MultiCam kamuflaj** kumaş dokusu (gövde ve FAST kask).
- **Coyote hücum yeleği**, kabartmalı **3B MOLLE şeritleri**, 3 ön cep, üst admin paneli, omuz askıları, bel kemeri ve yan cepler.
- Taktik gözlük, kulaklık ve boom mikrofon, NVG kask yuvası, telsiz anteni, siyah eldiven, bilek GPS'i, dizlikler ve askeri botlar.
- Göğüs ve omuzda düşük profilli kırmızı IFF tanımlama şeritleri (gözlem ve OpenCV doğrulama için).

---

## Aşama 4 · Masaüstü Kontrol Paneli ve A* Rota Planlama

Tüm uçuş, görev ve harita kontrolleri tamamen Türkçe, yerel **PySide6** masaüstü uygulamasında toplanmıştır (`src/bones_sim/bones_sim/desktop_gui.py`):

![Ana Kontrol Paneli ve A* Rota Planlayıcı](docs/gui_main.png)

- **Uçuş Komutları:** `ARM`, `DISARM`, `KALKIŞ`, `İNİŞ`, `EVE DÖN (PAD-01)`, `DURAKLAT`, `DEVAM ET`, `ACİL DUR`.
- **Manuel Kontrol:** Klavye veya ekranda basılı tutulabilen `W/A/S/D`, `Q/E` (yaw), `Space/Shift` (`+Z/-Z`) butonları; `+Z/Space` ile doğrudan kalkış ve otomatik irtifa tutma.
- **Etkileşimli Hava Haritası:** Sol tık ile rota noktası ekleme, **sürükle-bırak** ile düzenleme, sağ tık ile silme; **A\*** algoritması duvar ve binalardan otomatik dolaşan rota çizer (`path_planner.py`).
- **Otomatik Mod ve Kalıcı Rotalar:** **Rotalar ve Oto** sekmesiyle çoklu tur (`0 = ∞`), rota kaydı (`~/.local/share/bones/routes.json`) ve canlı 360° Lidar engel katmanı.

---

## Aşama 5 · Canlı FPV, Hareketli Gimbal, OpenCV ve 360° Lidar

**Kamera ve Sensörler** sekmesi canlı Gazebo görüntü akışını (`lazy` abonelikle düşük VM yüküyle), gimbal kontrolünü ve tüm sensör telemetrisini bir arada sunar:

![Canlı FPV Kamera, OBS-01 Algılama ve Sensörler](docs/gui_fpv_sensors.png)

- **Kamera Kaynakları:** `FPV (Burun Kamerası)`, `Alt Gimbal`, `Genel Görünüm`, `PAD-01 Yakın`.
- **Hareketli Gimbal:** `-30°..+60°` eğim kaydırıcısı ve tek tıkla **`Oto-Kadraj`** kilitleme.
- **OpenCV Çoklu Nesne Algılama (`vision.py`):** `OBS-01`, `PAD-H` ve `MARK` işaretçilerini canlı kare üzerinde kutular, güven yüzdesini yazar.
- **Görsel Takip (`OBS-01 Takip Et`):** IBVS tabanlı otomatik hizalama ve ~3.5 m gözlem mesafesinde bekleme.
- **Anlık Sensör Paneli:** IMU ivme/jiro, GPS koordinatı, barometre basıncı ve yüksekliği, pusula, rüzgar hızı ve **360° Lidar** en yakın engel mesafesi (doğrudan kaçınma vektörüne bağlıdır).

---

## Aşama 6 · Hedef Algılama (`DÜŞMAN`) ve Minimap İşaretçileri

Kamera görüş alanına taktik devriye figürleri girdiğinde OpenCV algılayıcı her figürü kırmızı çerçeve içine alır, sağ üstte uyarı rozeti gösterir ve Türkçe uyarı kaydı üretir:

![Taktik Hedef Algılama ve Kırmızı Kutu Uyarısı](docs/gui_enemy_detection.png)

- Kırmızı kutu (`#ff3535`) ve **`DÜŞMAN ALGILANDI · %XX`** etiketi.
- Üst sağ köşede **`⚠ DÜŞMAN ALGILANDI (N)`** uyarı rozeti (diğer algılama etiketleriyle çakışmayacak şekilde otomatik yerleşim).
- Minimap üzerinde 4 figürün konumu kırmızı elmas (`D-01..D-04`) olarak görünür.

---

## Aşama 7 · Canlı Telemetri Grafikleri, Görev Geçmişi ve Raporlama

**Grafikler ve Geçmiş** sekmesi uçuş sırasındaki performans verilerini anlık çizdirir ve görev sonu dışa aktarım araçlarını içerir:

![Canlı Telemetri Grafikleri ve Görev Geçmişi](docs/gui_charts_history.png)

- **Canlı Grafikler:** İrtifa (AGL), Yer Hızı, Batarya (%) ve Ortalama Motor RPM.
- **Görev Geçmişi:** Görev adı, durum, süre, rota noktası/işaret sayısı ve zaman damgası.
- **Dışa Aktarım ve Rapor:** Tek tuşla **CSV / JSON** çıktısı (`~/.local/share/bones/`), ayrıca SVG irtifa ve rüzgar profilleri, harita uçuş izi, 4 motor RPM dengesi ve son kamera karelerini içeren **HTML görev raporu** (`~/.local/share/bones/reports/`).
- **Uyarılar:** Kritik batarya, yakın engel ve hedef algılamalarında isteğe bağlı sesli uyarı (`Ses` kutusu).

---

## Sistem Mimarisi

```mermaid
flowchart LR
  GZ["Gazebo Sim 10 (OGRE 1)\nBones İHA · Kale Vadisi · 360° Lidar\nWindEffects · IMU · GPS · Hareketli Gimbal"] <-->|"ros_gz_bridge"| FC["flight_controller\nPID · Lidar+Bina Kaçınma\nRüzgar Telafisi · Batarya Failsafe"]
  FC <--> MM["mission_manager\nA* Rota Planlayıcı · Çoklu Tur"]
  FC <--> GUI["PySide6 Masaüstü Paneli (TR)\nHava Haritası · OpenCV · Gimbal\nGrafikler · HTML/CSV/JSON Rapor"]
  MM <--> GUI
```

- **Gazebo Sim 10 (`assets/`, `tools/`):** Prosedürel **Bones** İHA, **Kale Vadisi** dünyası (`bones_base.sdf`), **MultiCam** gözlem figürleri (`ArmoredSoldier`), çarpışmalar, motor fiziği, `WindEffects` rüzgar, 360° `gpu_lidar`, hareketli gimbal ve `lazy` kameralar.
- **ROS 2 Lyrical (`src/bones_sim/`):** `ros_gz_bridge` köprüsü, `flight_controller`, A* `path_planner`, çoklu tur `mission_manager` ve modüler `vision.py`.
- **Masaüstü Paneli (`desktop_gui.py`):** Gerçek Gazebo drone portresi ve üstten haritayla çalışan yerel HD Türkçe arayüz.

---

## Hızlı Başlangıç

```bash
# Varsayılan: Gazebo Sim 10 (OGRE 1 + xcb) + ROS 2 + HD Türkçe Masaüstü Paneli
./scripts/start.sh

# Headless Gazebo + Masaüstü Paneli (düşük kaynaklı VM için)
./scripts/start.sh --headless

# Docker ile tekrarlanabilir çalıştırma ve Foxglove Studio (port 8765)
docker compose up --build
```

### Mühendislik Modülleri (P0/P1/P2)

- **Canlı EKF Durum Kestirici (`src/bones_sim/bones_sim/state_estimator.py` + `flight_controller.py`):** 9 boyutlu (`p, v, b_a`) Joseph-formlu Kalman filtresi; IMU, GPS, barometre ve **`GPS-Denied`** optik akış füzyonu + `Mahalanobis` aykırı değer reddi (`SET_GPS_DENIED` komutu & GUI `GPS-Denied Testi` düğmesi).
- **C++17 `rclcpp` Güvenlik Monitörü (`src/bones_cpp/src/safety_monitor.cpp`):** `/bones/odometry`, `/bones/imu` ve `/bones/scan` dinleyip 10 Hz hızda titreşim RMS, yatay hız, geofence ve Lidar uyarısını `/bones/cpp_safety_monitor` konusuna yayınlar.
- **Native `gz.transport` Adaptörü (`src/bones_sim/bones_sim/gz_native.py`):** `subprocess` kullanmadan doğrudan `gz-transport15` / `gz-msgs12` üzerinden varlık spawn/remove ve ışıklandırma önayarları (`Gündüz`, `Alacakaranlık`, `Gece`).
- **Dinamik Hareketli Engel (`patrol_rover`):** `bones_base.sdf` içinde Gazebo `TrajectoryFollower` eklentisiyle avlu kenarında devriye gezen ve 360° Lidar ile algılanan hareketli engel.
- **Modüler GUI (`desktop_gui.py`, `gui_theme.py`, `gui_widgets.py`, `gui_ros.py`):** Tek dosya ~3200 satırdan ayrılmış okunabilir widget, tema ve ROS 2 köprü modülleri.
- **`tf2` Dönüşüm Yayıncısı (`src/bones_sim/bones_sim/tf_broadcaster.py`):** `world → odom → base_link → lidar_link / front_camera_link / gimbal_link`.
- **MCAP Kayıt & Gözlemlenebilirlik:** `./scripts/record_bag.sh` (Foxglove/PlotJuggler uyumlu MCAP bag), `config/foxglove_layout.json` ve `config/plotjuggler_layout.xml`.
- **Sinematik VFX & Varış Durum Makinesi (`vfx_player.py`, `waypoint_arrival.py`):** Bağımsız zaman çizelgesi, 16 parçalı içi boş şok dalgası halkası, dinamik nokta ışığı, ateş/kıvılcım/duman, kamera sarsıntısı, `.wav` ses efekti, yaklaşma nabzı (`12/6/3 m` veya ayarlanabilir), JSON senaryo oynatıcı ve `vfx_events.jsonl` kaydı.

### Testler

```bash
# Tüm birim testler (A*, OpenCV, mühimmat, VFX, varış, EKF & GPS-denied)
pytest -v tests/

# Uçtan uca canlı Gazebo + Lidar + Rüzgar + Çoklu Tur + Düşük Batarya testi
python3 scripts/test_integration.py --live
```

### Prosedürel Varlıkları Yeniden Üretme

```bash
python3 tools/gen_bones.py    # Bones İHA mesh ve SDF (gimbal + Lidar dahil)
python3 tools/gen_soldier.py  # Silahsız MultiCam taktik figür mesh ve SDF
python3 tools/gen_base.py     # Kale Vadisi dünyası (WindEffects dahil)
SDF_PATH=$PWD/assets/models gz sdf --check assets/worlds/bones_base.sdf
```

---

## Dizin Yapısı

```text
Bones/
├── .github/workflows/ci.yml    # GitHub Actions sözdizimi ve pytest kontrolü
├── assets/
│   ├── models/Bones/           # İHA mesh, SDF, motor, Lidar ve hareketli gimbal
│   ├── models/ArmoredSoldier/  # Silahsız MultiCam taktik devriye figürü
│   ├── models/BaseEnvironment/ # Kale Vadisi ortam mesh ve çarpışmaları
│   ├── textures/               # Prosedürel PBR ve kamuflaj kaplamaları
│   ├── ui/                     # Gerçek Gazebo drone portresi ve üstten harita
│   └── worlds/bones_base.sdf   # Ana Gazebo Sim 10 dünyası (WindEffects dahil)
├── config/                     # Gazebo GUI ve RViz2 profilleri
├── docs/                       # Modül/aşama ekran görüntüleri ve demo GIF
├── scripts/
│   ├── start.sh                # Tek komut başlatıcı
│   └── test_integration.py     # A* ve canlı Gazebo entegrasyon testi
├── src/bones_sim/              # ROS 2 Lyrical paketi
├── tests/                      # pytest birim testleri
└── tools/                      # Prosedürel 3D model ve doku üreticileri
```
