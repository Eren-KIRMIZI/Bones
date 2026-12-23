# BONES — Otonom İHA Simülasyonu

**ROS 2 Lyrical**, **Gazebo Sim 10 (Jetty)** ve yerel **HD Türkçe PySide6 Masaüstü Kontrol Paneli** üzerine kurulu otonom gözlem, rota planlama ve sensör simülasyon projesi.

> **Kapsam Notu:** Bones temel olarak otonom gözlem, rota tarama ve sensör doğrulama simülasyonudur; bu sürümde GUI ve uçuş kontrolcüsünde mühimmat, kurşun sıkma ve kamikaze saldırı mekanikleri deneme amaçlı eklendi.

---

## Canlı Demo

![Bones Canlı Uçuş ve Görsel Takip Demosu](docs/bones_demo.gif)

## Ekran Görüntüleri

| Ana Kontrol ve A* Rota Planlayıcı | Canlı FPV · OpenCV OBS-01 ve 360° Lidar | Taktik Hedef Algılama (`DÜŞMAN`) | Canlı Grafikler ve Görev Geçmişi |
| --- | --- | --- | --- |
| ![Ana Kontrol](docs/gui_main.png) | ![FPV ve Sensörler](docs/gui_fpv_sensors.png) | ![Taktik Hedef Algılama](docs/gui_enemy_detection.png) | ![Grafikler ve Geçmiş](docs/gui_charts_history.png) |

---

## Mimari

```mermaid
flowchart LR
  GZ["Gazebo Sim 10 (OGRE 1)\nBones İHA · 360° Lidar · Rüzgar · IMU · GPS · Hareketli Gimbal"] <-->|"ros_gz_bridge"| FC["flight_controller\nPID · Lidar+Bina Kaçınma · Rüzgar Telafisi · Failsafe"]
  FC <--> MM["mission_manager\nA* Rota Planlayıcı · Çoklu Tur"]
  FC <--> GUI["PySide6 Masaüstü Paneli (TR)\nHava Haritası · OpenCV OBS-01 · Gimbal · Grafikler · Rapor"]
  MM <--> GUI
```

| Katman | Dizin | Sorumluluk |
| --- | --- | --- |
| **Gazebo Sim 10** | `assets/`, `tools/` | Prosedürel **Bones** İHA modeli ve PBR dokuları, birleşik **Kale Vadisi** dünyası (`bones_base.sdf`), çarpışmalar, motor fiziği, `WindEffects` dinamik rüzgar, 360° `gpu_lidar`, hareketli gimbal (`gimbal_pitch_joint`), IMU, NavSat ve `lazy` kameralar |
| **ROS 2 Lyrical** | `src/bones_sim/` | `ros_gz_bridge` yapılandırması, PID + Lidar/bina engel kaçınma + düşük batarya failsafe `flight_controller` (mühimmat + kamikaze durumu), A* `path_planner`, çoklu tur `mission_manager`, yerel `desktop_gui` |
| **Masaüstü Paneli** | `src/bones_sim/bones_sim/desktop_gui.py` | Gerçek Gazebo drone portresi, sürükle-bırak hava haritası, A* rota ve canlı Lidar noktaları, basılı tutulabilen/klavye `W/A/S/D` kontrolü, gimbal eğim kontrolü, OpenCV `OBS-01` algılama ve takip, canlı grafikler, CSV/JSON/HTML rapor ve sesli uyarılar |

---

## Özellikler

- **Gerçekçi 3D Dünya (`bones_base.sdf`):** Düz kale avlusu (`PAD-01`, `PAD-02`, `MARK-01..04`, `OBS-01` panosu), 4 adet silahsız MultiCam taktik devriye figürü (`ArmoredSoldier` / `soldier_01..04`), 360° vadi dağları, güney nehri, taş köprü ve çam ağaçları.
- **Uçuş ve Kontrol:** `ARM / DISARM`, `KALKIŞ`, `İNİŞ`, `EVE DÖN`, `ACİL DUR`, `+Z/Space` ile otomatik kalkış, PID irtifa tutma, **dinamik rüzgar telafisi** ve **%20 düşük bataryada otomatik EVE DÖN**.
- **Akıllı Navigasyon:** **A\*** global rota planlama + **360° Lidar** destekli anlık engel kaçınma (haritada tanımsız/hareketli engeller dahil).
- **Hava Haritası ve Otomatik Mod:** Sol tık ile nokta ekleme, **sürükleyip taşıma**, sağ tık ile silme; **Ana Kontrol** sekmesindeki “OTOMATİK MOD” düğmesi çizilen/yoksa varsayılan işaret devriyesini uçurup PAD-01'e döner. Çoklu tur (`0 = ∞`) ve kalıcı rota kaydı (`~/.local/share/bones/routes.json`).
- **Mühimmat, Kurşun Sıkma ve Kamikaze:** 6'şarjlı şarjlı cephanelik görseli (boş şarjlar gri), `KURŞUN SIKMA` ile seçili hedefe atış (0.8 sn cooldown, `DOLDUR / RELOAD` ile dolum), `KAMIKAZE SALDIRI` ile seçili hedefe otomatik dönüp patlama. Hedef: `OBS-01`, son rota noktası veya haritada **Shift + sol tık**. Atış kamerada kısa iz (tracer) çizer; kamikaze FC'de hedefe varınca patlar ve telemetri/ara yüzeye yansır. Kısayollar: `F` atış, `K` kamikaze.
- **Kamera ve Sensörler:** Canlı FPV / hareketli Gimbal (`-30°..+60°` eğim + **`Oto-Kadraj`**) görüntüsü, modüler **OpenCV çoklu nesne algılama** (`OBS-01`, `PAD-H`, `MARK`, silahsız taktik hedef için kırmızı kutu + **`DÜŞMAN ALGILANDI`** uyarısı ve minimap işaretçileri — [vision.py](src/bones_sim/bones_sim/vision.py)), tek tuşla **`OBS-01 Takip Et` (Visual Servoing)**, fotoğraf kaydı (`~/.local/share/bones/snapshots/`), 360° Lidar, IMU, GPS, barometre ve pusula.
- **Grafikler, Rapor ve Uyarılar:** Canlı irtifa, yer hızı, batarya ve ortalama motor RPM grafikleri, kalıcı görev geçmişi, **CSV / JSON** dışa aktarma, **gelişmiş HTML görev raporu** (SVG irtifa ve rüzgar profilleri, harita uçuş izi, 4 motor RPM dengesi ve son kamera kareleriyle `~/.local/share/bones/reports/`) ve isteğe bağlı sesli uyarılar.

---

## Hızlı Başlangıç

```bash
# Varsayılan: Gazebo Sim 10 (OGRE 1 + xcb) + ROS 2 + HD Türkçe Masaüstü Paneli
./scripts/start.sh

# Headless Gazebo + Masaüstü Paneli (düşük kaynaklı VM için)
./scripts/start.sh --headless
```

### Otomatik Testler

```bash
# Birim testler (CI ile aynı: A*, OpenCV çoklu nesne algılama, config, mühimmat/kamikaze)
pytest -v tests/test_core.py tests/test_munitions.py

# Uçtan uca canlı Gazebo + Lidar + Rüzgar + Çoklu Tur + FPV testi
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
├── .github/workflows/ci.yml    # GitHub Actions sözdizimi ve A* birim testleri
├── assets/
│   ├── models/Bones/           # İHA mesh, SDF, motor, Lidar ve hareketli gimbal
│   ├── models/BaseEnvironment/ # Kale Vadisi ortam mesh ve çarpışmaları
│   ├── textures/               # Prosedürel PBR kaplamalar
│   ├── ui/                     # Gerçek Gazebo portresi ve üstten harita
│   └── worlds/bones_base.sdf   # Ana Gazebo Sim 10 dünyası (WindEffects dahil)
├── config/                     # Gazebo GUI ve RViz2 profilleri
├── docs/                       # Ekran görüntüleri ve canlı demo GIF
├── scripts/
│   ├── start.sh                # Tek komut başlatıcı
│   └── test_integration.py     # A* ve canlı Gazebo entegrasyon testi
├── src/bones_sim/              # ROS 2 Lyrical paketi
└── tools/                      # Prosedürel 3D model ve doku üreticileri
```
