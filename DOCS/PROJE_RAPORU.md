# Otonom Sistemler — Teknik Proje Raporu

## 1. Proje Özeti ve Amaç
Bu proje, Unity `6000.3.8f1` motoru üzerinde geliştirilen modüler bir **Otonom Araç Navigasyon, Algılama ve Trafik Simülasyonu** (`DRZN` ad alanı) uygulamasıdır. Amaç; şerit kurallarına uyan global rota planlama, dinamik engellere ve trafiğe karşı gerçek zamanlı yerel kaçınma, görüntü tabanlı doluluk haritalama (P3) ve deterministik seed tabanlı nicel değerlendirme (P1/P2/P3) süreçlerini tek bir simülasyon ortamında birleştirmektir.

---

## 2. Sistem Mimarisi

```text
GridMapBuilder (EDT + Yönlü Şerit Alanı)
       │
       ├──► HybridAStarPlanner / GridSearchPlanner (Global Rota: Hibrit A*, 2D A*, Dijkstra)
       │           │
       │           ▼
SensorFusionHub ──► AutonomousDriver (Lookahead, Şerit Takibi, Rota Kurtarma, Çarpışma İzleme)
(LiDAR + Radar +          │
 Ultrasonik +             ▼
 Kamera/Vision)   DynamicWindowPlanner (DWA + Pure Pursuit + ACC + Güvenli Sollama + Geri Vites)
                          │
                          ▼
                  VehicleKinematics (Arka Aks Ackermann Pivotu + Tekerlek/Direksiyon Animasyonu)
```

### Temel Modüller
1. **Haritalama ve Şerit Alanı (`Assets/Scripts/GridMapBuilder.cs`):**
   - `0.25 m` çözünürlüklü 2D doluluk ızgarası, `O(N)` Felzenszwalb-Huttenlocher Öklid Mesafe Dönüşümü (`ObstacleDistMeters`) ve kaba gezilebilir ızgara (`CoarseWalkable`).
   - `BuildLaneField()` ile tüm yol hücreleri `Lane`, `Intersection`, `DeadEnd`, `Free`, `Offroad`, `Blocked` olarak sınıflandırılır; sağdan akar trafik için şerit yön vektörleri hesaplanır.
   - `TrySnapToLaneCenter()` hedef noktalarını kaldırım kenarından veya orta çizgiden kurtarıp ilgili şeridin tam merkezine hizalar.

2. **Global Rota Planlayıcı (`Assets/Scripts/EgoVehicle/HybridAStarPlanner.cs`, `GridSearchPlanner.cs`):**
   - Arka aks merkezli Ackermann kinematiği (`wheelbase = 3.1 m`), 3-daire gövde çarpışma doğrulaması (`rear = -0.35 m`, `mid = 1.65 m`, `front = 3.55 m`) ve 8-yönlü şerit sezgisel maliyeti (`ComputeLaneHeuristic`).
   - Akan trafik şeritlerinde (`Lane`) ters yön ve geri vites yasaktır; karşı şeritteki bir hedefe gidilecekse en yakın kavşaktan yön değiştirilir (`ReshapeUTurnsAsKeyhole` ile C2 sürekli anahtar deliği U dönüşü).
   - Her planlamada arka planda `Dijkstra (8-Yön)`, `2D A* (8-Yön)` ve `Hibrit A* (Kinematik)` karşılaştırması (P1) yapılır.

3. **Yerel Planlayıcı ve Sürücü (`DynamicWindowPlanner.cs`, `AutonomousDriver.cs`, `RouteRecoveryController.cs`):**
   - Ortalama seyir hızı `30 km/s` (`8.33 m/s`), sollama tavan hızı `60 km/s` (`16.67 m/s`).
   - Ön radar adaptif hız sabitleyici (ACC), kavşak çapraz trafik bekleme (`IsWaitingForTraffic`), kavşak/dönüş yaklaşımında sollama yasağı (`IsNearIntersectionOrTurn`), karşı şerit güvenlik taraması (`TryComputeSafeOvertakeOffset`) ve Pure Pursuit geri vites kurtarma (`ComputeReverseControl`, `TriggerShortReverseEscape`).
   - Trafik beklerken sıkışma sayacının dolmasını engelleyen koruma (`_wasWaitingTraffic`).

4. **Sensör Füzyonu ve Görüntü İşleme (`SensorFusionHub.cs`, `Lidar2DSensor.cs`, `FrontRadarSensor.cs`, `UltrasonicSensor.cs`, `VisionOccupancyMapper.cs`):**
   - Çatı ve alt 2D LiDAR, ön radar ve 7 adet ultrasonik sensör sıfır-tahsisli (non-alloc) olarak füzyonlanır.
   - `VisionOccupancyMapper` tepe kamerasından aldığı görüntüyle doluluk maskesi üretip gerçek harita ile `IoU` metriği (P3) hesaplar.

5. **Trafik Simülasyonu (`TrafficVehicleAgent.cs`, `TrafficIntersectionZone.cs`):**
   - Sahnede 5 kavşak öncelik bölgesi (`Z_Center`, `Z_TopT`, `Z_BotT`, `Z_East`, `Z_West`) ve 7 NPC araç bulunur (4 adet saat yönünün tersi + 3 adet saat yönünde `CW_Loop` ters yön aracı).
   - Çoklu nokta Pure Pursuit direksiyonu, kavşak yol verme (`ApplyIntersectionYielding`) ve karşılıklı kilitlenme çözücü (`_stoppedStandoffTimer`) içerir.

6. **Arayüz, Kamera ve Minimap (`NavigationTelemetryHUD.cs`, `MinimapClickNavigator.cs`):**
   - 8 kamera modu (`Takip`, `Yakın Takip`, `Sürücü FPS`, `Kaput`, `Arka Bakış`, `Yan`, `Kuşbakışı`, `Tepeden`).
   - İmleç odaklı zoom, sol tık sürükle-gezin (`Pan`), orta tık sıfırlama, `M` takip modu, `F5` sahne sıfırlama ve CSV benchmark dışa aktarımı.

---

## 3. 5 Deterministik Seed Senaryosu (`ScenarioBenchmarkManager.cs`)

| Kod | Senaryo Adı | Seed | Başlangıç | Hedef | Dinamik Engel | P3 Gürültü |
| --- | --- | :---: | --- | --- | --- | :---: |
| **S1** | `S1_DoguBati_KarsiSerit_U_Donusu` | `1001` | `(96.0, 2.63)` `270°` | `(62.0, -2.63)` | `CorridorPatrol` | `0.00` |
| **S2** | `S2_GuneyKuzey_Kavsak_Ve_Sollama` | `2002` | `(2.63, -48.0)` `0°` | `(2.63, 48.0)` | `Crossing` | `0.05` |
| **S3** | `S3_BatiKuzey_Kavsak_SolaDonus` | `3003` | `(-62.0, -2.63)` `90°` | `(2.63, 46.0)` | `SuddenStop` | `0.10` |
| **S4** | `S4_KuzeyDogu_GoruntuGurultu_P3` | `4004` | `(-2.63, 48.0)` `180°` | `(62.0, -2.63)` | `Crossing` | `0.20` |
| **S5** | `S5_CevreYolu_UzunRota_Ve_Trafik` | `5005` | `(-55.0, -60.5)` `90°` | `(55.0, 2.63)` | `HeadOn` | `0.08` |

HUD üzerindeki `S1`–`S5` butonlarıyla her senaryo anında başlatılabilir ve `CSV Rapor` butonuyla nicel metrikler (`CollisionCount`, `WrongWaySec`, `ReplanCount`, `TraveledMeters`, `ElapsedSeconds`, `MinClearance`) dışa aktarılabilir.

---

## 4. Kurulum ve Çalıştırma
- **Standalone Build (Windows x64):** `Otonom_Sistemler_Win64/Otonom_Sistemler.exe` dosyasını çalıştırmanız yeterlidir.
- **Kaynak Proje:** Unity `6000.3.8f1` ile proje klasörünü açıp `Assets/Scenes/SampleScene.unity` sahnesini çalıştırın.
