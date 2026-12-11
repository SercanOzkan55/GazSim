# CSE412 / BYM412 Robotics — Proje Referans ve Mühendislik Rehberi

> **Amaç:** Bu dosya, İstanbul Sağlık ve Teknoloji Üniversitesi (İSTÜN) **CSE412/BYM412 Robotics / Robotik** (Dr. Öğr. Üyesi Abdurrahman Bayrak, Güz 2026–2027) ders slaytlarına birebir bağlı kalarak geliştirilecek otonom simülasyon robotu projesinin **tek doğruluk kaynağı (single source of truth)**, mimari anayasası ve uygulama rehberidir.
>
> **Kapsanan Ders Slaytları (İncelenen 8 Sunum):**
> 1. Week 1 — Introduction to Robotics
> 2. Week 2 — ROS 2 Foundations & Robotics Applications
> 3. Week 3 — Version Control for Robotics Projects (Git)
> 4. Week 4/5 — Build Your Robot (URDF/Xacro • Sensors • TF • RViz)
> 5. Week 6 — Principles of Robot Design (System Architecture • Mechanical • Electrical • Software • Integration)
> 6. Week 7 — Control Theory (Feedback, Open/Closed-Loop & PID Control)
> 7. Week 8 — Kinematics and Motion Planning for Mobile Robots
> 8. Week 9 — SLAM, Localization and Navigation (Mapping • Search & Planning • Nav2 • ROS 2 / Gazebo)
> *(Not: Resmi Project Brief'in arena, robot şartnamesi, kurallar ve puanlama tablosu §12'de yer alır; çelişki olursa §12 geçerlidir.)*

---

## 1. Ders, Proje ve Değerlendirme Çerçevesi

### 1.1 Proje Kimliği: "The Robotics Challenge"
* **GitHub Deposu:** https://github.com/SercanOzkan55/GazSim
* **Format:** Tam olarak 3 kişilik ekip, **simülasyon tabanlı (Gazebo + RViz)** otonom robotik yarışması. Her üye tüm sistemi anlamalı ve kendi katkısını sunumda anlatabilmelidir.
* **Temel Hedef:** Tanımlı bir yarışma parkurunda **sürekli insan müdahalesi olmadan** (tam otonom) verilen görevi güvenilir ve tekrarlanabilir biçimde tamamlamak.
* **Örnek / Alıştırma Görev İpucu (Week 6, Slayt 6 & 73):**
  * *"Move objects • Navigate a defined field • Detect obstacles • Complete the task within a time limit • Operate safely • Remain easy to repair."*
  * *"Design exercise mission: locate a colored cube, drive to it, push it into a target zone, and avoid obstacles."*
  *(Kesin arena, görev kısıtları ve teknik kurallar için bkz. §12 — Resmi Project Brief.)*

### 1.2 Proje Notu (100 Puan, Ders Notunun %30'u)
| Teslim | Puan | Değerlendirme Kriteri |
|---|---|---|
| ROS 2 paketi | 40 | Robot/world (10), SLAM (10), Nav2 (8), algılama (3), otonom görev (9; küp başına 3). Entegrasyon ve tekrarlanabilirlik bu bileşenlerin içinde değerlendirilir. |
| Teknik rapor (PDF) | 25 | Teknik doğruluk, kapsam, simülasyon kanıtları, kaynaklar ve tekrarlanabilirlik. |
| Sunum | 20 | Mimari/sonuçların anlatımı, teknik gerekçeler, soru-cevap ve bireysel katkılar. |
| Video | 15 | Zorunlu tanıtımlar, simülasyon/terminal kanıtı ve görevin net gösterimi. |
| **Toplam** | **100** | |

* Otonom görev puanı (9) resmi koşuda doğru hedefe tamamen giren her küp için 3 puandır; zamanlayıcı başladıktan sonra elle müdahale bu bileşeni sıfırlar.
* Yarışma sıralaması proje notundan ayrıdır: teslim edilen küp sayısı, eşitlikte son başarılı teslimin süresi.

### 1.3 Proje Yolculuğu ve Altın Kurallar
```text
01 Team & Strategy → 02 Architecture → 03 Prototype → 04 Integration → 05 Robustness → 06 Competition → 07 Report & Presentation
```
* **Altın Kural 1:** *"Do not wait for the last two weeks to integrate the system."* — Erken ve sık entegrasyon yap.
* **Altın Kural 2 (Öğrenme Döngüsü):** `LEARN → IMPLEMENT → TEST → IMPROVE`. İlk sürüm neredeyse hiçbir zaman kusursuz çalışmaz.
* **Altın Kural 3 (Ekip Çalışması):** **OWN** (anlamlı teknik sorumluluk), **SHARE** (kod/karar görünürlüğü), **REVIEW** (entegrasyon öncesi inceleme), **HELP** (tıkanan alt sistemi birlikte çözme). Her ekip üyesi sadece kendi parçasını değil, **tüm sistemi** anlayabilmelidir.
* **Altın Kural 4 (Kanıt Temelli Mühendislik):** Hata ayıklarken ve raporlarken mutlaka kanıt topla: **loglar, ekran görüntüleri, kod, grafikler (step response, trajectory, odometry drift), deney sonuçları.**

### 1.4 Teknoloji Yığını (Technology Stack)
| Katman | Standart Araç | Rolü |
|---|---|---|
| Middleware | **ROS 2** (LTS: Humble veya Jazzy) | Düğümler arası dağıtık iletişim, paketleme, launch, parametreler |
| İşletim Sistemi | **Ubuntu / Linux** | Birincil geliştirme ortamı |
| Uygulama Dili | **Python (`rclpy`) / C++ (`rclcpp`)** | Düğüm, kontrol, planlama ve algılama implementasyonu |
| Simülasyon & Görselleştirme | **Gazebo** & **RViz** | Fizik/sensör simülasyonu (Gazebo) ve veri/TF görselleştirme (RViz) |
| Algılama / Görüntü İşleme | **OpenCV** (`sensor_msgs/Image`) | Renkli hedef/nesne algılama ve görüntü işleme |
| Navigasyon & Haritalama | **SLAM Toolbox** & **Nav2** | 2D SLAM, AMCL lokalizasyon, costmap, global/local planlama & BT |
| Versiyon Kontrol | **Git / GitHub** | Dal tabanlı (branch-based) ekip geliştirme |
| Ortam Tekrarlanabilirliği | **Docker** | Bağımlılık izolasyonu ve tutarlı ekip ortamı |

---

## 2. Temel Robotik ve Sistem Mühendisliği İlkeleri

### 2.1 Çekirdek Döngü ve Matematiksel Soyutlama
* **Sense → Decide → Act** döngüsü sürekli kapalı çevrimdir; aksiyon çevreyi değiştirir, robot tekrar algılamak zorundadır.
* Kavramsal model: `Environment ↔ Sensor (S) → Controller (C) → Actuator (A)`
* İlk soyutlama:
  $$M = S(E), \qquad X = C(M), \qquad E' = A(X, E)$$
  Gerçek sistemler (ve fizik tabanlı simülasyonlar) bu döngüye **dinamik, gürültü, belirsizlik, gecikme, kısıtlar ve güvenlik mantığı** ekler.

### 2.2 Alt Sistem Yığını (Robot Stack of Subsystems)
```text
[ MISSION / BEHAVIOR ]    → Robot ne başarmaya çalışıyor? (FSM / BT)
[ PLANNING ]              → Hangi rota veya aksiyon dizisini seçmeli?
[ CONTROL ]               → Eyleyicilere hangi komutlar verilmeli?
[ ESTIMATION / PERCEPTION]→ Robot durumu ve çevre nasıl? (Odometry, AMCL, Vision, LiDAR)
[ SENSING ]               → Ham ölçümler (/scan, /camera/image_raw, /imu/data, /joint_states)
[ HARDWARE / SIMULATION ] → Fiziksel platform veya Gazebo dünyası
```
> *"If any layer is weak, the overall robot may fail. That is why the project is an integration challenge."*

### 2.3 Dayanıklılık (Robustness) ve Simülasyon Bilinci
* Robotik 4 nedenden zordur: **Gürültülü sensörler**, **kusurlu hareket (sürtünme, gecikme, doyum, dinamik)**, **değişen çevreler** ve **alt sistem etkileşimleri**. Bu yüzden **Robustness birinci sınıf bir mühendislik hedefidir.**
* Simülasyon **tekrarlanabilirlik (repeatability)**, **görünürlük (visibility)**, **güvenlik (safety)** ve **hız (speed)** sağlar; ancak *"simulation is still a model, not reality"* unutulmamalıdır.

---

## 3. ROS 2 Mimarisi, İletişim Sözleşmeleri ve Docker

### 3.1 Tasarım İlkeleri
* **Modülerlik (Modularization):** Tek monolitik program yerine her biri tek bir tutarlı işi yapan küçük ROS 2 düğümleri (**separation of responsibility**).
* **Soyutlama (Abstraction) & Arayüz (Interfacing):** Donanım/simülasyon detayları standart ROS 2 topic/service/action arayüzlerinin arkasına gizlenir.
* **Yeniden Kullanım (Reuse):** Mevcut kanıtlanmış paketler (`robot_state_publisher`, `slam_toolbox`, `nav2`, `tf2_ros`, `ros2_control` vb.) tekerleği yeniden icat etmek yerine entegre edilir.

### 3.2 İletişim Mekanizması Seçim Kuralı
| Mekanizma | Kullanım Amacı | Proje Örnekleri |
|---|---|---|
| **Topic** (Pub/Sub) | Sürekli akan (streaming) sensör ve komut verileri | `/scan`, `/camera/image_raw`, `/imu/data`, `/odom`, `/cmd_vel`, `/joint_states` |
| **Service** (Req/Res) | Başlangıcı/sonu net, hızlı, sınırlı işlemler | Simülasyonu sıfırlama, fotoğraf çekme, mod değiştirme, harita kaydetme, konfigürasyon sorgulama |
| **Action** (Goal/Feedback/Result) | Uzun süren, ilerleme geri bildirimi ve iptal gerektiren görevler | Hedefe navigasyon (`NavigateToPose`), odayı haritalama, hedefe yanaşma (docking), nesne itme/taşıma sekansı |

### 3.3 Parametreler, Zaman ve Launch Dosyaları
* **Parametreler (Parameters):** Hız limitleri (`max_speed`), kontrol kazançları (`kp`, `ki`, `kd`), topic/frame adları, robot boyutları (`wheel_radius`, `wheel_separation`) **asla kod içine sabitlenmemeli (hardcode edilmemeli)**; YAML konfigürasyon dosyaları ve ROS 2 parametreleri üzerinden dışarıdan verilmelidir.
* **Zaman Kuralı (KRİTİK — Week 2, Slayt 27):** Simülasyonda çalışan **TÜM düğümlerde `use_sim_time: true`** ayarlanmalıdır. Yanlış zaman ayarı düğümlerin bağlı görünmesine rağmen TF ve navigasyonun hatalı davranmasına yol açar.
* **Launch Dosyaları:** Tekrarlanabilir "başlat düğmesi"dir. Sırasıyla: `Load Config (params/args) → Start Nodes → Connect System (namespaces, remaps, use_sim_time) → Run Feature`.

### 3.4 ROS 2 Workspace & Paket Yapısı
```text
ros2_ws/
├── src/
│   ├── <robot>_description/      # ament_cmake: urdf/, meshes/, launch/, rviz/
│   ├── <robot>_simulation/       # Gazebo world, spawn launch, bridge/plugin config
│   ├── <robot>_navigation/       # slam_toolbox, nav2, amcl, costmap & map configs
│   ├── <robot>_perception/       # OpenCV / LiDAR algılama düğümleri
│   ├── <robot>_control/          # PID, kinematik, motion profile veya ros2_control config
│   └── <robot>_mission/          # FSM / Behavior Tree görev yöneticisi & ana launch
├── build/                        # .gitignore'da!
├── install/                      # .gitignore'da!
└── log/                          # .gitignore'da!
```
Standart derleme ve ortam yükleme akışı:
```bash
colcon build --symlink-install
source install/setup.bash
```

### 3.5 Temel ROS 2 Gözlem (CLI) Araçları
Önce sistemi gözlemle, sonra değiştir:
* `ros2 node list` / `ros2 node info <node>`
* `ros2 topic list` / `ros2 topic info <topic>` / `ros2 topic echo <topic>` / `ros2 topic hz <topic>`
* `ros2 service list` / `ros2 service call ...`
* `ros2 action list` / `ros2 action send_goal ...`
* `ros2 param list` / `ros2 param get` / `ros2 param set`
* `ros2 launch <pkg> <launch_file>`

### 3.6 Docker ve Tekrarlanabilir Ortam
* *"It works on my machine"* kabul edilemez.
* Docker kullanımı: Aynı ROS 2 sürümü + paketler + bağımlılıklar tüm ekip makinelerinde birebir çalışır.
* Dikkat edilecek sınırlar: GUI (RViz/Gazebo X11/GPU) geçişi düzgün yapılandırılmalı, gereksiz `--privileged` izinlerinden kaçınılmalı ve Docker **kötü yazılım mimarisini gizlemek için kullanılmamalıdır.**

---

## 4. Git & Versiyon Kontrol Disiplini

### 4.1 Dal (Branch) Stratejisi ve İş Akışı
* **`main`:** Her zaman derlenen ve temel sistemi çalıştıran **kararlı (stable)** dal.
* **`feature/*`:** Yeni özellikler (`feature/urdf-model`, `feature/pid-controller`, `feature/vision-cube-detector`, `feature/nav2-config`, `feature/mission-fsm`).
* **`bugfix/*`:** Test sırasında bulunan hataların düzeltilmesi (`bugfix/lidar-frame-orientation`, `bugfix/odom-drift`).

**Zorunlu Çalışma Döngüsü:**
1. `git switch main && git pull`
2. `git switch -c feature/<ozellik>`
3. Küçük, anlamlı değişikliklerle commit at (`git status` kontrolünü **her commit, merge ve push öncesinde** yap).
4. Yerelde derle ve test et (`colcon build` + simülasyon/birim testleri).
5. `git push -u origin feature/<ozellik>` → Ekip arkadaşı incelemesi (review & test) → `main` dalına merge.

### 4.2 Commit Mesajları, `.gitignore` ve Semantic Versioning
* **İyi Commit Mesajı Kuralı:** *"Ne değişti? Neden? Robotun hangi parçası etkilendi?"* sorularını yanıtlamalı.
  * Kötü: `"fix"`, `"changes"`, `"it works"`, `"final version"`.
  * İyi: `"Add proportional wheel-speed scaling to inverse kinematics"`, `"Fix lidar_link Z offset in course_bot.urdf.xacro"`, `"Tune wheel velocity PID gains to reduce overshoot"`.
* **Asla `"final_final_working_v3"` klasörleri açma!**
* **`.gitignore` Zorunluluğu:** `build/`, `install/`, `log/`, önbellekler (`__pycache__/`, `.cache/`), büyük üretilen dosyalar, geçici test çıktıları, kişisel makine ayarları, şifre/token dosyaları **asla commit edilmez**.
* **Semantic Versioning (`MAJOR.MINOR.PATCH`):**
  * `MAJOR`: Geriye dönük uyumsuz arayüz değişikliği (ör. ROS mesaj tipi veya topic/API sözleşmesi değişimi).
  * `MINOR`: Geriye dönük uyumlu yeni özellik.
  * `PATCH`: Geriye dönük uyumlu hata düzeltmesi.

---

## 5. Robot Modelleme: URDF/Xacro, Sensörler, TF2 ve RViz

### 5.1 Referans Robot Yapısı (`course_bot` Şablonu)
Robot katı cisimler (**Link**) ve aralarındaki kinematik bağlantılardan (**Joint**) oluşan bir **ağaçtır (tree)** (döngü içermez).
* Her link: `<visual>` (görünüm), `<collision>` (fiziksel çarpışma geometrisi), `<inertial>` (kütle ve atalet tensörü — Gazebo fiziği için zorunlu!).
* Link çerçevesi (TF/kinematik) ile `<visual><origin .../>` farkına dikkat edilmelidir.
* Joint tipleri: `fixed` (sensör montajı), `continuous` (tekerlekler — sınırsız dönüş), `revolute` (sınırlı dönüş — kol/gripper), `prismatic` (lineer eyleyici).
* `<origin xyz="x y z" rpy="roll pitch yaw"/>`: metre ve radyan cinsinden ($90^\circ = \pi/2$).

**Referans Ağaç (`course_bot`):**
```text
base_footprint (opsiyonel zemin izdüşümü)
 └── base_link
      ├── left_wheel_joint  (continuous) → left_wheel_link
      ├── right_wheel_joint (continuous) → right_wheel_link
      ├── caster_joint      (fixed/sphere) → caster_link (denge için, gerekirse)
      ├── lidar_joint       (fixed)      → lidar_link
      ├── camera_joint      (fixed)      → camera_link (→ camera_optical_link)
      └── imu_joint         (fixed)      → imu_link
```

**Kademeli İnşa Kuralı (Incremental Build — Week 4, Slayt 20–21):**
1. `base_link` basit geometri ile oluştur → derle ve RViz'de incele.
2. Sol/sağ tekerlekleri `continuous` eklemlerle ekle (Xacro makrosu ile) → incele.
3. `lidar_link` (`fixed`) ekle → TF kontrol et.
4. `camera_link` (`fixed`) ekle → TF & yönelim kontrol et.
5. `imu_link` (`fixed`) ekle → TF kontrol et.
6. Gazebo eklentileri (diff_drive, lidar, camera, imu) ve inertial/collision doğrula.

### 5.2 Xacro ve Açıklama Paketi Standartları
* Tekrarlayan tüm ölçüler `<xacro:property>` olarak tanımlanır (`wheel_radius`, `wheel_width`, `wheel_separation`, `chassis_length`, vb.).
* Simetrik parçalar (sol/sağ tekerlekler, atalet makroları) `<xacro:macro>` ile tek tanımdan üretilir.
* Paket komutu ve dizin düzeni (`ament_cmake`):
  ```bash
  ros2 pkg create --build-type ament_cmake course_bot_description
  ```
  ```text
  course_bot_description/
  ├── package.xml
  ├── CMakeLists.txt
  ├── urdf/
  │   └── course_bot.urdf.xacro
  ├── launch/
  │   └── display.launch.py
  ├── rviz/
  │   └── course_bot.rviz
  └── meshes/
  ```
* Görselleştirme hattı: `course_bot.urdf.xacro` → `xacro` → `robot_description` parametresi → `robot_state_publisher` (+ donanım/sim yokken `joint_state_publisher[_gui]`) → `/tf` & `/tf_static` → `RViz`.

### 5.3 Standart Sensör Sözleşmeleri
| Sensör | Sınıf | ROS 2 Mesaj Tipi | Standart Topic | Standart Frame |
|---|---|---|---|---|
| 2D LiDAR | Exteroceptive | `sensor_msgs/msg/LaserScan` | `/scan` | `lidar_link` |
| Kamera | Exteroceptive | `sensor_msgs/msg/Image` | `/camera/image_raw` | `camera_link` / optical frame |
| IMU | Proprioceptive | `sensor_msgs/msg/Imu` | `/imu/data` | `imu_link` |
| Tekerlek Enkoderi | Proprioceptive | `sensor_msgs/msg/JointState` / `nav_msgs/msg/Odometry` | `/joint_states`, `/odom` | `odom → base_link` |

### 5.4 TF2 ve RViz Doğrulama
* **Her sensör verisi bir koordinat çerçevesine (`frame_id`) aittir.** Nokta dönüşümü: ${}^B P = {}^B T^L \, {}^L P$.
* **RViz eksen renkleri:** **X = Kırmızı**, **Y = Yeşil**, **Z = Mavi**.
* **RViz vs Gazebo:** RViz **fizik simüle etmez**, sadece ROS verilerini görselleştirir; fizik/temas/sensör simülasyonunu **Gazebo** yapar.
* **TF2 Teşhis Komutları:**
  ```bash
  ros2 run tf2_tools view_frames
  ros2 run tf2_ros tf2_echo base_link lidar_link
  ```
* **Sistematik URDF/TF/RViz Hata Ayıklama Zinciri (Week 4, Slayt 61):**
  ```text
  Does Xacro parse? → Does URDF load? → robot_description? → robot_state_publisher? → TF tree? → sensor topic? → frame_id? → RViz transform?
  ```

---

## 6. Robot Tasarım İlkeleri ve Zorunlu Proje Dokümantasyonu

### 6.1 10 Adımlı Tasarım Süreci (Week 6, Slayt 69)
```text
1. Define Mission → 2. Requirements → 3. Architecture → 4. Components → 5. Interfaces
→ 6. Build → 7. Unit Test → 8. Integrate → 9. Integration Test → 10. Iterate (geribildirim döngüsüyle)
```
* **Önce Gereksinimler, Sonra Bileşenler:** *"Robot 2 m içindeki engelleri algılamalı"* bir gereksinimdir; *"LiDAR kullan"* bir çözümdür. İkisini karıştırma!
* **Ölçülebilir Gereksinimler:**
  * **Fonksiyonel (Ne?):** Nesne algıla, nesneyi taşı/it, otonom navigasyon yap, güvenli dur, durum bildir.
  * **Fonksiyonel Olmayan (Ne kadar iyi?):** Hız, güvenilirlik (başarı oranı %), kütle, süre limiti, güvenlik marjı, konum doğruluğu.
* **KISS & Önce Prototip:** Görünüm, minimum ağırlık veya maksimum performans optimizasyonundan önce **görevi uçtan uca kanıtlayan en sade çalışan prototipi (MVP)** kur, arayüzleri erken doğrula.

### 6.2 Mekanik ve Elektriksel Tasarım İlkeleri (Simülasyon + Fiziksel Raporlama İçin)
* **Mekanik:**
  * Doğru kısıtlar (Well-constrained: ne gevşek/underconstrained ne de sıkışan/overconstrained).
  * Yer robotu serbestlik derecesi: **3 DoF ($x, y, \text{yaw}$)**; tekerlek: aks etrafında **1 DoF**.
  * Düşük ağırlık merkezi (Low CoM), dengeli kütle dağılımı (çekiş/traction, devrilme direnci, eşit motor yükü).
  * Gerektiğinde fiziksel esneklik (**compliance**, ör. nesne itici/gripper tamponu konumlama hatalarını tolere eder).
  * Bakım/servis kolaylığı (Design for Assembly & Maintenance).
* **Elektriksel (Rapor ve Sistem Mimarisi İçin):**
  * Güç mimarisi: `Battery → Fuse/Protection → Power Distribution → Regulated Rails (12V / 5V / 3.3V) → Loads`.
  * Güç bütçesi & Akım hesabı ($P = V \times I \Rightarrow I = P / V$), **ortalama vs pik (motor stall/startup) güç ayrımı** ve güvenlik marjı (sıfır marj kırılgan tasarımdır).
  * Tutarlı kablo renkleri, açık etiketleme (`CAM_FRONT_USB`, `LIDAR_ETH`, `BATTERY_12V`, `MOTOR_LEFT`), Poka-yoke (hata önleyici) konnektörler, yüksek akım ve hassas sinyal hatlarının fiziksel ayrımı.
* **Değişim Yayılımı (Change Propagation):** Bir parametreyi değiştirmek (ör. tekerlek çapı) zincirleme olarak **Geometri (URDF) → Motor torku → Enkoder dönüşümü → Odometri → Kontrolcü kazançları (PID)** katmanlarını etkiler!

### 6.3 Yazılım Mimarisi, Kurtarmalı FSM ve Hata İçin Tasarım
**Katmanlı Yazılım Yapısı:**
```text
Mission / Behavior (FSM / BT) → Planning → Perception / Localization → Control → Drivers → Hardware / Gazebo
```
**Kurtarmalı Sonlu Durum Makinesi (FSM with Recovery — Week 6, Slayt 42–44):**
Nominal akış tek başına yetmez; her durum için hata/kurtarma geçişi tanımlanmalıdır:
```text
SEARCH --(object_detected)--> APPROACH --(target_reached)--> PICK/PUSH --(action_success)--> DELIVER
                                 │
                        (failure / object_lost)
                                 ▼
                              RECOVER ──(re-acquire / safe fallback)──► SEARCH
```
* **Tasarım Kuralı:** Kod içindeki durum isimleri, geçiş koşulları ve kurtarma mantığı mimari diyagramla **birebir örtüşmelidir**.
* **Design for Failure:** Şu 5 arıza modu yazılımda mutlaka ele alınmalıdır:
  1. Kamera/sensör verisi kesildi (timeout / stale timestamp).
  2. Engel robotun yolunu tıkadı (replan / recovery).
  3. Motor / eyleyici yanıt vermiyor (stuck detection).
  4. Bir ROS 2 düğümü çöktü (diagnostics / lifecycle / respawn).
  5. Hedef nesne görüş alanından kayboldu (`RECOVER` durumu).
* **İsimlendirme:** Açık, okunabilir, telaffuz edilebilir (`current_state`, `camera_front`, `lidar_front`, `wheel_left_joint` — asla `x` gibi anlamsız isimler değil).
* **Anlamlı Loglama:** Hata mesajı yalnızca `"Error"` olmamalı; **bileşen, durum, beklenen değer, gerçek değer ve sonraki aksiyonu** içermelidir:
  > Örnek: `"Camera connection failed on /camera/image_raw (timeout 2.0s) — verify Gazebo camera plugin and topic remap"`

### 6.4 Zorunlu Proje Tasarım Çıktıları (Week 6, Slayt 73 — Rapor/Sunum İçin)
Ekip proje boyunca aşağıdaki 3 artefaktı güncel tutmalıdır:
1. **Tanım Paketi:** Misyon, Fonksiyonel & Fonksiyonel Olmayan Gereksinimler, Mekanik/Elektriksel/Yazılım Mimarisi, Sensörler & Eyleyiciler, Arayüzler, Test Planı, Karar Matrisi (Design Decision Matrix).
2. **Sistem Mimarisi Diyagramı:** Hesaplama (compute), sensörler, eyleyiciler, güç, haberleşme ve ROS 2 yazılımını göstermeli; **fiziksel bileşenler ile yazılım bileşenlerini** ve **Güç Akışı (Power Flow) ile Veri Akışını (Data Flow)** görsel olarak ayırmalıdır.
3. **Zorunlu Arayüz Tablosu (Interface Contract Table):**

| Bileşen | Mekanik Arayüz | Güç | Haberleşme | Yazılım Arayüzü (Topic/Msg) | TF Frame | Sahip Modül |
|---|---|---|---|---|---|---|
| LiDAR | Üst plaka, 4×M4 | 12 V | Ethernet / Sim plugin | `/scan` (`LaserScan`) | `lidar_link` | Perception |
| Kamera | Ön braket | 5 V | USB / Sim plugin | `/camera/image_raw` (`Image`) | `camera_link` | Perception |
| IMU | Şasi merkezi | 3.3–5 V | I²C / Sim plugin | `/imu/data` (`Imu`) | `imu_link` | Estimation |
| Sürüş Motorları | Tekerlek + redüktör | 12 V | PWM / `ros2_control` | `/cmd_vel`, `/joint_states` | `left/right_wheel_link` | Control |

---

## 7. Kontrol Teorisi ve PID Uygulama Standartları

### 7.1 Temel Kavramlar ve Basamak Yanıtı (Step Response) Metrikleri
* **Negatif Geri Besleme:** $e(t) = r(t) - y(t)$.
* **Performans Ölçütleri (Rapor grafiklerinde gösterilmeli):**
  * **Rise Time:** Çıktının son değerin %10'undan %90'ına ulaşma süresi.
  * **Overshoot (%):** Hedefi aşma yüzdesi.
  * **Settling Time:** Çıktının hedefin $\pm \%2$ bandı içinde kalmaya başladığı süre.
  * **Steady-State Error:** Geçici rejim bittikten sonra kalan kalıcı hata.

### 7.2 Sürekli ve Ayrık Zamanlı (Discrete-Time) PID
* Sürekli form:
  $$u(t) = K_p e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \frac{de(t)}{dt}$$
  * **P (Şimdi):** Anlık hataya tepki; sabit yük altında kalıcı hata (offset) bırakabilir.
  * **I (Geçmiş):** Biriken hatayı siler (offset'i yok eder); aşımı (overshoot) artırabilir ve windup riski taşır.
  * **D (Eğilim):** Hata değişim hızına göre sönümleme (damping) sağlar; ölçüm gürültüsüne duyarlıdır.
* Ayrık zamanlı uygulama ($\Delta t$ sabit ve geçerli olmalı, ör. $\Delta t = 10\,\text{ms} \Rightarrow 100\,\text{Hz}$):
  ```python
  error = setpoint - measurement
  # Anti-windup (clamping / conditional integration) ile integral güncellemesi
  derivative = (error - previous_error) / dt   # Gerekirse düşük geçiren filtre uygula
  u_raw = kp * error + ki * integral + kd * derivative
  u_actual = clamp(u_raw, u_min, u_max)        # Actuator saturation
  if u_raw == u_actual:                        # Conditional integration anti-windup
      integral += error * dt
  previous_error = error
  ```

### 7.3 Manuel PID Ayarlama (Tuning) ve Teşhis Rehberi
1. $K_i = 0, K_d = 0$ yap.
2. $K_p$'yi dikkatlice artır.
3. Geçici yanıtı (rise time, overshoot, salınım) gözle.
4. Sönümleme gerekiyorsa $K_d$ ekle (gürültüyü izle).
5. Kalıcı hata (steady-state error) varsa $K_i$ ekle (windup'a dikkat et).
6. Farklı yükler ve bozucular (disturbance) altında yeniden test et.

| Belirti | İlk Teşhis ve Hamle |
|---|---|
| Yavaş / hantal yanıt (Sluggish) | $K_p$'yi dikkatlice artır; overshoot/salınımı izle |
| Kalıcı sapma (Persistent offset) | $K_i$ ekle/artır; anti-windup ve overshoot kontrol et |
| Aşım / salınım (Overshoot/Oscillation) | $K_p$'yi azalt ve/veya $K_d$ ekle; ölçüm gürültüsünü kontrol et |

### 7.4 Mobil Robot Kontrol Mimarisi Detayları
* **Motor Deadband & Statik Sürtünme:** Küçük komutlar hareket üretmeyebilir → deadband telafisi, **Feedforward + Feedback ($u = u_{ff} + u_{fb}$)** veya dikkatli integral.
* **Diferansiyel Sürüş:** Sol ve sağ tekerlek için **iki paralel hız kontrol döngüsü** (enkoder geri beslemeli).
* **Yönelim (Heading) Kontrolü:** $\pm 180^\circ$ ($\pm \pi$) geçişlerinde **angle wrapping** (`atan2(sin(e), cos(e))`) **zorunludur!**
* **Kaskat (Cascaded) Kontrol:** Dış döngü (yavaş — konum/yönelim) hız referansı üretir; iç döngü (hızlı — tekerlek hızı) eyleyiciyi sürer.
* **Planlayıcı vs Kontrolcü:** Planlayıcı **istenen hareketi** seçer; kontrolcü **gerçek hareketi o komuta yaklaştırır.**
* **Kaçınılacak 6 Kontrol Hatası:** Yanlış geri besleme işareti (pozitif geri besleme!), aşırı kazanç, integral windup, filtresiz gürültülü türev, hatalı/değişken $\Delta t$, eyleyici limitlerini yok sayma.

---

## 8. Diferansiyel Sürüş Kinematiği ve Hareket Profilleme

### 8.1 Koordinat, İşaret ve Kısıt Standartları
* Gövde çerçevesi `{B}`: **$x_B$ ileri**, **$y_B$ sola**, **$+\omega$ saat yönünün tersi (CCW)**.
* Geometrik parametreler: Tekerlek yarıçapı **$r$ [m]**, tekerlekler arası mesafe (track width) **$b$ [m]**.
* **Nonholonomic Kısıt:** $v_y(\text{body}) = 0$. Robot doğrudan yana gidemez; yanal konuma ileri hareket + dönüş kombinasyonu ile ulaşır.

### 8.2 İleri ve Ters Kinematik Denklemleri
* **İleri Kinematik** ($[\Omega_R, \Omega_L]^T \to [v, \omega]^T$):
  $$v_R = r\Omega_R, \quad v_L = r\Omega_L, \qquad \begin{bmatrix} v \\ \omega \end{bmatrix} = \begin{bmatrix} r/2 & r/2 \\ r/b & -r/b \end{bmatrix} \begin{bmatrix} \Omega_R \\ \Omega_L \end{bmatrix}$$
  * Anlık Eğrilik Merkezi (ICC) yarıçapı: $R = v / \omega$ ($R > 0$ sol, $\omega < 0$ sağ, $\omega = 0 \Rightarrow$ düz hareket).
* **Ters Kinematik** ($[v^*, \omega^*]^T \to [\Omega_R^*, \Omega_L^*]^T$):
  $$\Omega_R = \frac{v + \frac{b}{2}\omega}{r}, \qquad \Omega_L = \frac{v - \frac{b}{2}\omega}{r}$$
* **KRİTİK — Tekerlek Hız Limiti ve Orantılı Ölçekleme (Week 8, Slayt 22 & 40):**
  Bir tekerlek $|\Omega_{\max}|$ sınırını aşarsa **bağımsız kırpma (independent clipping) YAPMA** (bu $\Omega_R/\Omega_L$ oranını ve dönüş eğriliğini bozar). İki tekerleği **aynı ölçek faktörüyle** indirge:
  ```python
  wR = (v + 0.5 * b * w) / r
  wL = (v - 0.5 * b * w) / r
  scale = max(1.0, abs(wR) / wMax, abs(wL) / wMax)
  wR /= scale
  wL /= scale
  ```
* **Tasarım Kuralı:** Kinematik dönüşümü tekerlek geri besleme kontrolünden ayrı tut.

### 8.3 Dünya Çerçevesi Hızları, İntegrasyon ve Enkoder Odometrisi
* Dünya poz türevleri: $\dot{x} = v \cos\theta$, $\dot{y} = v \sin\theta$, $\dot{\theta} = \omega$.
* **Enkoder Odometrisi (Orta Nokta / Midpoint İntegrasyonu — Euler'den daha doğru):**
  $$\Delta s_R = r \Delta\phi_R, \quad \Delta s_L = r \Delta\phi_L, \quad \Delta s = \frac{\Delta s_R + \Delta s_L}{2}, \quad \Delta\theta = \frac{\Delta s_R - \Delta s_L}{b}$$
  $$x \leftarrow x + \Delta s \cos\!\left(\theta + \frac{\Delta\theta}{2}\right), \quad y \leftarrow y + \Delta s \sin\!\left(\theta + \frac{\Delta\theta}{2}\right), \quad \theta \leftarrow \theta + \Delta\theta$$
* **Odometri Sapma (Drift) Nedenleri:** Tekerlek kayması (slip), eşit olmayan efektif yarıçaplar, hatalı $b$ ölçümü, enkoder çözünürlüğü (quantization), zamanla biriken integrasyon hatası. **Komut $\neq$ Ölçüm**; odometri yerel olarak pürüzsüz ama küresel olarak sapmaya açıktır.

### 8.4 Hareket Profilleme (Motion Profiles)
Kavramları karıştırma: **Path** (zamansız geometri), **Trajectory** ($q(t) = [x(t), y(t), \theta(t)]^T$), **Motion Profile** ($[v(t), \omega(t)]^T$).

Verilen mesafe $D$, maksimum hız $v_{\max}$ ve maksimum ivme $a_{\max}$ için **kritik mesafe:**
$$D_{\text{critical}} = \frac{v_{\max}^2}{a_{\max}}$$
* **Üçgen Profil ($D \le D_{\text{critical}}$):** Kısa hareket $v_{\max}$'a ulaşamaz.
  $$t_p = \sqrt{\frac{D}{a_{\max}}}, \qquad v_{\text{peak}} = \sqrt{D\,a_{\max}}, \qquad T = 2t_p$$
* **Trapez Profil ($D > D_{\text{critical}}$):** Hızlan → Sabit hız (cruise) → Yavaşla.
  $$t_a = \frac{v_{\max}}{a_{\max}}, \qquad D_a = \frac{v_{\max}^2}{2a_{\max}}, \qquad t_c = \frac{D - D_{\text{critical}}}{v_{\max}}, \qquad T = 2t_a + t_c$$
* **S-Curve (Jerk Sınırlı, $j = da/dt$):** Daha pürüzsüz ivme geçişi, daha az tekerlek kayması ve yük sarsıntısı (daha yüksek uygulama karmaşıklığı).
* **ROS 2 / Gazebo Bağlantısı:** `/cmd_vel` (`geometry_msgs/msg/Twist`): `linear.x` $\to v$, `angular.z` $\to \omega$.

---

## 9. SLAM, Lokalizasyon ve Nav2 Navigasyon Mimarisi

### 9.1 Temel Kavram Ayrımı (Asla Karıştırma!)
* **Map:** Çevrede ne var? (`nav_msgs/msg/OccupancyGrid`: `-1` bilinmeyen, `0–100` doluluk).
* **Localization:** Harita/dünya çerçevesine göre neredeyim?
* **Planning:** Hedefe güvenli ve düşük maliyetli hangi rotadan gitmeliyim?
* **Control:** Şu an bu rotayı güvenli izlemek için hangi `cmd_vel` komutunu vermeliyim?

### 9.2 Konfigürasyon Uzayı ve Arama Algoritmaları
* Robot matematiksel nokta değildir; **footprint** (dairesel veya poligonal çarpışma geometrisi) dikkate alınmalıdır.
* *"En kısa yol her zaman en iyi yol değildir."* Maliyet fonksiyonu: mesafe + engel açıklığı (clearance) + kinematik/dönüş kısıtları + dinamik limitler + risk.
* **Arama Algoritmaları:**
  * **BFS:** Ağırlıksız grafta en az kenarlı yol.
  * **Dijkstra:** Negatif olmayan kenar maliyetlerinde en düşük $g(n)$ ile optimal ağırlıklı yol (hedef yönelimli sezgiseli yok).
  * **A\*:** $f(n) = g(n) + h(n)$. Kabul edilebilir (admissible) sezgisel $h(n)$ ile optimal kalırken Dijkstra'dan daha az düğüm açar.

### 9.3 2D SLAM ve Lokalizasyon
* **Basitleştirilmiş 2D SLAM Döngüsü:**
  ```text
  LaserScan (/scan) → Odometry → Scan Matching → Pose Graph (+ Loop Closure Optimization) → Map Update (/map)
  ```
* **SLAM Toolbox (ROS 2):** Online 2D haritalama ve serileştirilmiş pose-graph desteği; `/map` ve `map → odom` dönüşümünü yayınlar; Nav2 ile doğrudan çalışır.
* **AMCL (Adaptive Monte Carlo Localization):** Bilinen statik haritada olasılıksal parçacık filtresi (`Predict [odom] → Weight [laser vs map] → Resample`).
* **Standart Navigasyon TF Zinciri (Week 9, Slayt 38):**
  ```text
  map ──(global correction: AMCL veya SLAM Toolbox)──► odom ──(smooth local wheel/IMU odometry)──► base_link ──► sensor frames
  ```
* **Harita Kalitesi Kuralı:** *"A bad map is often a system-integration problem, not only a SLAM-parameter problem."* (TF hatası, kayma, hızlı hareket veya kötü scan overlap önce kontrol edilmeli.)

### 9.4 Static Map, Global Costmap ve Local Costmap
| Temsil | Kapsam & Kullanım | Önemli Teknik Not |
|---|---|---|
| **Static Map** | Uzun ömürlü çevre geometrisi (`OccupancyGrid`) | Haritalama aşamasından gelir |
| **Global Costmap** | Geniş ölçekli rota planlama (**Planner Server**) | Statik katman + (konfigürasyona bağlı) canlı engel + **Inflation Layer** |
| **Local Costmap** | Robot etrafında hızlı kayan pencere (rolling window) — **Controller Server** & engel kaçınma | `global_frame` genellikle `odom`, `robot_base_frame` ise `base_link`'tir (**"base_link içindedir" yanılgısına düşme!**) |

* **Inflation Layer:** Ölümcül (lethal) engeller etrafında kademeli maliyet alanı oluşturarak güvenli açıklığı teşvik eder; kesin çarpışma güvenliği doğru **footprint** kontrolü gerektirir.

### 9.5 Nav2 Mimarisi ve Robotun Sağlaması Gereken 6 Ön Koşul
**Nav2 İç Yapısı:**
* **BT Navigator Server** (+ Lifecycle Manager) tüm navigasyon görevini **Behavior Trees** ile orkestre eder.
* **Planner Server:** Küresel rota hesaplar (ör. NavFn, Smac kinematik farkındalıklı planlayıcılar).
* **Controller Server** *(eski adıyla "local planner")*: Küresel yolu + yerel costmap'i kullanarak anlık `cmd_vel` üretir.
* **Behavior Server:** Kurtarma (recovery) davranışları — costmap temizleme, dönme (spin), bekleme (wait), geri çıkma (back up), yeniden planlama (replan).
* **Smoother Server & Route Server**, çıkışta **Velocity Smoother → Collision Monitor → Robot Base**.
* Üst katman arayüzleri: **Waypoint Follower** ve **Autonomy System** (projemizin görev FSM/BT düğümü).

**Robotun Nav2'ye Sağlamak Zorunda Olduğu 6 Şey (Checklist):**
- [ ] Geçerli ve kesintisiz **TF Tree** (`map → odom → base_link → sensors`)
- [ ] Sürekli ve pürüzsüz **Odometri** (`/odom`, `odom → base_link`)
- [ ] Doğru `frame_id`'li **Sensörler** (`/scan`, kamera/derinlik)
- [ ] Doğru ölçülmüş **Footprint** (dairesel veya poligonal)
- [ ] **Lokalizasyon / SLAM** kaynağı (AMCL veya SLAM Toolbox)
- [ ] `/cmd_vel` kabul eden **Komut Arayüzü** (diff_drive / `ros2_control`)

**İki Geçerli Navigasyon İş Akışı:**
1. **Map-First Navigation:** SLAM Toolbox ile haritayı çıkar & kaydet → `map_server` statik haritayı yükler → **AMCL** lokalize eder → **Nav2** planlar ve kontrol eder.
2. **Navigate While Mapping:** **SLAM Toolbox** `/map` ve `map → odom` yayınlar → **Nav2** (AMCL ve `map_server` olmadan) harita büyürken canlı navigasyon yapar.

**Navigasyon Hata Ayıklama Sırası (Week 9, Slayt 49 — ASLA ATLAΜΑ!):**
```text
1. TF  →  2. Odometry  →  3. Sensors (/scan)  →  4. Map / Localization  →  5. Costmaps  →  6. Planner / Controller
```

---

## 10. Test Piramidi, Doğrulama ve İzlenebilirlik

### 10.1 Robotik Test Piramidi (Aşağıdan Yukarıya)
1. **Component / Unit Tests (Taban):** Tek motor tepkisi, kamera görüntüsü alımı, geçerli `/scan` taraması, gripper/pusher hareketi, tek ROS düğümü girdi/çıktı doğrulaması.
2. **Subsystem Tests:** Sadece URDF+TF, sadece PID hız kontrolü, sadece küp algılama, sadece SLAM harita kalitesi.
3. **Integration Tests:** Uçtan uca veri zinciri ve arayüzler: `Kamera nesne algılar → Planlayıcı hedef üretir → Kontrolcü robotu sürer → Mekanizma nesneyi iter/alır`.
4. **System Tests (Tepe):** Simülasyon arenasında tam görev testi:
   * `Start → Search → Detect → Approach → Pick/Push → Transport → Place → Finish`
   * Ölçülecekler: **Başarı (Complete?), Süre (Fast enough?), Güvenilirlik (10 denemede kaç başarı?), İlk ne bozuluyor (What breaks first?)**.

### 10.2 Zorunlu Hata Senaryosu (Failure-Case) Testleri
Dayanıklılık kusursuz koşullarda değil, anormal durumlarda kanıtlanır:
* Sensör bağlantısının/yayınının kesilmesi
* Beklenmedik/geçici engel çıkması (replanning & local avoidance)
* Tekerlek sıkışması / bloke olması
* Hedef nesnenin kaybolması veya bulunamaması
* İletişim/topic gecikmesi veya kopması
* Bir ROS 2 düğümünün yeniden başlaması (node restart)

### 10.3 Gereksinim İzlenebilirlik Matrisi (Requirement Traceability — Rapor Şablonu)
Her kritik gereksinim tasarım öğesine ve doğrulanabilir bir teste bağlanmalıdır:
| Req ID | Gereksinim | Tasarım Çözümü | Doğrulama Testi | Kriter | Sonuç |
|---|---|---|---|---|---|
| REQ-01 | 2 m içindeki engelleri algıla | 2D LiDAR (`/scan`, `lidar_link`) | Gazebo'da bilinen mesafelere engel koy, `/scan` ölç | Hata < 5 cm | Pass / Fail |
| REQ-02 | Hedef hıza kararlı ulaş | Ayrık PID + Anti-windup | 0 → 0.5 m/s basamak testi (step response) | Overshoot < %10, SS err < %2 | Pass / Fail |
| REQ-03 | Eğrilik bozulmadan hız limiti uygula | Ters kinematikte orantılı ölçekleme | Aşırı $(v, \omega)$ komutu ver, $R = v/\omega$ ölç | Eğrilik korunur | Pass / Fail |
| REQ-04 | Otonom harita/navigasyon | SLAM Toolbox / AMCL + Nav2 | RViz hedef gönder + geçici engel ekle | Çarpışmasız hedefe varış | Pass / Fail |

---

## 11. Bu Projeyi Geliştirirken Uyulacak Uygulama Kuralları (Self-Checklist)

Bu çalışma alanında (`/home/sercan/Masaüstü/GazSim`) proje kodlanırken aşağıdaki kurallara kesinlikle bağlı kalınacaktır:

1. **İsimlendirme ve Yapı:** `course_bot` / proje robotu için temiz `ros2_ws/src/<pkg>` yapısı, `.gitignore` ile `build/`, `install/`, `log/` dışlanması, `use_sim_time: true` tutarlılığı.
2. **Parametrik ve Modüler Tasarım:** Xacro `<xacro:property>` + `<xacro:macro>` kullanımı; tüm kazanç, hız limiti, frame ve topic ayarlarının `config/*.yaml` dosyalarında toplanması.
3. **Matematiksel Doğruluk:**
   * Gövde ekseni $x_B$ ileri, $y_B$ sol, $+\omega$ CCW.
   * Ters kinematikte bağımsız kırpma yerine **orantılı ölçekleme**.
   * Enkoder odometrisinde **midpoint integrasyonu**.
   * PID kontrolcüde **saturation clamping**, **anti-windup**, **tutarlı $\Delta t$** ve **heading angle wrapping**.
   * Uzun/kısa hareketlerde $D_{\text{critical}} = v_{\max}^2 / a_{\max}$ kontrolü ile üçgen/trapez profil seçimi.
4. **Sistematik Doğrulama:** Her yeni bileşenden sonra kademeli test (`TF → odometry → sensors → map/localization → costmaps → planner/controller`).
5. **Kurtarma ve Loglama:** Görev katmanında mutlaka `RECOVER` durumlu FSM veya Nav2 Behavior Tree + bağlam içeren anlamlı ROS 2 logları.
6. **Rapor ve Sunum Hazırlığı:** Geliştirme boyunca adım adım kanıt üret (TF ağacı PDF'i, RViz/Gazebo ekran görüntüleri, step response / yörünge grafikleri, arayüz tablosu, karar matrisi, gereksinim izlenebilirlik tablosu).

---

## 12. Resmi Project Brief: Autonomous Object-Pushing Challenge

> **Kaynak:** `Autonomous Object-Pushing Challenge — A robotics project with Gazebo, SLAM and Nav2` (Dr. Abdurrahman Bayrak, Fall 2026–2027).

### 12.1 Zorunlu Yazılım Yığını ve Ortam Notu
Desteklenen iki tam yığından **yalnızca biri** seçilmelidir (karıştırmak yasaktır; kesin sürümler `README.md`'de yazılmalıdır):
* **Seçenek A (Önerilen):** `Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic`
* **Seçenek B:** `Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress`
* **Makine Notu:** Bu bilgisayar `Ubuntu 26.04.1 LTS` + `gz 10.5.0` (ROS 2 kurulu değil) çalıştırdığı için, kurallara %100 uyum ve tekrarlanabilirlik adına **Docker (Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic, X11 + `/dev/dri` GPU geçişli)** veya Ubuntu 24.04 VM ortamı kullanılmalıdır.

### 12.2 Sabit Yarışma Arenası (Fixed Competition Arena)
* **Boyut:** $6\,\text{m} \times 4\,\text{m}$, orijin merkezde $(0, 0)$, **$+X$ sağa**, **$+Y$ yukarı** ($x \in [-3.0, +3.0]$, $y \in [-2.0, +2.0]$). Finalde arena değişmeyecektir.
* **Başlangıç Pozu:** Robot merkezi **$(-2.4,\,-1.4)$**, yönelim **$+X$ ($\text{yaw} = 0$)**.
* **Renkli Küpler ($0.18\,\text{m} \times 0.18\,\text{m} \times 0.18\,\text{m}$, merkez $z = 0.09\,\text{m}$):**
  * **Kırmızı (Red):** $(-1.6,\, +1.2)$
  * **Yeşil (Green):** $(-1.6,\, 0.0)$
  * **Mavi (Blue):** $(-1.6,\, -1.2)$
* **Hedef Bölgeler ($0.60\,\text{m} \times 0.60\,\text{m}$, zeminde düz görsel işaret, çarpışmasız):**
  * **Red Target:** $(+2.35,\, +1.2)$
  * **Green Target:** $(+2.35,\, 0.0)$
  * **Blue Target:** $(+2.35,\, -1.2)$
  * *Teslim Kriteri:* Küp tamamen eşleşen hedef bölgenin içinde olmalıdır (küp merkezi, hedef merkezine göre $|dx| \le 0.21\,\text{m}$ ve $|dy| \le 0.21\,\text{m}$).
* **Duvarlar (Tüm dış ve iç duvarlar $0.10\,\text{m}$ kalınlık, $0.50\,\text{m}$ yükseklik):**
  * **Dış sınır duvarları:** $x = \pm 3.0\,\text{m}$ ve $y = \pm 2.0\,\text{m}$ çevresinde.
  * **İç Duvar 1 ($x = -0.35\,\text{m}$):**
    * Alt parça: $y \in [-2.00,\, -0.55]$ (uzunluk $1.45\,\text{m}$, merkez $y = -1.275\,\text{m}$)
    * Üst parça: $y \in [+0.55,\, +2.00]$ (uzunluk $1.45\,\text{m}$, merkez $y = +1.275\,\text{m}$)
    * *Geçit 1:* $y \in [-0.55,\, +0.55]$ ($1.10\,\text{m}$ genişlik, merkez $y = 0.00\,\text{m}$)
  * **İç Duvar 2 ($x = +0.90\,\text{m}$):**
    * Alt parça: $y \in [-2.00,\, -1.00]$ (uzunluk $1.00\,\text{m}$, merkez $y = -1.50\,\text{m}$)
    * Üst parça: $y \in [+0.20,\, +2.00]$ (uzunluk $1.80\,\text{m}$, merkez $y = +1.10\,\text{m}$)
    * *Geçit 2:* $y \in [-1.00,\, +0.20]$ ($1.20\,\text{m}$ genişlik, merkez $y = -0.40\,\text{m}$)

### 12.3 Standart Robot Teknik Şartnamesi
* **Sürüş:** Diferansiyel sürüş — **2 tahrikli tekerlek + 1 pasif sarhoş teker (caster)**.
* **Şasi:** $0.40\,\text{m}$ uzunluk $\times$ $0.30\,\text{m}$ genişlik $\times$ $0.20\,\text{m}$ yükseklik.
* **Tekerlekler:** Çap **$0.10\,\text{m}$** ($r = 0.05\,\text{m}$), tekerlek merkezleri arası mesafe **$b = 0.30\,\text{m}$**.
* **Sensörler:**
  * **2D LiDAR:** Tarama düzlemi yerden **tam $0.25\,\text{m}$ yükseklikte** (küpler $0.18\,\text{m}$, duvarlar $0.50\,\text{m}$ olduğu için LiDAR sadece duvarları haritalar; küpler SLAM/AMCL/Nav2 costmap'ini kirletmez!).
  * **Öne bakan RGB Kamera** (küp rengini ve konumunu tespit için).
  * **Odometri** (diferansiyel sürüş enkoderlerinden).
* **İtici (Pusher):** Ön tarafta **sabit, pasif itici** (robotik kol, tutucu/gripper veya hareketli manipülatör **YASAK**). *Mühendislik İpucu:* Küpü dönüşlerde kaybetmemek için önü açık, iç genişliği $\approx 0.24\,\text{m}$, yan kanat derinliği $\approx 0.10\text{--}0.12\,\text{m}$ olan sabit pasif U-şekilli (çatal/cep) tampon tasarlamak, küpün S-geçitlerde kaymasını önler ve hedefte geri çekilerek temiz bırakmayı sağlar.
* **Maksimum Hız Limitleri:** **$0.8\,\text{m/s}$ doğrusal**, **$1.5\,\text{rad/s}$ açısal**.

### 12.4 Yarışma Kuralları ve Değerlendirme Rubriği (100 Puan)
* **Süre Limiti:** Maksimum **8 dakika** (haritalama, harita yükleme ve AMCL lokalizasyonu süre başlamadan önce yapılır; süre başladıktan sonra **sıfır manuel müdahale**).
* **Teslim Tarihi:** **6 Aralık 2026, 23:59 (TSİ)** — Sunumlar: **7–8 Aralık 2026** (15 dk sunum + 5 dk soru-cevap).
* **Puan Dağılımı:**
  * **ROS 2 Paketi (40 puan):** Robot/World (`10`) + SLAM (`10`) + Nav2 (`8`) + Perception (`3`) + Otonom Görev (`9`; her küp `3` puan).
  * **Teknik Rapor PDF (25 puan):** 9 zorunlu bölüm, numaralı şekil/tablolar, kısa kod parçaları (tüm kod değil), kanıtlar & tekrarlanabilirlik talimatları.
  * **Sunum (20 puan):** Mimari, teknik gerekçeler, soru-cevap, bireysel katkılar.
  * **Video (15 puan, 5–10 dk YouTube Unlisted):** 3 üyenin kameralı tanıtımı + simülasyon sırasında bir ekip üyesini tanıtan terminal/hostname görünürlüğü (şifre/token yok!) + Gazebo/RViz, haritalama, Nav2 ve otonom küp itme koşusu.

### 12.5 Adım Adım Uygulama Sırası (Master Yol Haritası)
1. **Faz 0 — Ortam, Git ve Workspace Kurulumu:** Desteklenen tek yığını (önerilen: Docker içinde Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic) kur, `git init` + `.gitignore` + dal stratejisi + `ros2_ws` paket iskeleti.
2. **Faz 1 — Sabit Yarışma Arenası (Gazebo World/SDF):** $6 \times 4\,\text{m}$ arena, dış/iç duvarlar, 3 renkli küp (gerçekçi kütle/sürtünme fiziğiyle) ve 3 renkli hedef bölge zemini.
3. **Faz 2 — Robot Modeli (URDF/Xacro + Gazebo Sensörleri & Fiziği):** Şartname ölçülerinde diferansiyel sürüş robotu, pasif caster, sabit pasif U-itici, $z=0.25\,\text{m}$ 2D LiDAR, RGB kamera, diff_drive eklentisi (`max_vel` 0.8 / 1.5), `ros_gz_bridge`, TF2 ve RViz doğrulaması.
4. **Faz 3 — SLAM Toolbox ile Haritalama:** Teleop ile arenayı tara, duvar keskinliği & loop closure doğrula, haritayı kaydet (`arena_map.yaml` + `.pgm`).
5. **Faz 4 — Nav2 & AMCL Kurulumu:** Kayıtlı harita ile `map_server` + AMCL lokalizasyonu, robot footprint + itici dahil costmap/inflation ayarı, iki geçitten güvenle geçen `NavigateToPose` testi.
6. **Faz 5 — Kamera Algılama (Perception — OpenCV):** `/camera/image_raw` üzerinden HSV renk segmentasyonu ile Kırmızı/Yeşil/Mavi küp tespiti, görüntü merkezi hatası (bearing/offset) ve mesafe/alan kestirimi.
7. **Faz 6 — Otonom Görev FSM & Kontrollü Küp İtme:** Kurtarmalı (`RECOVER`) FSM: `APPROACH_PRE_PUSH` (Nav2) → `VISUAL_ALIGN` (kamera + PID yönelim) → `ENGAGE_CUBE` (düşük hızda iticiye alma) → `PUSH_TO_TARGET` (geçit waypoint'leri / Nav2 + yavaş kontrollü sürüş) → `RELEASE_AND_BACKOUT` → sonraki küp.
8. **Faz 7 — Dayanıklılık Testleri, Kanıt Toplama & Teslim Paketi:** 10 ardışık tam koşu testi (8 dk altında %100 başarı hedefi), `README.md`, Teknik Rapor PDF, Sunum ve 5–10 dk Unlisted YouTube videosu.

