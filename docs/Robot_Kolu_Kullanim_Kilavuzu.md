# Robot Kolu · Kullanım ve tanıtım kılavuzu

**4 Aralık 2026 · SolidWorks, Gazebo Harmonic, ROS 2 Jazzy ve MoveIt 2**

Bu kılavuz Ubuntu VM’yi açmaktan robotu tanıtmaya kadar ilerler. Projenin geçmişi ve teknik kararları [Proje Hafızası](Robot_Kolu_Proje_Hafizasi.md) dosyasındadır.

**GitHub kopyasıyla başladıysan** Bölüm 2’deki bağımlılıkları kur, kaynakları [depo README’sindeki Git kurulum komutlarıyla](../README.md#git-kopyasından-kurulum) yerleştir ve Bölüm 3’e geç. Aşağıdaki `unzip` komutları devir arşivleriyle kurulum içindir.

## 1. Bu projeyle neler yapabilirsin?

| Özellik | Nereden kullanılır? | Gösterilebilen sonuç |
| --- | --- | --- |
| CAD montajını inceleme | SolidWorks | Altı eklem ve iki çene. Konfigürasyonla 44 mm açık, 4 mm kapalı |
| Kolun planlı hareketi | RViz, `mode:=plan` | Hedef seçme, yörünge önizleme ve Gazebo’da çalıştırma |
| Canlı Kartezyen sürüş | `robot_panel --apply` | Taban eksenlerinde X/Y/Z hareketi, eklem açıları ve çene açıklığı |
| Tekillik davranışı | Servo önizleme | Yavaşlama, durma ve normal pozda komut üretmeye dönme |
| Küpü alıp bırakma | `kup_yaklas.py --cycle --apply` | Yaklaşma, 30 mm kaldırma, 60 mm taşıma, bırakma ve ölçüm |
| Değişken başlangıç | `kup_yaklas.py --random-test --apply` | Küp ve kol farklı konumdayken ölçümden planlama |
| Poz öğretme | RViz ve `poz_ogret.py` | Gerçekleşmiş pozu kaydetme, çene adımı ekleme, JSON’a kaydetme ve oynatma |
| Öğretme sırasında çene ayarı | `poz_ogret.py` içindeki **Canlı ayar** | 4–44 mm hedef, sürgü ve ölçülen açıklık. En son sürüm için canlı VM denemesi bekliyor |

## 2. Kurulum ve dosya aktarımı

### Mevcut VMware oturumu

Ubuntu’yu aç. `~/Robot_Gazebo_WS/install/setup.bash` mevcutsa ve güncel paketler kuruluysa derleme gerekmiyor. Yeni Python betiklerini ev klasörüne kopyala ve Bölüm 3’ten başla.

Devir arşivini Windows’ta aç. Örnekte PowerShell, dosyaların bulunduğu klasörde çalışıyor. `ubuntu-ros2` daha önce yapılandırılmış SSH takma adıdır. Aynı dosyaları VMware dosya aktarımıyla Ubuntu’nun **Ev** klasörüne de koyabilirsin.

```powershell
scp .\Robot_Gazebo_WS.zip .\Robot_MoveIt.zip .\kup_sahnesi.py .\kup_yaklas.py .\poz_ogret.py ubuntu-ros2:./
```

SolidWorks montajı gösterilecekse bilgisayarda `Robot_Kolu.zip` dosyasını ayrı bir klasöre çıkar. Bütün `.SLDPRT` parçalarıyla birlikte `Robot_Kolu.SLDASM` dosyasını aç. ConfigurationManager’da `Cene_Acik_44_mm` ve `Cene_Kapali_4_mm` arasında geçiş yapabilirsin.

### Boş bir Ubuntu 24.04 VM’de ilk kurulum

Önce ROS 2 Jazzy paket kaynağını ayarla ve Jazzy Desktop’ı kur. Kaynak ayarları resmi kurulum sayfasındadır. [ROS 2 Jazzy Ubuntu kurulumu](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

Ubuntu terminalinde proje bağımlılıklarını kur.

```bash
sudo apt update
sudo apt install unzip python3-colcon-common-extensions python3-tk \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-robot-state-publisher ros-jazzy-xacro \
  ros-jazzy-moveit ros-jazzy-moveit-servo
```

ZIP’ler ev klasöründeyken sırayla çıkar ve derle. `unzip -o` ilgili paket dosyalarının üzerine yazar. Kaynakta kendi değişikliklerin varsa güncellemeden önce sakla.

```bash
unzip -o ~/Robot_Gazebo_WS.zip -d ~
cd ~/Robot_Gazebo_WS
unzip -o ~/Robot_MoveIt.zip -d src
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot_kolu_gazebo robot_kolu_moveit
source install/setup.bash
```

```bash
ros2 pkg executables robot_kolu_gazebo
ros2 pkg executables robot_kolu_moveit
```

Listede `robot_kolu_demo`, `servo_jog`, `servo_guard` ve `robot_panel` bulunmalı. `kup_sahnesi.py`, `kup_yaklas.py` ve `poz_ogret.py` ev klasöründe doğrudan `python3` ile çalışır. Özellikle `poz_ogret.py` ile `kup_yaklas.py` aynı klasörde olmalı.

## 3. Gazebo ve MoveIt’i aç

Bu örnekte üç Ubuntu terminali kullanılacak. Tüm ROS terminallerinde alan numarası **37**. Gazebo’ya doğrudan bağlanan komutlarda bölüm adı **robotkolutest37**.

### Terminal 1 · Gazebo

```bash
cd ~/Robot_Gazebo_WS
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=37
export GZ_PARTITION=robotkolutest37
QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 \
  ros2 launch robot_kolu_gazebo gazebo.launch.py
```

Robot göründüğünde terminali açık bırak. Açılış pozunda taban sabit, çene yaklaşık 44 mm açıktır.

### Terminal 2 · MoveIt ve RViz

```bash
cd ~/Robot_Gazebo_WS
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=37
export GZ_PARTITION=robotkolutest37
ros2 control list_controllers
```

`joint_state_broadcaster`, `arm_controller` ve `gripper_controller` satırları `active` olmalı. Ardından aynı terminalde çalıştır.

```bash
QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 \
  ros2 launch robot_kolu_moveit planning.launch.py mode:=plan
```

### Terminal 3 · Demo ve tanılama

```bash
cd ~/Robot_Gazebo_WS
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=37
export GZ_PARTITION=robotkolutest37
```

Bu terminali aşağıdaki `ros2` ve `python3` komutları için kullan. Bir komutta hata çıkarsa bağımlı adımlara geçmeden önce çıktıyı değerlendir.

## 4. Tanıtımda izlenecek sıra

### A. Planlanan hareketi göster

1. RViz’de **MotionPlanning → Planning** sekmesini aç.
2. **Planning Group** olarak `arm`, **Start State** olarak `<current>`, **Goal State** olarak `kontrol_pozu` seç.
3. **Plan**’a bas. Önizlemeyi göster, sonra **Execute**’a bas ve Gazebo’daki hareketi göster.
4. **Goal State** olarak `baslangic` seç ve planlayıp çalıştır. Küp demosunu bu pozdan başlat.

Kısa anlatım örneği:

> Altı eksenli robotu SolidWorks’te tasarladım ve Gazebo’da simüle ettim. MoveIt önce bir yol hesaplıyor. Onayladığımda ROS 2 kontrolcüleri bu yolu eklemlere gönderiyor. Uç nokta ve çene hareketlerini geri bildirimden ölçebiliyorum.

### B. Küpü alıp bırak

Kol başlangıç pozunda ve çene 44 mm açıkken, **Terminal 3**’te sahneyi kur. Bu komutu bir Gazebo oturumunda bir kez çalıştır. Gazebo’da gri tabla ve mavi küp, MoveIt sahnesinde bunların çarpışma geometrileri oluşur.

```bash
python3 ~/kup_sahnesi.py
python3 ~/kup_yaklas.py --cycle --apply
```

Akış yaklaşma, kavrama, kaldırma, taşıma ve bırakmayı gösterir. Nominal örnekte küp 30 mm yükselir ve 60 mm yana taşınır. Son mesaj `Al-bırak döngüsü doğrulandı.` olur. Açık çene yükselirken küpün tabla üzerinde kaldığı ayrıca ölçülür.

### C. Sabit koordinat yerine ölçülen konumdan çalıştır

Başarılı çevrimden sonra aynı sahnede şu komutu ver. Küpü yeniden eklemene gerek yok.

```bash
python3 ~/kup_yaklas.py --random-test --apply
```

Betik kolu farklı bir başlangıç pozuna götürür, küpü tabla üzerinde farklı bir noktaya yerleştirir, gerçek konumu okur ve yeniden planlar. Küpün açısı bu testte sabittir.

```bash
python3 ~/kup_yaklas.py --adaptive --apply
```

`--adaptive` sahnedeki mevcut konumları kullanır. Küp tabla üzerinde, eksenlere paralel ve kenardan yeterince uzakta olmalı. Çene başlangıçta açık olmalı. Kolun sahneye göre erişimi ve yol geçerliliği kontrol edilir.

## 5. Özellikleri tek tek kullan

### Küp çevrimini aşamalı çalıştır

Taze sahnede ve başlangıç pozunda şu sırayı kullan. Her `--apply` satırını bir önceki plan başarılıysa çalıştır. Sonraki aşamaya geçmeden terminalde ölçülen konumu kontrol et.

```bash
python3 ~/kup_yaklas.py
python3 ~/kup_yaklas.py --apply

python3 ~/kup_yaklas.py --grasp
python3 ~/kup_yaklas.py --grasp --apply

python3 ~/kup_yaklas.py --lift
python3 ~/kup_yaklas.py --lift --apply

python3 ~/kup_yaklas.py --place
python3 ~/kup_yaklas.py --place --apply
```

`--apply` içermeyen çağrılar kolu hareket ettirmeden ilgili aşamayı planlar. Kaldırma simülasyonda ölçülür. MoveIt, taşınan küpü çarpışma hesabına katar. Küp fiziksel olarak çeneyi takip etmezse çevrim durur.

### Poz öğret, çene adımı ekle ve oynat

Gazebo ve MoveIt **`mode:=plan`** açıkken Terminal 3’te çalıştır.

```bash
python3 ~/poz_ogret.py
```

1. RViz’de renkli uç nokta hedefini fareyle sürükle. **Plan & Execute** ile kolu oraya götür. Hareket bitince panelde bir ad girip **Poz kaydet**’e bas.
2. İkinci hedef için tekrar et. Geçişlerde **Planlı poz**, kısa bir dikey yaklaşma veya iniş için **Düz hat pozu** seçebilirsin.
3. Çene adımı için **Hedef çene açıklığı** alanına 4–44 mm arasında bir değer gir. Sayıyı yazınca `Enter`’a basabilir, okları veya sürgüyü kullanabilirsin. **Canlı ayar**, fiziksel simülasyondaki çeneyi hareket ettirir. **Ölçülen** alanı iki eklemden hesaplanan açıklıktır. Canlı ayar kapalıysa **Uygula** ile hedefi bir kez çalıştır.
4. **Açıklığı kaydet**, hedefi ve **Parçayı tut** seçimini sıraya ekler. Boş çeneyi açmak için `44`, ara açıklık için örneğin `36` gir. 30 mm küpün kavrama pozunda **Parçayı tut** ile `28` mm hedefi girilebilir. Temas olduğunda ölçülen açıklık yaklaşık 30 mm kalır. Bırakma pozunda **Parçayı tut** seçimini kaldır ve örneğin `40` veya `44` mm kaydet.
5. **Dosyaya kaydet** ile `.json` programını sakla. **Dosya aç** ile yükle. **Sırayı oynat** ile sıradaki her poz güncel konumdan yeniden planlanır. **Durdur** veya `Esc` ile oynatmayı kesebilirsin.

İlk denemede küpten uzakta iki poz ile `36 mm` ve `44 mm` çene adımlarını kullan. Bir küp hareketini tekrar oynatmadan önce küpü öğrettiğin alma konumuna getir. Öğretilen pozlar kayıt anındaki eklem açılarına bağlıdır. Küp rastgele taşınacaksa bir üstteki uyarlanan betiği kullan.

### Canlı Kartezyen kol sürüşü

Öğretme panelini kapat ve **Terminal 2**’de çalışan MoveIt/RViz oturumunu `Ctrl+C` ile durdur. Gazebo’yu açık bırak. Aynı terminalde Servo’yu aç.

```bash
ros2 launch robot_kolu_moveit planning.launch.py mode:=servo rviz:=false
```

**Terminal 3**’te önce kısa bir test, ardından istersen paneli aç.

```bash
ros2 run robot_kolu_moveit servo_jog x- --apply
ros2 run robot_kolu_moveit robot_panel --apply
```

Panelde **Servo’ya bağlan** düğmesine bas. X/Y/Z düğmelerini kısa süre basılı tut. Düğmeyi bırakınca sürüş komutu kesilir. **Durdur** ve `Esc` panel komutlarını keser. Servo yavaşlama veya durma uyarıları panelde görünür. Poz öğretmeye dönmek için Terminal 2’de Servo’yu durdurup Bölüm 3’teki `mode:=plan` komutunu kullan.

### Sadece çene testi

Çene boşken ve diğer komut veren pencereler dururken **Terminal 3**’te çalıştır.

```bash
ros2 run robot_kolu_gazebo robot_kolu_demo --gripper-only
```

Üç kez `4.0 mm → 44.0 mm` ve `Three gripper cycles verified.` beklenir. Gazebo yeni açıldıysa ve tabla henüz eklenmediyse `ros2 run robot_kolu_gazebo robot_kolu_demo` ile altı eklemi ve çeneyi birlikte deneyebilirsin.

## 6. Terminalden izleme ve sorun giderme

```bash
ros2 control list_controllers
ros2 topic echo /joint_states --once
timeout 6s ros2 run tf2_ros tf2_echo base_link tool0
```

Canlı Servo oturumunda, gerektiğinde kaynağı görmek için:

```bash
ros2 topic echo /servo_node/status --once
ros2 topic info /arm_controller/joint_trajectory --verbose
```

| Belirti | Uygulanacak adım |
| --- | --- |
| `install/setup.bash: No such file` | `cd ~/Robot_Gazebo_WS` yap. Önce `source /opt/ros/jazzy/setup.bash`, ardından Bölüm 2’deki `colcon build` komutu |
| Gazebo penceresi yanıp sönüyor | Bölüm 3’teki yazılımsal OpenGL komutunu kullan. Alternatif olarak Gazebo’yu durdurup `QT_QPA_PLATFORM=xcb ros2 launch robot_kolu_gazebo gazebo.launch.py render_engine:=ogre` ile aç |
| `Controller already loaded` | Önceki Gazebo başlatıcısını durdur. Terminallerde ayrı ve ortak bir ROS alanı ile Gazebo bölümü kullanarak yeniden aç |
| Sadece önizleme geliyor | `mode:=servo_preview` çalışırken kol yerinde kalır. Canlı sürüş için Terminal 2’yi `mode:=servo` ile, paneli `--apply` ile aç |
| RViz Plan yapıyor ama Execute gri | Önce geçerli bir plan oluştuğunu ve `mode:=plan` kullanıldığını kontrol et |
| `Tekillik nedeniyle durdu` | Yön düğmesini bırak. Servo’yu durdur, RViz’i planlama modunda aç ve geçerli bir yolla `baslangic` pozuna dön |
| Çene küpte 4 mm’ye inmiyor | Küp kavramasında 4 mm tam kapalı hedefi yerine öğretilen uygun açıklığı ve **Parçayı tut** seçeneğini kullan |
| Python’da `No module named tkinter` | `sudo apt install python3-tk` |
| Python’da `No module named kup_yaklas` | `poz_ogret.py` ile `kup_yaklas.py` dosyalarını aynı klasöre koy |
| Küp MoveIt sahnesinde görünmüyor | `mode:=plan` oturumunu aç, `ROS_DOMAIN_ID` ve `GZ_PARTITION` değerlerini doğrula. Yeni Gazebo sahnesinde `kup_sahnesi.py` ile kur |

### İsteğe bağlı tekillik gösterimi

Bu test **tabla ve küp eklenmemiş Gazebo simülasyonunda** yapılır. Terminal 2’de MoveIt’i `mode:=servo_preview rviz:=false` ile aç. Aşağıdaki eklem komutu test pozunu doğrudan simülasyonda kurar. Ardından verilen `servo_jog` komutu önizleme kanalında kalır.

```bash
test_pozu() {
  ros2 action send_goal /arm_controller/follow_joint_trajectory \
    control_msgs/action/FollowJointTrajectory \
    "{trajectory: {joint_names: [j1_base, j2_shoulder, j3_elbow, j4_wrist_roll, j5_wrist_pitch, j6_tool_roll], points: [{positions: [0.119, $1, 0.208, 0.100, -0.148, 0.101], time_from_start: {sec: 5}}]}}"
}
```

Her `test_pozu` sonrasında hedef `SUCCEEDED` olursa bir sonraki komutu ver. İlk jogda `Servo [1]`, ikincide `Servo [2]` beklenir. İkincinin çıkış kodu `1`, duruş bildiriminin parçasıdır. Son poz ve jog, normal çalışmaya dönüşü gösterir.

```bash
test_pozu 0.460
ros2 run robot_kolu_moveit servo_jog y+
test_pozu 0.560
ros2 run robot_kolu_moveit servo_jog y+
test_pozu -0.111
ros2 run robot_kolu_moveit servo_jog y+
```

## 7. Oturumu kapat

Öğretme veya sürüş panelindeki programı durdur. Öğretme sırasını saklamak istiyorsan JSON olarak kaydet. Paneli kapat, Terminal 2’de MoveIt’i `Ctrl+C` ile durdur, ardından Terminal 1’de Gazebo’yu kapat. Yeni Gazebo oturumu sahneyi başlangıçta yeniden oluşturur.
