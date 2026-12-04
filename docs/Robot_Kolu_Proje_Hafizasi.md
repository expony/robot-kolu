# Robot Kolu · Proje hafızası

Bu dosya 4 Aralık 2026 itibarıyla projeyi başka bir ChatGPT/Codex hesabında veya başka bir bilgisayarda devralmak için hazırlanmıştır. Çalıştırma ve tanıtım sırası [Kullanım Kılavuzu](Robot_Kolu_Kullanim_Kilavuzu.md) içindedir.

GitHub kopyasında kaynaklar `cad/`, `ros_ws/src/` ve `scripts/` klasörlerindedir. Aşağıdaki ZIP isimleri ilk devir paketindeki dağıtım dosyalarını anlatır. [Git kopyasının dosya haritası](../README.md#depo-yapısı)

## Yeni oturuma aktarım

1. `Robot_Kolu_Devir.zip` dosyasını aç. Proje hafızasını ve üzerinde çalışılacak kaynak dosyaları yeni sohbete ekle. Kod üzerinde çalışılacaksa arşivleri bir çalışma klasörüne çıkarıp o klasörü Codex’te aç.
2. Yeni oturuma şu notu ver:

   > Bu robot kolu projesine devam ediyorum. Eklediğim `Robot_Kolu_Proje_Hafizasi.md` dosyasını ve ilgili kaynakları oku. Son doğrulanan durum ile yalnızca yerelde test edilen işleri ayır. Mevcut çalışan akışları koru. Bir sonraki isteğimi bunun üzerinden ele al.

3. Ubuntu ortamı ayrı bir VMware sanal makinesindeydi. Son kullanıcı VM bağlantısı üzerinden işlem yapılmasını istemedi. Oturumlar ve testler Ubuntu terminalinden kullanıcı tarafından çalıştırıldı. Yeni ortamda erişim ve çalıştırma şeklini kullanıcıyla netleştir.

## Amaç ve güncel durum

Endüstriyel kol görünümünden esinlenen altı eksenli bir SolidWorks montajı ve paralel çene tasarlandı. CAD modelinden kinematik model, Gazebo Harmonic simülasyonu, ROS 2 Jazzy kontrol ağı ve MoveIt 2 planlaması oluşturuldu. Son durumda elle Kartezyen sürüş, planlı hareket, küp al-bırak, değişken başlangıç konumlarından al-bırak ve poz öğretme prototipi bulunuyor.

Ortam Windows üzerinde SolidWorks ve VMware, VM’de Ubuntu 24.04 LTS, ROS 2 Jazzy ve Gazebo Harmonic. Ubuntu colcon çalışma alanı `~/Robot_Gazebo_WS`. Son başarılı oturumlarda `ROS_DOMAIN_ID=37` ve `GZ_PARTITION=robotkolutest37` kullanıldı.

| Bileşen | Teslim dosyası | Güncel durum |
| --- | --- | --- |
| SolidWorks | `Robot_Kolu.zip` | Yerel montaj ve dokuz `.SLDPRT` parçası |
| CAD kinematiği | `Robot_Kinematik/robot_kolu.urdf`, `Robot_Kinematik/kinematik-kontrol.mjs` | Analitik Jacobian ve sayısal karşılaştırma |
| Gazebo ve kontrolcüler | `Robot_Gazebo_WS.zip` | `robot_kolu_gazebo` 0.1.1, arşivde `Robot_Gazebo_WS/src/` altında |
| MoveIt, RViz, Servo ve sürüş paneli | `Robot_MoveIt.zip` | `robot_kolu_moveit` 0.3.3, arşivde `robot_kolu_moveit/` altında |
| Küp ve tabla | `kup_sahnesi.py` | Çalışan Gazebo dünyası ve MoveIt sahnesi için kurulum |
| Al-bırak | `kup_yaklas.py` | Tekil aşamalar, tam çevrim, ölçülen konuma göre uyarlanan çevrim ve rastgele başlangıç testi |
| Poz öğretme | `poz_ogret.py` | Tk paneli. `kup_yaklas.py` ile aynı dizinde bulunur |
| Görsel | `Robot_Kolu.png` | SolidWorks tasarımını tanıtmak için görsel |

## Başlangıçtan bugüne yapılanlar

### 1. SolidWorks ve kinematik

- Yaklaşık Ø340 mm tabanlı, altı dönel eklemli bir montaj çizildi. Taban, omuz, üst kol, ön kol, bilek, tutucu gövdesi ve iki çene ayrı parçalardır.
- Montajın `Cene_Acik_44_mm` ve `Cene_Kapali_4_mm` konfigürasyonları ölçüldü. İki durumda da çene merkezi aynı kaldı ve son montaj kontrolünde çenelerde girişim görülmedi. Montajı açarken bütün parçaları aynı klasörde tut.
- URDF, montajdaki eklem eksenleri ve ofsetlerden oluşturuldu. `j1_base` ekseninin başlangıcı `0 0 0.072` m olarak düzeltildi. Uç nokta `tool0`, taban çerçevesi `base_link`. Nominal sıfır pozunda uç noktası yaklaşık `[0.382, -0.098, 0.367]` m.
- İleri kinematik ve analitik Jacobian sayısal türevle karşılaştırıldı. Diğer eklemler sıfırdayken bir eklem taramasında dirsek yaklaşık −78,8° civarında bir tekillik bulundu. Bu, tüm çalışma hacminin tarandığı anlamına gelmez. Çevrim içi Servo eşikleri kendi Jacobian hesabına dayanır.

### 2. Gazebo ve ROS 2

- `robot_lab` dünyasında zemine sabit robot, yaklaşık ataletler ve modele uygun çarpışma gövdeleri kullanılıyor. `gz_ros2_control`, `robot_state_publisher` ve `/clock` köprüsü Gazebo başlatıcısından açılıyor.
- `joint_state_broadcaster`, `arm_controller` ve `gripper_controller` etkin. Kol kontrolcüsünde altı eklem var. Çene kontrolcüsü `left_jaw` eklemini komutluyor, `right_jaw` URDF’de onu taklit ediyor. Nominal çene sürgüsü 0–20 mm, toplam açıklık 44–4 mm. Açıklık iki eklemin geri bildiriminden hesaplanıyor.
- Fizik motorunda çene 20 mm mekanik uç sınırında takıldı. Açma isteğine rağmen ölçülen hata 20 mm kaldı. Gazebo’ya özel Xacro payı iki uca 1 mm eklendi. Nominal komutlar aynı kaldı. Düzeltmeden sonra üç kez 4,0 → 44,0 mm aç-kapa, eklem geri bildirimiyle VM’de doğrulandı.
- VMware görüntü titremesi yazılımsal OpenGL ile giderildi. Bir oturumda eski bir süreçle çakışma belirtisi olarak `Controller already loaded` görüldü. Ayrı ROS alanı ve Gazebo bölümüyle yeniden başlatmak işe yaradı.

### 3. MoveIt, Servo ve ilk sürüş paneli

- RViz’den `Plan → Execute` ile Gazebo’daki kolun hedefe ulaştığı görüldü. `arm` için `baslangic` ve `kontrol_pozu`, `gripper` için `acik_44_mm` ve `kapali_4_mm` tanımlı. Planlama boru hattı OMPL, ters kinematik KDL.
- `planning.launch.py` üç modda çalışır. `plan` RViz ve normal plan çalıştırma, `servo_preview` yalnızca önizleme yörüngeleri, `servo` Gazebo’da korumalı Kartezyen sürüş. Bir Gazebo oturumu için tek MoveIt başlatıcısı çalıştır.
- Servo’da tekilliğe yaklaşırken yavaşlama (`Servo [1]`), durma (`Servo [2]`) ve normal poza döndükten sonra toparlanma (`Servo [0]`) önizlemede doğrulandı. Aynı uyarı elle sürüş sırasında da görüldü. Varsayılan eşikler 17 ve 30. Tekillik kilidinden çıkış için Servo oturumunu durdurup RViz planlama modunda `baslangic` pozuna plan yapılabildi.
- 4 mm çene açıklığı, MoveIt’te iki parmağın yakınlığından dolayı kolu gereksiz yavaşlatıyordu. Nominal strok boyunca 4 mm ayrık olduğu doğrulanan `left_finger`–`right_finger` çifti SRDF’de istisna yapıldı. Diğer bağlantı çiftleri kendi matrisine tabi.
- Kısa jog sırasında Gazebo’da beklenmedik dirsek hareketi görüldü. Sürüşte Servo artık `/servo_node/trajectory_candidate` konusuna yazar. `servo_guard` adayı ölçülen eklemlerle karşılaştırır, 0,06 rad üzerindeki sapmayı engeller ve küçük adımın orta ve son durumunu `/check_state_validity` ile denetler. Uygun adımları `/arm_controller/joint_trajectory` konusuna gönderir. Bir engelleme, oturum yeniden başlatılana kadar sürüşü kilitler. KDL’yi kaldırma denemesi Jazzy’de Kartezyen komutu geçersiz kıldı. 0.3.3 sürümünde KDL geri eklendi ve koruyucu düğüm kaldı.
- Son sürüşte terminalden yaklaşık −7 mm X hareketi ölçüldü. Uç nokta hareketten sonra sabit kaldı ve dirsek yaklaşık −0,78° değişti. Kullanıcı aynı X+/X− testinin ve çene aç-kapa işleminin `robot_panel --apply` penceresinden de çalıştığını bildirdi.

### 4. Küp alma, taşıma ve bırakma

- `kup_sahnesi.py`, `kup_test_tabla` ve 30 mm’lik `kup_test_parca` nesnelerini Gazebo ile MoveIt sahnesine ekliyor. Varsayılan küp merkezi `[0.382, -0.098, 0.315]` m. Gazebo ve MoveIt sahnesi ayrı tutulduğundan bu eşleme gereklidir.
- `kup_yaklas.py` yaklaşmayı `[0.382, -0.098, 0.347]` m ve kavrama inişini `[0.382, -0.098, 0.325]` m hedefine planladı. Her iki konum Gazebo eklem verisinden doğrulandı. Çene temas sonrası 30,0 mm okudu.
- Küpün Gazebo’da fiziksel kavramayla yükseldiği `0.315 → 0.345` m ölçümüyle doğrulandı. MoveIt, kaldırılan parçayı çarpışma hesabı için `tool0` üzerinde taşınan nesne olarak tutar. Gazebo’da küp fiziksel temasla taşınır.
- Küp 60 mm yana taşındı ve `[0.382, -0.038, 0.315]` m konumuna bırakıldı. Çene 44 mm açıldı. Kol geri çekildikten sonra küpün durduğu doğrulandı. Ayrı aşamalar ve `--cycle --apply` ile tek komutlu çevrim VM’de çalıştı.
- `--adaptive --apply` mevcut kol eklemlerini ve küpün Gazebo’daki konumunu okuyarak yeni bir yaklaşma planlıyor. `--random-test --apply` önce kolu farklı bir başlangıç pozuna, küpü aynı tabla üzerinde farklı bir noktaya alıyor ve uyarlanan çevrimi çalıştırıyor. Kullanıcı bu testin tamamlandığını bildirdi. Küp ilk uygulamada tabla eksenlerine paralel. Algı konumu Gazebo’dan okunuyor.

### 5. Poz öğretme ve çene ayarı

- `poz_ogret.py` ayrı bir Tk penceresidir ve `kup_yaklas.py` yanında çalışır. Kullanıcı RViz’de fareyle hedef işaretçisini sürükler, **Plan & Execute** ile kolu götürür ve panelde **Poz kaydet**’e basar. Öğretilen veri Gazebo’dan ölçülen eklem açılarıdır.
- Sıra, planlı poz ve düz hat pozu adımlarını destekler. Çene adımı 4–44 mm arasında seçilen açıklığı ve **Parçayı tut** kipini kaydeder. Program JSON olarak saklanır ve tekrar açılır. Eski `open`, `close`, `cube` adımları da okunur. Oynatmada pozlar güncel ölçümden yeniden planlanır. **Durdur** ve `Esc` aktif hedef için iptal isteği gönderir.
- İlk pencerenin açıldığı, poz ve açık çene adımlarının listeye eklendiği VM ekranında görüldü. Küp aradayken boş çeneyi 4 mm’ye kapatma, beklenen hedefe ulaşamadığı için iptal oldu ve o eski sürümde adım listeye eklenmedi. Bu ayrım yeni sürümde milimetre hedefi ve **Parçayı tut** seçeneğiyle açık hale getirildi.
- En son sürümde canlı sürgü, sayı okları, **Uygula**, ayrı **Ölçülen** açıklık ve hareket vermeden adım ekleyen **Açıklığı kaydet** var. Son canlı ayar sürümünün mantığı, hızlı değişiklikleri birleştirme ve kayıt ayrımı yerelde denendi. Bu sürümün VM’de çalıştığına veya kaydedilen öğretme programının baştan sona oynatıldığına dair son sohbet çıktısı yok.

## Devralan için teknik harita

- Kol sırası `j1_base`, `j2_shoulder`, `j3_elbow`, `j4_wrist_roll`, `j5_wrist_pitch`, `j6_tool_roll`. Çene eklemleri `left_jaw`, `right_jaw`. Açı radyan, mesafe metre. Panel kullanıcıya derece ve milimetre gösterir.
- Ölçüm konuları `/joint_states` ve `/clock`. Uç nokta doğrulaması `tf2_echo base_link tool0`. Çene açıklığı mm cinsinden `44 - 1000 × (left_jaw + right_jaw)`.
- Planlama çağrıları `/compute_fk`, `/compute_ik`, `/compute_cartesian_path`, `/plan_kinematic_path`, `/get_planning_scene`, `/apply_planning_scene`. Yörünge eylemleri `/execute_trajectory` ile iki eklem kontrolcüsünün `follow_joint_trajectory` eylemleridir.
- Servo tanılama konuları `/servo_node/status`, `/servo_node/preview_trajectory`, `/servo_node/trajectory_candidate` ve `/robot_kolu/servo_guard`.
- `robot_panel` genel canlı kol sürüşü içindir. `poz_ogret.py` poz ve çene programı kaydetmek içindir, MoveIt `mode:=plan` bekler. İki hareket yöntemi arasında geçerken çalışan MoveIt oturumunu tek tut.

## Bilinen sınırlar ve kaldığımız yer

- Çalışan sistem bir simülasyon prototipi. Fiziksel kol üretilmedi. Motor, redüktör, sürücü, enkoder, fiziksel emniyet devresi ve taşıma kapasitesi sahada doğrulanmadı. Paneldeki durdurma ROS eylemini iptal eder.
- Gazebo’daki rastgele yerleştirme, ölçülen konuma göre planlamayı gösteriyor. Kamerayla parça tespiti, taban/kamera kalibrasyonu, rastgele yönelim ve tüm çalışma hacmi kapsaması henüz yok.
- Gazebo’daki genel nesneler ve zemin MoveIt’e kendiliğinden eşlenmez. Küp betiği tanımlı iki nesne için bunu açıkça yapar. Fizik ve çarpışma geometrileri yaklaşıktır. Kısa adım denetimi örneklenen durumları kontrol eder.
- Son açık doğrulama, yeni **Canlı ayar** ile çene hedefini örneğin 44’ten 36 mm’ye düşürüp ölçülen açıklığı izlemek. Sonrasında iki poz ve bir çene adımını JSON’a kaydedip yükleyerek tam öğretme oynatmasını VM’de doğrula.
