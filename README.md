# Robot Kolu

SolidWorks’te tasarlanmış altı eksenli robot kolunun Gazebo Harmonic, ROS 2 Jazzy ve MoveIt 2 ile çalışan simülasyon prototipi.

![SolidWorks robot kolu](assets/Robot_Kolu.png)

- RViz’de yörünge planlama ve Gazebo’da çalıştırma
- MoveIt Servo ile X/Y/Z sürüşü, tekillik uyarıları ve yörünge denetimi
- İki çeneli tutucu ve 4–44 mm ayarlanabilir açıklık
- Sabit ve değişken başlangıç konumlarından küp al-bırak
- Ölçülen pozları ve çene adımlarını JSON programı olarak kaydeden öğretme paneli

## Depo yapısı

| Yol | İçerik |
| --- | --- |
| [`cad/SolidWorks`](cad/SolidWorks) | Montaj ve SolidWorks parçaları |
| [`cad/kinematik`](cad/kinematik) | URDF ve Jacobian doğrulaması |
| [`ros_ws/src`](ros_ws/src) | Gazebo modeli, MoveIt ayarları ve kontrol panelleri |
| [`scripts`](scripts) | Küp sahnesi, al-bırak ve poz öğretme betikleri |
| [`docs`](docs) | Proje hafızası ve kullanım kılavuzu |

## Git kopyasından kurulum

Ubuntu 24.04 ve ROS 2 Jazzy kullan. ROS bağımlılıklarını [kılavuzun kurulum bölümünden](docs/Robot_Kolu_Kullanim_Kilavuzu.md#2-kurulum-ve-dosya-aktarımı) yükle. Daha sonra **Git deposunun kökünde** çalıştır:

```bash
mkdir -p ~/Robot_Gazebo_WS/src
cp -a ros_ws/src/. ~/Robot_Gazebo_WS/src/
cp scripts/kup_sahnesi.py scripts/kup_yaklas.py scripts/poz_ogret.py ~/
cd ~/Robot_Gazebo_WS
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot_kolu_gazebo robot_kolu_moveit
source install/setup.bash
```

Gazebo, MoveIt ve demo terminallerini [kılavuzun 3. bölümünden](docs/Robot_Kolu_Kullanim_Kilavuzu.md#3-gazebo-ve-moveiti-aç) aç. Gösterim sırası [4. bölümde](docs/Robot_Kolu_Kullanim_Kilavuzu.md#4-tanıtımda-izlenecek-sıra). Tanımlı sahnede tam çevrim için:

```bash
python3 ~/kup_sahnesi.py
python3 ~/kup_yaklas.py --cycle --apply
```

## Doğrulama durumu

VM’de planlı hareket, Servo jog, 4–44 mm çene döngüleri, küpü fiziksel olarak kaldırma, sabit ve rastgele başlangıçlı tam al-bırak tamamlandı. Öğretme panelinin son canlı çene sürgüsü ve kaydedilen bir programın tam oynatılması için VM doğrulaması bekliyor. [Proje hafızası](docs/Robot_Kolu_Proje_Hafizasi.md)

Bu çalışma bir simülasyon prototipidir. Fiziksel robot ve donanım emniyeti doğrulaması proje kapsamındaki sonraki aşamalardır.
