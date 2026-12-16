# Курсовий проєкт — варіант 46

Автономна навігація БПЛА в симуляційному середовищі.
Маршрут R04, алгоритм Дейкстри.

## 1. Системні вимоги

- Ubuntu 22.04 LTS
- Python 3.10
- ROS 2 Humble
- Gazebo Sim 8
- ArduPilot SITL
- Cartographer SLAM
- RViz 2
- Colcon
- Pytest

Перед складанням необхідно встановити та налаштувати
ROS 2, Gazebo, ArduPilot SITL і Cartographer.

За замовчуванням використовуються робочі середовища:

- ~/ardu_ws
- ~/course_simple_ws

Проєкт розміщується в каталозі
~/course_simple_ws/src/fpv_course46.

Шляхи до робочих середовищ можна змінити
через змінні ARDU_WS та COURSE_WS.

## 2. Складання

Копіювання конфігурації Cartographer:

```bash
cp ~/course_simple_ws/src/fpv_course46/config/cartographer.lua \
~/ardu_ws/src/ardupilot_ros/ardupilot_cartographer/config/cartographer.lua
```

Складання Cartographer:

```bash
source /opt/ros/humble/setup.bash

cd ~/ardu_ws
colcon build --packages-select ardupilot_cartographer --symlink-install
source install/setup.bash
```

Складання пакета курсового проєкту:

```bash
source /opt/ros/humble/setup.bash
source ~/ardu_ws/install/setup.bash

cd ~/course_simple_ws
colcon build --packages-select fpv_course46 --symlink-install
source install/setup.bash
```

Надання прав виконання скриптам:

```bash
cd ~/course_simple_ws/src/fpv_course46
chmod +x scripts/*.sh
```

## 3. Запуск

Усі команди запуску виконуються з кореневого
каталогу проєкту в окремих терміналах.

### Термінал 1 — Gazebo та ArduPilot SITL

```bash
cd ~/course_simple_ws/src/fpv_course46
./scripts/start_sim.sh
```

### Термінал 2 — Cartographer

```bash
cd ~/course_simple_ws/src/fpv_course46
./scripts/start_slam.sh
```

### Термінал 3 — основна програма

```bash
cd ~/course_simple_ws/src/fpv_course46
./scripts/start_test.sh
```

Після запуску програма автоматично виконує зліт,
планування маршруту, проходження контрольних точок,
перепланування за необхідності та посадку.

Основні параметри маршруту, швидкості, допусків
і тайм-аутів зберігаються у config/variant46.json.

Конфігурація Cartographer зберігається
у config/cartographer.lua.

## 4. Зупинка

Після завершення місії та посадки дрона
необхідно послідовно зупинити процеси:

1. Основна програма — Ctrl+C у терміналі 3,
   якщо процес ще працює.
2. Cartographer — Ctrl+C у терміналі 2.
3. Gazebo та ArduPilot SITL — Ctrl+C у терміналі 1.

## 5. Перевірка працездатності

Підготовка середовища:

```bash
source /opt/ros/humble/setup.bash
source ~/ardu_ws/install/setup.bash
source ~/course_simple_ws/install/setup.bash

cd ~/course_simple_ws/src/fpv_course46
```

Перевірка вузлів і топіків ROS 2:

```bash
ros2 node list
ros2 topic list
```

Перевірка надходження даних LiDAR:

```bash
ros2 topic hz /scan
```

Перевірка затримки даних LiDAR:

```bash
ros2 topic delay /scan
```

Перевірка карти зайнятості:

```bash
ros2 topic echo /map --once --field info
```

Перевірка синтаксису програмного коду:

```bash
python3 -m compileall -q fpv_course46
```

### Автоматизовані тести

У каталозі test/ містяться автоматизовані тести
алгоритму планування, побудови маршруту,
оброблення даних LiDAR та метрик траєкторії.

Запуск усіх тестів однією командою:

```bash
python3 -m pytest test/ -q
```

### Перевірка результатів місії

Результати автоматично зберігаються
в каталозі results/.

Перегляд останнього результату:

```bash
cat "$(ls -t results/waypoints_*.json | head -1)"
```

Критерії успішного виконання:

- Досягнуто всі 5 контрольних точок.
- Похибка досягнення цілей не перевищує 0,2 м.
- Виконано автоматичну посадку.
- final_state: FINISHED.
- success: True.

## 6. Використані джерела

- Методичні вказівки до виконання курсового проєкту.
- Наданий навчальний програмний проєкт.
- Документація ROS 2:
  https://docs.ros.org/en/humble/
- Документація ArduPilot:
  https://ardupilot.org/dev/
- Репозиторій ArduPilot ROS:
  https://github.com/ArduPilot/ardupilot_ros
- Документація Gazebo:
  https://gazebosim.org/docs/
- Документація Cartographer:
  https://google-cartographer-ros.readthedocs.io/
