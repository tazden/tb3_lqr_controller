# TurtleBot3 + ROS 2 Humble: LQR управление в Gazebo (Ubuntu 22.04)

Репозиторий содержит **воспроизводимую** ROS 2 (Humble) симуляцию TurtleBot3 (Gazebo Classic) и пакет с **LQR-регулятором**, который ведёт робота из текущей позы в заданную целевую позицию.

- ОС: **Ubuntu 22.04**
- ROS 2: **Humble Hawksbill**
- Симуляция: **TurtleBot3 Gazebo** (turtlebot3_simulations / turtlebot3_gazebo)
- Управление: `/cmd_vel` (geometry_msgs/Twist) по одометрии `/odom` (nav_msgs/Odometry)

---

## 1) Зависимости

### Установите ROS 2 Humble
Если ROS 2 ещё не установлен — поставьте *ROS 2 Humble Desktop* по официальным инструкциям.

### Установите TurtleBot3 симуляцию (выберите один из вариантов)

**Вариант A (самый простой, через apt):**
```bash
sudo apt update
sudo apt install -y \
  ros-humble-turtlebot3 \
  ros-humble-turtlebot3-simulations
```

**Вариант B (как в e-Manual ROBOTIS, из исходников):**
```bash
mkdir -p ~/turtlebot3_ws/src
cd ~/turtlebot3_ws/src
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_simulations.git
cd ~/turtlebot3_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

> Если вы выбрали **Вариант B** (сборка `turtlebot3_simulations` из исходников), то перед сборкой/запуском этого репозитория
> нужно также источить их оверлей:
> ```bash
> source ~/turtlebot3_ws/install/setup.bash
> ```
> (или добавьте это в `~/.bashrc`).

> В e-Manual также приведены стандартные команды запуска миров:
> `ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py` и др.

---

## 2) Клонирование и сборка

 Клонирование и сборка

```bash
# 1) Клонируйте репозиторий
git clone <ВАШ_GITHUB_URL_ЭТОГО_РЕПОЗИТОРИЯ> tb3_lqr_ws
cd tb3_lqr_ws

# 2) Установите зависимости пакета через rosdep (рекомендуется)
sudo rosdep init 2>/dev/null || true
rosdep update
rosdep install --from-paths src -y --ignore-src

# 3) Соберите
source /opt/ros/humble/setup.bash
colcon build --symlink-install

# 4) Подключите окружение
source install/setup.bash
```

---

## 3) Запуск

### 3.1 Стандартный запуск (мир TurtleBot3 World + LQR узел)
```bash
ros2 launch tb3_lqr_controller lqr_sim.launch.py
```

По умолчанию цель: `x=2.0, y=0.0, yaw=0.0` (в системе координат мира Gazebo).

### 3.2 Запуск с другой целью
```bash
ros2 launch tb3_lqr_controller lqr_sim.launch.py goal_x:=1.5 goal_y:=1.0 goal_yaw:=1.57
```

### 3.3 Выбор модели TurtleBot3 (burger/waffle/waffle_pi)
```bash
ros2 launch tb3_lqr_controller lqr_sim.launch.py tb3_model:=burger
```

---

## 4) Как работает LQR в этом проекте (коротко)

Мы используем кинематическую модель уницикла:

- состояние: **x, y, θ**
- управление: **v, ω**

Чтобы применять LQR к нелинейной системе, на каждом шаге мы:

1. строим **простую опорную траекторию** (прямой отрезок к цели, со скоростным профилем и замедлением у цели);
2. **линеаризуем** модель вокруг текущего опорного состояния/управления;
3. дискретизуем (Euler);
4. решаем дискретное уравнение Риккати (итеративно) и получаем матрицу усилений **K**;
5. формируем команду: `u = u_ref - K * e`, где `e` — ошибка по позе относительно опоры.

Когда робот попадает в радиус `pos_tolerance`, движение по позиции останавливается, и (опционально) включается доводка по `yaw` вращением на месте.

---

## 5) Параметры

Основные параметры задаются в `src/tb3_lqr_controller/config/lqr_params.yaml`
и/или через аргументы launch.

- `goal_x, goal_y, goal_yaw` — целевая поза
- `v_max, w_max` — ограничения
- `Q_diag, R_diag` — веса LQR
- `slowdown_dist` — расстояние, где включается замедление
- `pos_tolerance, yaw_tolerance` — критерии окончания
- `use_goal_yaw` — доводить ли ориентацию к `goal_yaw`
- `odom_topic, cmd_vel_topic` — если в вашей симуляции используются namespace/другие имена

---

## 6) Структура репозитория

```
tb3_lqr_ws/
  src/
    tb3_lqr_controller/
      tb3_lqr_controller/
        lqr_controller.py
        utils.py
      launch/
        lqr_sim.launch.py
      config/
        lqr_params.yaml
      package.xml
      setup.py
      setup.cfg
```

---

## 7) Проверка (что должен увидеть преподаватель)

1. Gazebo запускается с TurtleBot3 в мире `turtlebot3_world`.
2. Узел `tb3_lqr_controller` начинает публиковать `/cmd_vel`.
3. Робот движется к цели и останавливается (и, при необходимости, доворачивается по yaw).

---

## 8) Troubleshooting

- **Gazebo не стартует / долго грузится**: убедитесь, что установлены `ros-humble-turtlebot3-simulations` и запускаете на машине с аппаратным ускорением графики (или попробуйте headless режим Gazebo).
- **Не двигается робот**: проверьте топики:
  ```bash
  ros2 topic list
  ros2 topic echo /odom
  ros2 topic echo /cmd_vel
  ```
  Если топики в namespace, укажите `odom_topic` / `cmd_vel_topic` в параметрах.

---

## Лицензия
MIT, см. `LICENSE`.
