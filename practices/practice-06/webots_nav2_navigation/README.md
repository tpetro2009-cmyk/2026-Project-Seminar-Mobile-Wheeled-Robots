# Practice 06 — Навигация TurtleBot3 с ROS 2 Nav2 и Webots

## 1. Описание проекта

В работе реализована навигация робота TurtleBot3 Burger в симуляторе Webots с использованием ROS 2 Jazzy и Nav2. Робот движется по заранее известной карте с двумя препятствиями, форма которых соответствует цифрам варианта. Четыре целевые позы передаются навигационному стеку одним действием `NavigateThroughPoses`.

Для оценки движения используется Ground Truth, получаемый от Webots Supervisor. Для каждого запуска сохраняются траектория робота, журнал запуска, время достижения контрольных точек и события столкновений.

## 2. Среда и карта

- ROS 2: Jazzy.
- Webots: R2025a.
- Робот: TurtleBot3 Burger.
- Мир: `worlds/home.wbt`.
- Карта: `maps/home.yaml` и `maps/home.pgm`.
- Размер арены: 6 × 6 м.
- Разрешение карты: 0,01 м/пиксель.
- Начальное положение робота: `(1.5, 0.5)`, ориентация `90°`.

В мире находятся два препятствия `OBSTACLE_10` и `OBSTACLE_01`. Для них используются PROTO-файлы из каталога `protos/`.

Параметры карты из `maps/home.yaml`:

```yaml
image: home.pgm
mode: trinary
resolution: 0.01
origin: [-3.01, -3.01, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

## 3. Зависимости

Для сборки и запуска необходимы:

- ROS 2 Jazzy;
- Webots R2025a;
- `webots_ros2_driver` и `webots_ros2_control`;
- ROS 2 Control: `controller_manager`, `diff_drive_controller`, `joint_state_broadcaster`;
- Nav2: map server, AMCL, planner server, controller server, behavior server, BT navigator и lifecycle manager;
- плагины Nav2: NavFn, Rotation Shim Controller, DWB и DWB critics;
- ROS-пакеты и интерфейсы `rclpy`, `tf2_ros`, `geometry_msgs`, `nav2_msgs`, `lifecycle_msgs`, `std_msgs`;
- Python-библиотеки `numpy`, `matplotlib`, `PyYAML` и `Pillow`.

Также должны быть доступны команды `colcon` и `ros2`.

## 4. Сборка

Из корня рабочего пространства:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/practices_ws
colcon build --symlink-install --packages-select webots_nav2_navigation
source install/setup.bash
```

Если Webots установлен не в стандартном каталоге, перед запуском задайте переменную окружения `WEBOTS_HOME` в соответствии с фактическим путём установки.

## 5. Запуск симуляции и навигации

Для ручного запуска мира, робота, Ground Truth и Nav2:

```bash
source /opt/ros/jazzy/setup.bash
source ~/practices_ws/install/setup.bash
ros2 launch webots_nav2_navigation navigation.launch.py
```

Основной launch-файл запускает Webots, контроллеры робота, публикацию состояния робота, Ground Truth Supervisor и Nav2. Запуск локализации выполняется до запуска навигационного lifecycle manager, чтобы AMCL успел начать публиковать трансформацию `map → odom`.

Проверить состояния основных lifecycle-узлов можно командами:

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /behavior_server
ros2 lifecycle get /bt_navigator
```

Проверить сервер действия:

```bash
ros2 action info /navigate_through_poses
```

## 6. Конфигурация Nav2

В проекте используются следующие основные компоненты Nav2:

- `map_server` — публикация известной карты;
- `amcl` — локализация робота на карте;
- `planner_server` — построение глобального пути;
- `controller_server` — вычисление управляющих команд;
- `behavior_server` — восстановительные поведения;
- `bt_navigator` — выполнение дерева поведения и действия `NavigateThroughPoses`;
- lifecycle manager для локализации и lifecycle manager для навигации.

Глобальный планировщик — **NavFn** (`nav2_navfn_planner::NavfnPlanner`).

В качестве контроллера используется **Rotation Shim Controller**, внутри которого работает **DWB Local Planner** (`dwb_core::DWBLocalPlanner`). Для DWB настроены критики траектории, включая `RotateToGoal`, `Oscillation`, `BaseObstacle`, `GoalAlign`, `PathAlign`, `PathDist` и `GoalDist`.

Для выполнения маршрута используется дерево поведения:

`behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml`

В `RemovePassedGoals` используется радиус `0.25` м.

В запуск не включены `smoother_server`, `route_server`, `docking_server`, `waypoint_follower`, `collision_monitor` и `velocity_smoother`.

Параметр `enable_stamped_cmd_vel` включён для `controller_server` и `behavior_server`. Благодаря этому Nav2 публикует `geometry_msgs/msg/TwistStamped`, который принимает `diff_drive_controller` в ROS 2 Jazzy.

Основные файлы конфигурации:

- `config/nav2_params.yaml` — параметры Nav2;
- `config/ros2_control.yaml` — параметры ROS 2 Control;
- `launch/navigation.launch.py` — запуск симуляции и навигации;
- `launch/nav2_navigation.launch.py` — запуск узлов Nav2.

## 7. Маршрут и критерии эксперимента

Начальная поза робота:

- `(1.5, 0.5)`.

Целевые точки передаются одним действием `NavigateThroughPoses` в следующем порядке:

| Точка | X, м | Y, м |
|---|---:|---:|
| WP1 | 1.5 | 1.8 |
| WP2 | 0.8 | 2.0 |
| WP3 | -1.2 | 1.8 |
| WP4 — финиш | -1.5 | -0.8 |

Контрольная точка считается достигнутой, когда Ground Truth-положение робота входит в радиус 0,25 м от неё. Точки учитываются последовательно: следующая точка регистрируется только после предыдущей.

Для всех запусков используются одинаковые мир, карта, начальное положение, целевые позы и параметры Nav2. Каждый запуск выполняется в новой сессии симуляции.

Максимальное время навигации — 180 секунд симуляционного времени от отправки действия.

Эксперимент считается успешным, если одновременно выполнены условия:

1. Ground Truth последовательно зарегистрировал достижение всех четырёх точек.
2. Действие Nav2 завершилось со статусом `SUCCEEDED`.
3. Расстояние до финальной точки не превышает 0,25 м.
4. Не зарегистрировано столкновений с препятствиями.
5. Не превышен лимит времени.

Ground Truth и события столкновений публикуются Supervisor-контроллером. Контакты с полом не учитываются как столкновения с препятствиями.

## 8. Проведение серии экспериментов

Количество запусков задаётся константой `RUNS` в `webots_nav2_navigation/run_experiments.py`. Для итоговой серии установлено `RUNS = 5`.

Запустить серию:

```bash
source /opt/ros/jazzy/setup.bash
source ~/practices_ws/install/setup.bash
ros2 run webots_nav2_navigation run_experiments
```

Скрипт автоматически запускает отдельную симуляцию для каждого эксперимента, ожидает готовности Nav2, отправляет один маршрут `NavigateThroughPoses`, записывает Ground Truth-траекторию и сохраняет итоговый статус.

## 9. Результаты пяти запусков

| Запуск | WP1, с | WP2, с | WP3, с | WP4, с | Время навигации, с | Финальное отклонение, м | Статус | Столкновения |
|---:|---:|---:|---:|---:|---:|---:|---|---:|
| 1 | 5.824 | 9.472 | 20.256 | 34.432 | 35.424 | 0.144 | Успех | 0 |
| 2 | 5.888 | 10.016 | 20.896 | 35.232 | 35.936 | 0.164 | Успех | 0 |
| 3 | 5.792 | 9.376 | 20.192 | 34.528 | 35.200 | 0.164 | Успех | 0 |
| 4 | 5.856 | 9.632 | 20.480 | 34.624 | 35.392 | 0.161 | Успех | 0 |
| 5 | 5.888 | 9.920 | 20.736 | 34.720 | 35.648 | 0.147 | Успех | 0 |
| **Среднее** | **5.850** | **9.683** | **20.512** | **34.707** | **35.520** | **0.156** | **5/5** | **0** |

Все пять экспериментов завершились успешно. В каждом запуске робот последовательно достиг всех четырёх целевых точек. Nav2 вернул статус `SUCCEEDED`, столкновений не зарегистрировано.

Среднее полное время навигации составило 35.520 секунды. Время отдельных запусков находилось в диапазоне от 35.200 до 35.936 секунды.

Среднее отклонение от финальной целевой точки составило 0.156 м, что меньше допустимого радиуса 0.25 м.

## 10. График траекторий

График пяти Ground Truth-траекторий строится на фоне карты `home.pgm` с использованием параметров из `home.yaml`. На графике отображаются начальная позиция, четыре пронумерованные целевые точки, прямолинейные отрезки между целями и траектории всех пяти запусков.

Построить график:

```bash
source /opt/ros/jazzy/setup.bash
source ~/practices_ws/install/setup.bash
ros2 run webots_nav2_navigation plot_results
```

Результат сохраняется в:

```text
results/trajectories.png
```

## 11. Результаты экспериментов
Каталог results/ содержит:

experiments_summary.csv — сводная таблица пяти запусков;

run_01_trajectory.csv … run_05_trajectory.csv — Ground Truth-траектории;

run_01_launch.log … run_05_launch.log — журналы запусков Nav2 и Webots;

trajectories.png — общий график пяти траекторий на карте.

В CSV-файлах траекторий сохраняются симуляционное время, координаты и ориентация Ground Truth, индекс текущей целевой точки и число зарегистрированных столкновений.

## 12. Структура пакета

```text
webots_nav2_navigation/
├── behavior_trees/
├── config/
├── launch/
├── maps/
├── protos/
├── resource/
├── results/
├── rviz/
├── urdf/
├── webots_nav2_navigation/
│   ├── experiment_recorder.py
│   ├── ground_truth.py
│   ├── plot_results.py
│   ├── run_experiments.py
│   └── trajectory_publisher.py
├── worlds/
├── package.xml
├── setup.py
└── README.md
```