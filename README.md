# Курсовий проєкт: автономна навігація БПЛА (варіант 34)

Дисципліна «Програмно-апаратне забезпечення систем рухомих об'єктів», варіант 34:
маршрут **R06**, алгоритм **B** (A*, діагональна евристика, 8 сусідів, вага 1,0),
базовий безпечний відступ **0,7 м**, базова гранична швидкість **0,8 м/с**, досліджуваний параметр –
**безпечний відступ** (0,6 / 0,7 / 0,8 м), допуск досягнення точки 0,20 м, згладжування шляху до
припинення змін.

Gazebo Sim (світ maze) + ArduPilot SITL + ROS 2 Humble + slam_toolbox; усі польоти виконуються лише
в симуляції.

## Вимоги

- Ubuntu 22.04 (працює й у WSL2), ROS 2 Humble, Gazebo Garden 7.x
- робочий простір `ardupilot_gz`, зібраний у `~/ardu_ws` (інше розташування: `export ARDU_WS=/шлях/до/ws`)
- `sudo apt install ros-humble-slam-toolbox`
- Python: `pip install pytest pytest-cov pyyaml numpy matplotlib`

## Складання

    scripts/build.sh          # colcon build пакета uav_nav у цьому репозиторії
    source scripts/env.sh     # оточення ROS 2 + ardupilot_gz + цей пакет

## Запуск

    scripts/start_sim.sh [--headless]            # Gazebo + SITL + DDS, очікування, поки EKF почне використовувати GPS
    scripts/run_mission.sh T2 [--rviz]           # один сценарій на запущеній симуляції
    scripts/stop_all.sh                          # зупинка вузлів і симуляції

Один експеримент зі свіжою симуляцією (однакові початкові умови) і вся програма випробувань:

    scripts/run_experiment.sh T4 --headless --margin 0.7
    scripts/run_all_experiments.sh --headless   # T1..T4, T6, T5, T5O, потім tools/analyze_runs.py

Параметри `run_mission.sh`: `--margin M`, `--speed V`, `--sign ±1`, `--obstacle X Y` (поставити першу
перешкоду сценарію в інше місце, наприклад, яке назве керівник), `--seed N` (повторити випадкове місце
динамічної перешкоди T6), `--name NAME`, `--rviz`.
Перешкоду можна додати й вручну в будь-який момент: `scripts/spawn_obstacle.sh box1 3.0 0.5`.

Кожен запуск записує каталог `runs/<назва>/`: `events.jsonl`, `telemetry.csv`, `plans.jsonl`, `map.npz`,
`params.json`, `launch.log` і `summary.json` (показники таблиці 7).
`python3 tools/analyze_runs.py --prefix <префікс назви>` будує таблиці `results.md|csv` і графіки.

### Сценарії (`config/scenarios.yaml`, таблиця 5)

| Код | Опис |
|---|---|
| T1 | перевірка готовності тем, сервісів і TF (вузол `system_check`), без польоту |
| T2 | повний маршрут без додаткової перешкоди |
| T3 | статична перешкода на першій ділянці, створена до зльоту |
| T4 | динамічна перешкода на запланованому шляху, створена через 1,5 с після початку першої ділянки |
| T5 | маршрут T2 з безпечним відступом 0,6 / 0,7 / 0,8 м |
| T5O | маршрут T3 (статична перешкода) з безпечним відступом 0,6 / 0,7 / 0,8 м |
| T6 | демонстраційний політ 2: статична перешкода до зльоту + динамічна у випадковому місці на шляху під час польоту |

Динамічна перешкода T6 ставиться у випадкову точку на 2,5–5 м попереду на поточному шляху. Точка
приймається, лише якщо вона далеко від дрона й контрольних точок, не торкається стіни чи
неспостереженої області і дрон може її обійти (шлях до цілі з доданою перешкодою існує й довший не
більше ніж на 6 м); інакше вибирається інша точка (`uav_core/scenario.py: choose_on_path`).

### Точки маршруту та стіни

Формули (3)–(4) застосовуються буквально: `x_target = x0 - Δx`, `y_target = y0 - Δy`
(`offset_sign: 1.0`). За вказівкою керівника точки таблиці 9, що лежать на стіні, зміщено до польоту,
а похибка вимірюється до зміщеної точки. Корекції зберігаються в `config/routes.yaml` поруч із
табличними значеннями й записуються в `events.jsonl`:

| Точка | Таблиця 9 | Використано | Причина |
|---|---|---|---|
| P2 | (-7,8; 0,1) | (-8,0; 0,1) | 0,7 м від стіни x = -7, на межі безпечного відступу |
| P5 | (-4,0; -0,5) | (-5,0; -0,5) | всередині стіни x = -4; зміщено в бік, звідки підлітає дрон |

`tools/offline_maze_check.py` перевіряє досяжність кожної точки для обох знаків зміщення й трьох
досліджуваних значень відступу.

## Тести

    python3 -m pytest --cov=uav_core --cov-report=term-missing

Тести покривають незалежне від ROS ядро `uav_core` (планувальник, сітку, обробку шляху, закон руху,
автомат станів місії, перевірки безпеки, сценарії, показники). `pytest.ini` вимикає плагіни
launch_testing з ROS 2, несумісні з pytest >= 8.

## Структура

| Шлях | Вміст |
|---|---|
| `uav_core/` | логіка без ROS: `planner` (сімейство A*, таблиця 10), `grid` (OccupancyGrid, розширення перешкод), `path_tools` (згладжування), `route_planning` (одна ділянка + статистика), `follower` (закон руху), `mission_logic` (автомат станів), `safety`, `scenario`, `metrics`, `run_summary`, `config` |
| `uav_nav/` | вузли ROS 2: `mission_manager`, `planner`, `path_follower`, `safety_monitor`, `mission_logger`, `scenario_runner`, `system_check` |
| `launch/` | `sim.launch.py` (лабіринт + iris з 2D LiDAR), `mission.launch.py` (slam_toolbox + вузли) |
| `config/` | `params.yaml` (усі параметри), `routes.yaml`, `scenarios.yaml`, `slam_toolbox.yaml` |
| `scripts/` | складання, запуск, зупинка, експерименти, створення перешкод |
| `tools/` | `offline_maze_check.py` (планування на maze.sdf без ROS), `analyze_runs.py` (таблиці, графіки) |
| `tests/` | модульні тести |

## Теми проєкту

| Тема | Тип | Від → до |
|---|---|---|
| `/uav/mission/state` | `std_msgs/String` (JSON) | mission_manager → усі |
| `/uav/goal` | `geometry_msgs/PointStamped` (z = номер точки) | mission_manager → planner |
| `/uav/path` | `nav_msgs/Path` (порожній = скасування) | planner → path_follower |
| `/uav/planner/stats` | `std_msgs/String` (JSON) | planner → mission_manager, logger |
| `/uav/safety` | `std_msgs/String` (JSON) | safety_monitor → mission_manager, logger |
| `/uav/events` | `std_msgs/String` (JSON) | усі → logger |
| `/ap/v1/cmd_vel` | `geometry_msgs/TwistStamped`, кадр `map` | path_follower → ArduPilot |

## Джерела

- ArduPilot ROS 2 / ardupilot_gz: https://ardupilot.org/dev/docs/ros2.html
- slam_toolbox: https://github.com/SteveMacenski/slam_toolbox
