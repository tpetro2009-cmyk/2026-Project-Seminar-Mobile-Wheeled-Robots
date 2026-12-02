import nbformat as nbf
from pathlib import Path

notebook = nbf.v4.new_notebook()
cells = []

cells.append(nbf.v4.new_markdown_cell(r"""
# Practice 5 — SLAM analysis

## Цель работы

Сравнить качество SLAM и колесной одометрии TurtleBot3 в Webots
при четырёх экспериментальных конфигурациях:

1. Шум энкодеров 0.0, стандартные параметры SLAM.
2. Шум энкодеров 0.02, стандартные параметры SLAM.
3. Шум энкодеров 0.1, стандартные параметры SLAM.
4. Шум энкодеров 0.0, настроенные параметры SLAM.

Ground Truth используется только для оценки результатов.
Он не участвует в управлении роботом и построении SLAM-карты.

Все координаты траекторий приводятся к общей системе координат
посредством одного фиксированного начального преобразования.
"""))

cells.append(nbf.v4.new_code_cell(r"""
from pathlib import Path
from collections import defaultdict

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import rosbag2_py
import yaml

from PIL import Image
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry, OccupancyGrid
from tf2_msgs.msg import TFMessage

BASE = Path.cwd().parent if Path.cwd().name == 'analysis' else Path.cwd()

BAG_CONFIG = {
    'Noise 0.0 — standard': 'test_noise_0_run2',
    'Noise 0.02 — standard': 'test_noise_002',
    'Noise 0.1 — standard': 'test_noise_01',
    'Noise 0.0 — tuned': 'test_noise_0_tuned',
}

REFERENCE_YAML = BASE / 'maps' / 'home.yaml'

print('Рабочая директория:', BASE)
print('Bag-файлы:')
for label, name in BAG_CONFIG.items():
    path = BASE / 'bags' / name
    print(f'  {label}: {path.exists()}')
"""))

cells.append(nbf.v4.new_markdown_cell(r"""
## 1. Извлечение данных из rosbag

Извлекаются:

- Ground Truth: `map → base_link_gt`;
- SLAM: `map → odom` и `odom → base_link`;
- колесная одометрия: `/odom`;
- последняя опубликованная карта: `/map`.

Для SLAM поза робота рассчитывается композицией двух преобразований TF.
"""))

cells.append(nbf.v4.new_code_cell(r"""
def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def quaternion_yaw(q):
    return np.arctan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def transform_to_pose(transform):
    p = transform.transform.translation
    q = transform.transform.rotation
    return np.array([p.x, p.y, quaternion_yaw(q)], dtype=float)


def read_bag(bag_path):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(
            uri=str(bag_path),
            storage_id='mcap'
        ),
        rosbag2_py.ConverterOptions('', '')
    )

    data = {
        'gt': [],
        'map_odom': [],
        'odom_base': [],
        'odom_msg': [],
        'last_map': None,
    }

    while reader.has_next():
        topic, raw, _ = reader.read_next()

        if topic == '/odom':
            msg = deserialize_message(raw, Odometry)
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            data['odom_msg'].append((
                stamp_seconds(msg.header.stamp),
                p.x, p.y, quaternion_yaw(q)
            ))

        elif topic == '/tf':
            msg = deserialize_message(raw, TFMessage)

            for tr in msg.transforms:
                pair = (tr.header.frame_id, tr.child_frame_id)
                stamp = stamp_seconds(tr.header.stamp)
                pose = transform_to_pose(tr)

                if pair == ('map', 'base_link_gt'):
                    data['gt'].append((stamp, *pose))

                elif pair == ('map', 'odom'):
                    data['map_odom'].append((stamp, *pose))

                elif pair == ('odom', 'base_link'):
                    data['odom_base'].append((stamp, *pose))

        elif topic == '/map':
            data['last_map'] = deserialize_message(raw, OccupancyGrid)

    for key in ('gt', 'map_odom', 'odom_base', 'odom_msg'):
        data[key] = np.asarray(data[key], dtype=float)
        if len(data[key]):
            data[key] = data[key][np.argsort(data[key][:, 0])]

    if data['last_map'] is None:
        raise RuntimeError(f'В bag {bag_path} отсутствует /map')

    return data


experiments = {}

for label, bag_name in BAG_CONFIG.items():
    print('Чтение:', label)
    experiments[label] = read_bag(BASE / 'bags' / bag_name)

print('Все четыре bag-файла прочитаны.')
"""))

cells.append(nbf.v4.new_markdown_cell(r"""
## 2. Синхронизация траекторий

Временные метки источников различаются. Поэтому используется
линейная интерполяция координат и интерполяция развёрнутого угла.

Экстраполяция за пределами временного диапазона источника не выполняется.

Начальное выравнивание определяется один раз по первой общей временной
точке и остаётся неизменным на протяжении всего эксперимента.
"""))

cells.append(nbf.v4.new_code_cell(r"""
def interpolate_pose(series, times):
    series = np.asarray(series)
    if len(series) < 2:
        raise ValueError('Недостаточно измерений для интерполяции')

    t = series[:, 0]
    x = np.interp(times, t, series[:, 1])
    y = np.interp(times, t, series[:, 2])

    yaw_unwrapped = np.unwrap(series[:, 3])
    yaw = np.interp(times, t, yaw_unwrapped)

    return np.column_stack((x, y, yaw))


def compose_poses(a, b):
    # T_map_odom * T_odom_base
    x = a[:, 0] + np.cos(a[:, 2]) * b[:, 0] - np.sin(a[:, 2]) * b[:, 1]
    y = a[:, 1] + np.sin(a[:, 2]) * b[:, 0] + np.cos(a[:, 2]) * b[:, 1]
    yaw = a[:, 2] + b[:, 2]
    return np.column_stack((x, y, yaw))


def wrap_angle(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def align_to_ground_truth(poses, gt_initial):
    # Одно фиксированное начальное преобразование SE(2).
    # Оценочная траектория в начальный момент совмещается с GT.
    x0, y0, yaw0 = poses[0]
    gx, gy, gyaw = gt_initial

    delta = gyaw - yaw0
    c, s = np.cos(delta), np.sin(delta)

    x = gx + c * (poses[:, 0] - x0) - s * (poses[:, 1] - y0)
    y = gy + s * (poses[:, 0] - x0) + c * (poses[:, 1] - y0)
    yaw = poses[:, 2] + delta

    return np.column_stack((x, y, yaw))


def prepare_experiment(data):
    gt = data['gt']
    odom = data['odom_msg']
    mo = data['map_odom']
    ob = data['odom_base']

    if min(map(len, (gt, odom, mo, ob))) < 2:
        raise ValueError('В одном из источников недостаточно данных')

    start = max(
        gt[0, 0], odom[0, 0], mo[0, 0], ob[0, 0]
    )
    end = min(
        gt[-1, 0], odom[-1, 0], mo[-1, 0], ob[-1, 0]
    )

    times = gt[(gt[:, 0] >= start) & (gt[:, 0] <= end), 0]

    gt_pose = interpolate_pose(gt, times)
    odom_pose = interpolate_pose(odom, times)

    mo_pose = interpolate_pose(mo, times)
    ob_pose = interpolate_pose(ob, times)
    slam_pose = compose_poses(mo_pose, ob_pose)

    odom_aligned = align_to_ground_truth(odom_pose, gt_pose[0])
    slam_aligned = align_to_ground_truth(slam_pose, gt_pose[0])

    return {
        'time': times,
        'gt': gt_pose,
        'odom': odom_aligned,
        'slam': slam_aligned,
        'slam_raw': slam_pose,
        'start': start,
        'end': end,
    }


for label, data in experiments.items():
    experiments[label]['trajectory'] = prepare_experiment(data)

print('Траектории синхронизированы.')
"""))

cells.append(nbf.v4.new_markdown_cell(r"""
## 3. Ошибки траекторий и RMSE

Ошибка положения — евклидово расстояние между оценкой и Ground Truth.

Ошибка угла — абсолютная минимальная угловая разность в радианах.
"""))

cells.append(nbf.v4.new_code_cell(r"""
def calculate_errors(reference, estimate):
    position = np.linalg.norm(
        estimate[:, :2] - reference[:, :2],
        axis=1
    )
    yaw = np.abs(wrap_angle(estimate[:, 2] - reference[:, 2]))
    return position, yaw


summary_rows = []
error_series = {}

for label, data in experiments.items():
    tr = data['trajectory']

    slam_pos, slam_yaw = calculate_errors(tr['gt'], tr['slam'])
    odom_pos, odom_yaw = calculate_errors(tr['gt'], tr['odom'])

    error_series[label] = {
        'slam_position': slam_pos,
        'slam_yaw': slam_yaw,
        'odom_position': odom_pos,
        'odom_yaw': odom_yaw,
    }

    summary_rows.append({
        'Experiment': label,
        'SLAM position RMSE (m)': np.sqrt(np.mean(slam_pos ** 2)),
        'Odometry position RMSE (m)': np.sqrt(np.mean(odom_pos ** 2)),
        'SLAM yaw RMSE (deg)': np.degrees(np.sqrt(np.mean(slam_yaw ** 2))),
        'Odometry yaw RMSE (deg)': np.degrees(np.sqrt(np.mean(odom_yaw ** 2))),
        'SLAM mean position error (m)': np.mean(slam_pos),
        'Odometry mean position error (m)': np.mean(odom_pos),
    })

metrics_table = pd.DataFrame(summary_rows)
display(metrics_table.round(4))
"""))

cells.append(nbf.v4.new_markdown_cell(r"""
## 4. Ошибки замыкания кругов

Ожидаемое время одного круга рассчитывается по заданной угловой
скорости 0.08 рад/с:

\[
T = \frac{2\pi}{0.08}
\]

В окрестности каждого ожидаемого завершения круга выбирается момент,
когда Ground Truth ближе всего к начальной позиции.

Замыкание траектории — расстояние от оценки робота в этот момент
до его собственной начальной позиции после фиксированного выравнивания.
"""))

cells.append(nbf.v4.new_code_cell(r"""
ANGULAR_SPEED = 0.08
EXPECTED_PERIOD = 2 * np.pi / ANGULAR_SPEED

closure_rows = []
lap_details = {}

for label, data in experiments.items():
    tr = data['trajectory']
    times = tr['time']
    gt = tr['gt']
    initial_xy = gt[0, :2]

    lap_details[label] = []

    for lap in range(1, 5):
        expected_time = times[0] + lap * EXPECTED_PERIOD
        half_window = EXPECTED_PERIOD * 0.25

        mask = (
            (times >= expected_time - half_window) &
            (times <= expected_time + half_window)
        )

        indices = np.where(mask)[0]
        if len(indices) == 0:
            print(f'{label}: нет данных для круга {lap}')
            continue

        distances = np.linalg.norm(
            gt[indices, :2] - initial_xy,
            axis=1
        )
        idx = indices[np.argmin(distances)]

        gt_closure = np.linalg.norm(gt[idx, :2] - initial_xy)
        slam_closure = np.linalg.norm(
            tr['slam'][idx, :2] - tr['slam'][0, :2]
        )
        odom_closure = np.linalg.norm(
            tr['odom'][idx, :2] - tr['odom'][0, :2]
        )

        row = {
            'Experiment': label,
            'Lap': lap,
            'Time (s)': times[idx],
            'GT distance from start (m)': gt_closure,
            'SLAM closure error (m)': slam_closure,
            'Odometry closure error (m)': odom_closure,
        }
        closure_rows.append(row)
        lap_details[label].append(idx)

closure_table = pd.DataFrame(closure_rows)
display(closure_table.round(4))
"""))

cells.append(nbf.v4.new_markdown_cell(r"""
## 5. Графики траекторий и ошибок
"""))

cells.append(nbf.v4.new_code_cell(r"""
fig, axes = plt.subplots(2, 2, figsize=(14, 11))

for ax, (label, data) in zip(axes.flat, experiments.items()):
    tr = data['trajectory']

    ax.plot(tr['gt'][:, 0], tr['gt'][:, 1], label='Ground Truth')
    ax.plot(tr['odom'][:, 0], tr['odom'][:, 1], label='Odometry')
    ax.plot(tr['slam'][:, 0], tr['slam'][:, 1], label='SLAM')

    ax.set_title(label)
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.axis('equal')
    ax.grid(True)
    ax.legend()

plt.tight_layout()
plt.show()


fig, axes = plt.subplots(2, 2, figsize=(14, 9))

for ax, (label, errors) in zip(axes.flat, error_series.items()):
    tr = experiments[label]['trajectory']
    t = tr['time'] - tr['time'][0]

    ax.plot(t, errors['slam_position'], label='SLAM')
    ax.plot(t, errors['odom_position'], label='Odometry')
    ax.set_title(label)
    ax.set_xlabel('Time from start (s)')
    ax.set_ylabel('Position error (m)')
    ax.grid(True)
    ax.legend()

plt.tight_layout()
plt.show()


fig, axes = plt.subplots(2, 2, figsize=(14, 9))

for ax, (label, errors) in zip(axes.flat, error_series.items()):
    tr = experiments[label]['trajectory']
    t = tr['time'] - tr['time'][0]

    ax.plot(t, np.degrees(errors['slam_yaw']), label='SLAM')
    ax.plot(t, np.degrees(errors['odom_yaw']), label='Odometry')
    ax.set_title(label)
    ax.set_xlabel('Time from start (s)')
    ax.set_ylabel('Yaw error (degrees)')
    ax.grid(True)
    ax.legend()

plt.tight_layout()
plt.show()
"""))

cells.append(nbf.v4.new_markdown_cell(r"""
## 6. Сравнение итоговых карт

Эталонная карта преобразуется в классификацию:

- occupied — вероятность занятости не меньше `occupied_thresh`;
- free — вероятность занятости не больше `free_thresh`;
- unknown — промежуточные значения.

Для SLAM:

- occupied — значение OccupancyGrid не меньше 65;
- free — значение не больше 25;
- unknown — остальные значения, включая -1.

Карты сравниваются в координатах эталонной карты.
Учитываются разрешение, начало координат и ориентация обеих сеток.

Coverage — доля известных ячеек SLAM в области эталонной карты.
IoU рассчитывается только там, где обе карты имеют известные ячейки.
"""))

cells.append(nbf.v4.new_code_cell(r"""
with open(REFERENCE_YAML, 'r') as f:
    ref_meta = yaml.safe_load(f)

ref_image = np.asarray(
    Image.open(BASE / 'maps' / ref_meta['image']).convert('L')
)

ref_height, ref_width = ref_image.shape
ref_resolution = float(ref_meta['resolution'])
ref_origin_x, ref_origin_y, ref_origin_yaw = ref_meta['origin']

# PGM хранит верхнюю строку первой; переводим к индексам сетки снизу вверх.
ref_gray = np.flipud(ref_image)

ref_probability = (255.0 - ref_gray.astype(float)) / 255.0

ref_occ = np.full(ref_gray.shape, -1, dtype=np.int8)
ref_occ[ref_probability >= float(ref_meta['occupied_thresh'])] = 1
ref_occ[ref_probability <= float(ref_meta['free_thresh'])] = 0

ref_known = ref_occ >= 0

print('Размер эталонной карты:', ref_width, 'x', ref_height)
print('Разрешение:', ref_resolution)
print('Начало координат:', ref_origin_x, ref_origin_y)
print('Поворот:', ref_origin_yaw)
print('Известных ячеек:', int(ref_known.sum()))


def compare_map_to_reference(occupancy_grid, gt_initial, slam_initial):
    info = occupancy_grid.info
    slam_width = info.width
    slam_height = info.height
    slam_resolution = info.resolution

    slam_data = np.asarray(
        occupancy_grid.data, dtype=np.int16
    ).reshape(slam_height, slam_width)

    # Классификация ячеек SLAM.
    slam_class = np.full(slam_data.shape, -1, dtype=np.int8)
    slam_class[slam_data >= 65] = 1
    slam_class[(slam_data >= 0) & (slam_data <= 25)] = 0

    # Фиксированное начальное преобразование SLAM -> GT.
    # Начальная поза SLAM считается началом его координат.
    # Его начальное направление совмещается с начальным GT.
    gt_x, gt_y, gt_yaw = gt_initial
    align_yaw = gt_yaw - slam_initial[2]
    ca, sa = np.cos(align_yaw), np.sin(align_yaw)

    # Центры ячеек эталонной карты в координатах GT.
    ix, iy = np.meshgrid(
        np.arange(ref_width), np.arange(ref_height)
    )

    local_x = (ix + 0.5) * ref_resolution
    local_y = (iy + 0.5) * ref_resolution

    cr, sr = np.cos(ref_origin_yaw), np.sin(ref_origin_yaw)
    world_x = ref_origin_x + cr * local_x - sr * local_y
    world_y = ref_origin_y + sr * local_x + cr * local_y

    # Обратное фиксированное выравнивание: GT -> SLAM map.
    dx = world_x - gt_x
    dy = world_y - gt_y

    slam_x = slam_initial[0] + ca * dx + sa * dy
    slam_y = slam_initial[1] - sa * dx + ca * dy

    # Учитываем origin и ориентацию SLAM OccupancyGrid.
    origin = info.origin
    oq = origin.orientation
    slam_origin_yaw = np.arctan2(
        2 * (oq.w * oq.z + oq.x * oq.y),
        1 - 2 * (oq.y * oq.y + oq.z * oq.z)
    )

    co, so = np.cos(slam_origin_yaw), np.sin(slam_origin_yaw)

    sx = slam_x - origin.position.x
    sy = slam_y - origin.position.y

    grid_local_x = co * sx + so * sy
    grid_local_y = -so * sx + co * sy

    col = np.floor(grid_local_x / slam_resolution).astype(int)
    row = np.floor(grid_local_y / slam_resolution).astype(int)

    inside = (
        (col >= 0) & (col < slam_width) &
        (row >= 0) & (row < slam_height)
    )

    sampled = np.full(ref_occ.shape, -1, dtype=np.int8)
    sampled[inside] = slam_class[row[inside], col[inside]]

    # Метрики считаются в области эталонной карты.
    coverage = np.mean(sampled >= 0)

    both_known = (sampled >= 0) & (ref_occ >= 0)
    pred_occ = (sampled == 1) & both_known
    true_occ = (ref_occ == 1) & both_known

    intersection = np.logical_and(pred_occ, true_occ).sum()
    union = np.logical_or(pred_occ, true_occ).sum()

    iou = intersection / union if union else np.nan

    return {
        'sampled': sampled,
        'coverage': coverage,
        'iou': iou,
        'both_known': int(both_known.sum()),
        'intersection': int(intersection),
        'union': int(union),
    }


map_results = {}
map_rows = []

for label, data in experiments.items():
    result = compare_map_to_reference(
        data['last_map'],
        data['trajectory']['gt'][0],
        data['trajectory']['slam_raw'][0]
    )
    map_results[label] = result

    map_rows.append({
        'Experiment': label,
        'Coverage': result['coverage'],
        'Occupied IoU': result['iou'],
        'Common known cells': result['both_known'],
    })

map_table = pd.DataFrame(map_rows)
display(map_table.round(4))
"""))

cells.append(nbf.v4.new_code_cell(r"""
fig, axes = plt.subplots(2, 2, figsize=(13, 11))

for ax, (label, result) in zip(axes.flat, map_results.items()):
    ax.imshow(
        result['sampled'],
        origin='lower',
        extent=[
            ref_origin_x,
            ref_origin_x + ref_width * ref_resolution,
            ref_origin_y,
            ref_origin_y + ref_height * ref_resolution
        ],
        interpolation='nearest',
        vmin=-1,
        vmax=1
    )
    ax.set_title(
        f"{label}\nCoverage={result['coverage']:.3f}, "
        f"IoU={result['iou']:.3f}"
    )
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')

plt.tight_layout()
plt.show()


fig, axes = plt.subplots(1, 2, figsize=(12, 4))

axes[0].imshow(ref_occ, origin='lower', interpolation='nearest')
axes[0].set_title('Reference map')

axes[1].imshow(
    map_results['Noise 0.0 — standard']['sampled'],
    origin='lower',
    interpolation='nearest'
)
axes[1].set_title('SLAM map — noise 0.0 standard')

plt.tight_layout()
plt.show()
"""))

cells.append(nbf.v4.new_markdown_cell(r"""
## 7. Сравнительные таблицы
"""))

cells.append(nbf.v4.new_code_cell(r"""
display(metrics_table.round(4))
display(closure_table.round(4))
display(map_table.round(4))

# Сохраняем численные результаты рядом с ноутбуком.
metrics_table.to_csv(BASE / 'analysis' / 'trajectory_metrics.csv', index=False)
closure_table.to_csv(BASE / 'analysis' / 'lap_closure.csv', index=False)
map_table.to_csv(BASE / 'analysis' / 'map_metrics.csv', index=False)

print('Таблицы сохранены в analysis/.')
"""))

cells.append(nbf.v4.new_markdown_cell(r"""
## 8. Итоговый анализ

Выводы формируются на основе рассчитанных метрик.
Следует учитывать, что увеличение числа опубликованных карт само по себе
не доказывает повышение точности SLAM.

При интерпретации необходимо сравнить:
- RMSE SLAM и одометрии;
- рост ошибок при увеличении шума энкодеров;
- ошибки замыкания каждого круга;
- покрытие и IoU итоговых карт;
- влияние настроенных параметров SLAM.
"""))

cells.append(nbf.v4.new_code_cell(r"""
print('СРАВНЕНИЕ RMSE ПОЛОЖЕНИЯ')

for _, row in metrics_table.iterrows():
    print(
        f"{row['Experiment']}: "
        f"SLAM={row['SLAM position RMSE (m)']:.4f} м, "
        f"Odometry={row['Odometry position RMSE (m)']:.4f} м"
    )

print('\\nСРАВНЕНИЕ КАРТ')

for _, row in map_table.iterrows():
    print(
        f"{row['Experiment']}: "
        f"coverage={row['Coverage']:.3f}, "
        f"IoU={row['Occupied IoU']:.3f}"
    )

best_slam = metrics_table.loc[
    metrics_table['SLAM position RMSE (m)'].idxmin()
]
best_map = map_table.loc[
    map_table['Occupied IoU'].idxmax()
]

print('\\nНаименьший SLAM RMSE:', best_slam['Experiment'])
print('Наибольший IoU карты:', best_map['Experiment'])

print(
    '\\nОграничения: сравнение карт зависит от выбранной области, '
    'порогов классификации и точности фиксированного начального '
    'совмещения. Значения метрик необходимо интерпретировать '
    'вместе с графиками и траекториями.'
)
"""))

notebook['cells'] = cells
notebook['metadata'] = {
    'kernelspec': {
        'display_name': 'Python 3 (ROS 2 Jazzy)',
        'language': 'python',
        'name': 'python3'
    },
    'language_info': {
        'name': 'python',
        'version': '3'
    }
}

output = Path('analysis/practice_05_analysis.ipynb')
output.parent.mkdir(parents=True, exist_ok=True)

nbf.write(notebook, output)

print(f'Ноутбук создан: {output}')
print(f'Количество ячеек: {len(cells)}')
