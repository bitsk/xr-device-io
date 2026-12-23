# 离线传感器诊断与回放

工具读取单次采集的 UTF-8 JSON Lines 索引和灰度 Y8 图像。`inspect` 汇总各路频率、间隔及异常，`replay` 逐帧关联同槽上一帧之后至当前帧（含）的加速度和角速度。每槽首帧返回空 IMU 区间。

```mermaid
flowchart LR
    Device[A7-P QCFT、XSL4 与 Y8] --> Index[JSONL 索引与 Y8]
    Public[EuRoC 相机 PNG 与 IMU CSV] --> Import[import_euroc.py]
    Import --> Index
    Index --> Inspect[inspect 各路频率和异常]
    Index --> Replay[replay 逐帧关联 IMU]
    Replay --> Preview[preview_euroc.py 六轴与间隔分布]
```

## 索引字段

| 字段 | 约定 |
| --- | --- |
| `stream` | `camera0` 至 `camera3`、`accel` 或 `gyro` |
| `sequence` | 设备相机使用 V4L2 序号，设备 IMU 使用 SEE 计数器。EuRoC 导入生成序号并标记 `sequence_source: generated` |
| `timestamp_ns`、`clock` | 设备相机为关联图像的 QCFT SOF，使用 `boottime_ns`。设备 IMU 可用 `boottime_ns`，或用 `qtimer_ns` 加同事件的 `qtimer_to_boottime_ns` 换算。EuRoC 使用独立的 `euroc_ns`，保留输入时间戳 |
| `xyz` | IMU 三轴原单位值。加速度为 m/s²，角速度为 rad/s |
| `image`、`width`、`height` | 相对于索引目录的紧凑 Y8 文件和像素尺寸，长度等于宽乘高 |
| `source_csv`、`source_line`、`source_image` | EuRoC 原始路径、从 1 起算的 CSV 行号及原 PNG 路径 |

各数据流按采集顺序写入，允许不同流交错。一个设备索引的所有 BOOTTIME 属于同一次启动。回放保留索引行号和输入字段，同一时刻按相机槽号排序。

`inspect` 对设备计数器缺口报告 `sequence_gap`，对导入索引序号缺口报告 `index_sequence_gap`，两者均可回放。连续序号间隔超过标称间隔中位数两倍时报告 `long_interval`。混合时钟域、时间倒退或重复、序号倒退或重复返回非零。回放输出前校验图像路径及大小。

## 复现

从本目录运行。设备索引的 `inspect` 和 `replay` 仅需 Python 3.9+ 标准库。EuRoC 导入需 Pillow，绘图另需 Matplotlib 3.6+。从 Vicon Room 1 归档中取得内层 `V1_02_medium.zip`。以下以 POSIX shell 为例，`clip` 为新目录。[ETH Zürich EuRoC MAV 数据集](https://www.research-collection.ethz.ch/entities/researchdata/bcaf173e-5dac-484b-bc37-faf97a594f1f)

```sh
set -eu
python3 -m pip install Pillow 'matplotlib>=3.6'
python3 -B import_euroc.py V1_02_medium.zip clip --frames 21 \
    --start-ns 1403715553912143104 --source 'ETH Zurich EuRoC MAV / V1_02_medium'
python3 -B sensor_replay.py inspect clip/index.jsonl
python3 -B sensor_replay.py coverage clip/index.jsonl
for run in 1 2 3; do
    python3 -B sensor_replay.py replay clip/index.jsonl > "clip/replay-$run.jsonl"
done
cmp clip/replay-1.jsonl clip/replay-2.jsonl
cmp clip/replay-1.jsonl clip/replay-3.jsonl
python3 -B preview_euroc.py clip/index.jsonl clip/preview.png --camera 0 --frame 10
python3 -B -m unittest -v test_sensor_replay
```

`preview.png` 包含选定相机帧、相邻两个帧间区间的六轴曲线及相机、IMU 间隔直方图。相机时钟在这段双目样例中逐帧一致，因此取 `camera0` 作图。预览命令还输出两个区间的 IMU 源行号和计数。

## 样例结果

验证环境为 Windows 11、Python 3.13.9、Pillow 12.0.0、Matplotlib 3.10.6。选取序列第 30 秒起的 1 秒片段，末帧为 `1403715554912143104` ns。

| 数据流 | 记录数 | 频率（Hz） | 最短间隔（ns） | 中位间隔（ns） | 最长间隔（ns） |
| --- | ---: | ---: | ---: | ---: | ---: |
| camera0 | 21 | 20 | 49,999,872 | 50,000,000 | 50,000,128 |
| camera1 | 21 | 20 | 49,999,872 | 50,000,000 | 50,000,128 |
| accel | 201 | 200 | 4,999,936 | 4,999,936 | 5,000,192 |
| gyro | 201 | 200 | 4,999,936 | 4,999,936 | 5,000,192 |

`inspect` 报告 0 个异常。三次回放输出逐字节一致。42 帧 Y8 像素与源 PNG 相同，402 条三轴记录与源 CSV 数值一致。201 条源 IMU 中有 200 条进入回放区间，跨槽引用共 400 次。中央帧的 CSV 行号是 612，前后区间分别引用 IMU 源 CSV 的第 6093–6102 行和第 6103–6112 行。真值记录覆盖整个片段，帧到最近真值时间戳最大差为 256 ns。

7 项回归测试通过。`coverage` 另外核对每个相机槽的 IMU 首尾覆盖、空帧间区间和跨槽引用去重。构造设备样例在索引第 3 行报告 `sequence_gap`（缺 1 条），第 5 行报告 `long_interval`。另一构造样例在第 2 行报告 BOOTTIME 倒退，第 3 行报告原始时间及 BOOTTIME 倒退。EuRoC 构造样例另外核对了索引第 2、3 行及源 CSV 第 14、15 行。

## 实机核对项

设备需核对同次启动的帧关联 SOF、光学曝光中心估计、XSL4 原始采样与 BOOTTIME 换算、消费者到达时间、姿态输出时间和预测目标时间。静置和转头录制时核查采集与原厂头姿解算的依赖，以及落盘对原跟踪服务的影响。
