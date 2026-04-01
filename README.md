# 声阵缆多模态识别与跟踪系统（Linux 快速可用版）

这套程序用于把“相机/声呐/USBL”输入，处理成“目标跟踪状态 + 风险预警 + 运动控制指令”。

你可以把它理解成一条实时处理链路：

1. 感知：识别目标（相机、声呐）
2. 融合：把多源结果合成统一状态
3. 风险：判断碰撞风险
4. 控制：生成运动与避碰指令
5. 通过 MQTT 发布结果给其他系统使用

## 1. 你会用到的核心入口

推荐统一入口：`module_runner.py`

```bash
python -m array_cable_tracking.module_runner --help
```

支持 6 个模式：

- `camera-near`：纯相机近距离跟踪
- `sonar-camera-near`：声呐+相机中距离调整+近距离跟踪
- `full-flow`：全流程
- `camera-visualization`：相机识别可视化
- `sonar-visualization`：声呐识别可视化
- `fusion-visualization`：融合预测可视化（终端文本）

统一使用 `module_runner.py` 作为主入口即可。

## 2. Linux 环境准备

### 2.1 系统依赖

```bash
sudo apt update
sudo apt install -y python3 python3-pip mosquitto mosquitto-clients
```

### 2.2 Python 依赖

在项目根目录执行：

```bash
python3 -m pip install -U pip
python3 -m pip install paho-mqtt PyYAML opencv-python numpy
```

如果需要 YOLO 推理，再安装：

```bash
python3 -m pip install ultralytics
```

### 2.3 不安装包直接运行（重点）

本项目使用 `src` 布局，不执行 `pip install -e .` 时，需要加 `PYTHONPATH`：

```bash
export PYTHONPATH=src
```

建议写进当前终端会话：

```bash
cd /path/to/ASGLGZ
export PYTHONPATH=src
```

## 3. MQTT 准备（先跑起来再说）

程序默认从 [mqtt_client.yaml](file:///d:/ASGLGZ/config/mqtt_client.yaml) 读取：

- `host: 127.0.0.1`
- `port: 1883`
- `username: rov702`
- `password: 123456`

你有两种启动方式：

### 方式 A：先用匿名 Broker 快速跑通

临时启动一个本地匿名 Broker：

```bash
mosquitto -v
```

然后把 `config/mqtt_client.yaml` 里的 `username/password` 清空即可联调。

### 方式 B：启用鉴权（更接近正式）

你已有示例配置 [sglgz_mosquitto.conf](file:///d:/ASGLGZ/mosquitto/sglgz_mosquitto.conf)，但里面是 Windows 路径，Linux 需要改成 Linux 路径后再启动。

## 4. 一次完整跑通（新手推荐）

下面用 3 个终端做最小闭环。

### 终端 1：启动主流程（纯相机近距）

```bash
cd /path/to/ASGLGZ
export PYTHONPATH=src
python3 -m array_cable_tracking.module_runner camera-near
```

### 终端 2：发布相机图像输入

```bash
cd /path/to/ASGLGZ
export PYTHONPATH=src
python3 -m array_cable_tracking.camera_publisher --camera-index 0 --fps 5 --preview
```

### 终端 3：查看控制输出（最关键）

```bash
mosquitto_sub -h 127.0.0.1 -p 1883 -u rov702 -P 123456 -t rovBus/SGLGZ/control/rov_motion_command -v
```

另开一个窗口看避碰指令：

```bash
mosquitto_sub -h 127.0.0.1 -p 1883 -u rov702 -P 123456 -t rovBus/SGLGZ/control/collision_avoidance_command -v
```

如果你是匿名 Broker，就去掉 `-u -P` 参数。

## 5. 6 个模式怎么跑

```bash
python3 -m array_cable_tracking.module_runner camera-near --run-seconds 30
python3 -m array_cable_tracking.module_runner camera-near --run-seconds 30 --save_video
python3 -m array_cable_tracking.module_runner camera-near --run-seconds 30 --save_video runs/topic_videos/raw_camera.mp4
python3 -m array_cable_tracking.module_runner sonar-camera-near --run-seconds 30
python3 -m array_cable_tracking.module_runner full-flow --run-seconds 30
python3 -m array_cable_tracking.module_runner camera-visualization --run-seconds 60 --window-name camera-recognition
python3 -m array_cable_tracking.module_runner sonar-visualization --run-seconds 60 --window-name sonar-recognition
python3 -m array_cable_tracking.module_runner fusion-visualization --run-seconds 60
```

`module_runner` 的 tracking 模式支持：

- `--save_video [path]`：订阅话题图像并保存本地视频
- `--save-topic-key`：指定保存来源话题键，默认 `camera_raw_image`

## 6. camera_publisher.py 用法

```bash
python3 -m array_cable_tracking.camera_publisher --camera-index 0 --fps 5 --preview
```

常用参数：

- `--camera-index`：摄像头编号
- `--fps`：发布帧率
- `--jpeg-quality`：JPEG 压缩质量
- `--run-seconds`：运行时长，0 为持续运行
- `--topic`：覆盖默认相机输入话题
- `--width --height`：指定分辨率
- `--preview`：本地预览，按 `q` 退出

## 7. image_viewer.py 用法

```bash
python3 -m array_cable_tracking.image_viewer --topic-key camera_progress_image
python3 -m array_cable_tracking.image_viewer --topic-key sonar_progress_image
python3 -m array_cable_tracking.image_viewer --topic rovBus/SGLGZ/camera/collision_warning_image --window-name warning
python3 -m array_cable_tracking.image_viewer --topic-key camera_raw_image --save_video
python3 -m array_cable_tracking.image_viewer --topic-key camera_raw_image --save_video runs/topic_videos/raw_camera.mp4 --no-preview
```

常用参数：

- `--topic-key`：通过配置键选取话题
- `--topic`：直接指定 MQTT topic（优先）
- `--window-name`：窗口标题
- `--run-seconds`：显示时长，0 为持续
- `--save_video [path]`：将订阅话题图像流保存为本地视频
- `--no-preview`：仅保存不显示窗口（无桌面环境推荐）

## 8. 结果话题速查

配置在 [topics.json](file:///d:/ASGLGZ/config/topics.json)。

重点输出：

- 融合状态：`rovBus/SGLGZ/fusion/target_tracking_state`
- 运动控制：`rovBus/SGLGZ/control/rov_motion_command`
- 避碰控制：`rovBus/SGLGZ/control/collision_avoidance_command`
- 相机可视化图：`rovBus/SGLGZ/camera/camera_progress_image`
- 声呐可视化图：`rovBus/SGLGZ/sonar/sonar_progress_image`

## 9. 常见问题

### Q1: `No module named array_cable_tracking`

没有设置 `PYTHONPATH`，先执行：

```bash
export PYTHONPATH=src
```

### Q2: 看不到控制指令

先确认三件事：

1. Broker 在运行，且账号密码匹配
2. `camera_publisher` 正在持续发图
3. 你订阅的是 control 话题，不是可视化图话题

### Q3: OpenCV 窗口打不开

远程或无桌面环境常见。可先不加 `--preview`，并使用 MQTT 订阅验证数据链路。
