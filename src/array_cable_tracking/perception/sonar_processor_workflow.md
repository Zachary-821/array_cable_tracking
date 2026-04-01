# Sonar Processor Workflow

## 文档元信息

- 处理器名称：SonarProcessor
- 文档版本：v1.0.0
- 最后更新：2026-04-01
- 作者：Trae GPT-5.3-Codex
- 源码位置：`src/array_cable_tracking/perception/processors.py`

## 1. 处理器职责与接口

SonarProcessor 负责把声呐原始图像转换为目标检测结果与可视化标注图，输出结构为 `ProcessedOutputs`：

- `image_payload`：标注后的 JPEG。
- `detect_payload`：检测 JSON，含 `classL/xL/yL/backend`。
- `detected`：布尔检测标记。
- `backend`：`opencv`、`yolo`、`decode`、`none`。

主入口 `process(payload)` 继承自 `_BaseProcessor`，遵循“解码 -> OpenCV 尝试 -> YOLO 尝试 -> 失败回退”流程。

## 2. 处理状态机

该处理器以流程状态驱动，不保存跨帧跟踪状态。状态定义如下：

- `decode_input`
- `opencv_detect`
- `yolo_detect`
- `success`
- `failure`

```mermaid
stateDiagram-v2
    [*] --> decode_input
    decode_input --> failure: 图像解码失败
    decode_input --> opencv_detect: 解码成功
    opencv_detect --> success: 找到有效线段目标
    opencv_detect --> yolo_detect: OpenCV未检出且后端允许YOLO
    yolo_detect --> success: YOLO检出
    yolo_detect --> failure: YOLO失败或无结果
    success --> [*]
    failure --> [*]
```

## 3. 状态切换明细表

| 源状态 | 目标状态 | 触发条件 | 前置条件 | 后置动作 |
| --- | --- | --- | --- | --- |
| decode_input | failure | `cv2`/`np` 不可用或 `imdecode=None` | 有输入 payload | 输出空检测结构 `classL=0` |
| decode_input | opencv_detect | 图像解码成功 | payload 非空且可解析 | 进入边缘与直线检测 |
| opencv_detect | success | 检出至少一条线段 | Canny + Hough 运行成功 | 取最长线段中心，输出 backend=opencv |
| opencv_detect | yolo_detect | 无线段检出 | backend_mode in {yolo,both} | 加载 YOLO 模型并推理 |
| yolo_detect | success | boxes 非空 | YOLO 模型可用 | 取最高置信框中心 |
| yolo_detect | failure | 推理异常或无框 | 任意 | 输出失败结构，保留原图/回退图 |

## 4. 典型时序

```mermaid
sequenceDiagram
    participant Broker as MQTT输入
    participant Sonar as SonarProcessor
    participant Fusion as TrackingFusionProcessor

    Broker->>Sonar: sonar_raw_image(payload)
    Sonar->>Sonar: decode + detect(opencv/yolo)
    Sonar-->>Fusion: detect_payload(classL,xL,yL,backend)
    Sonar-->>Broker: sonar_progress_image
```

## 5. 触发条件与技术参数

- 事件类型：`sonar_raw_image` 话题到达事件。
- OpenCV 关键参数（来自 SonarOpenCvConfig）：
  - `gaussian_kernel_size`
  - `canny_threshold1`
  - `canny_threshold2`
  - `hough_threshold`
  - `hough_min_line_length`
  - `hough_max_line_gap`
- 后端开关：`backend_mode` 取 `opencv`、`yolo`、`both`。
- YOLO 参数：模型路径 `yolo_model_path`，默认回退 `yolov8n.pt`。

## 6. 转换映射与输出语义

- `decode_input -> failure` 对应“输入不可处理”。
- `opencv_detect -> success` 对应“经典视觉成功”。
- `opencv_detect -> yolo_detect -> success` 对应“学习模型兜底成功”。
- `* -> failure` 输出 `classL=0`，供融合层判定为无效观测。

这种映射保证了上游输入即使质量差也有可预测降级路径，不会使融合层收到格式不一致的数据。

## 7. 异常处理与错误状态转换

| 状态 | 异常类型 | 捕获机制 | 转换 |
| --- | --- | --- | --- |
| decode_input | OpenCV/NumPy 缺失 | `_decode_image` 内告警并返回 None | 进入 failure |
| yolo_detect | 模型文件不存在 | `_load_yolo_model` 检查 Path | 回退 failure |
| yolo_detect | 推理异常 | `try/except` 包裹 `model.predict` | 回退 failure |
| encode 输出 | 图像编码失败 | `_encode_image` 检查 `ok` | 回退原始 payload |

## 8. 状态持久化策略

- SonarProcessor 本身无跨帧业务状态，不维护轨迹缓存。
- 仅可能缓存 YOLO 模型对象 `_yolo_model`，属于进程内性能缓存。
- 不落库、不写外部缓存，重启后重新加载模型。
- 因为检测结果是“每帧独立”，该策略满足实时流媒体处理需求。

## 9. 并发同步机制

- 若同一实例被并发调用，YOLO 模型懒加载可能出现竞态。
- 当前应用中该实例由主编排链路串行使用，默认安全。
- 并发扩展建议：
  - 启动期预热模型，消除并发首次加载窗口。
  - 或每个 worker 持有独立 SonarProcessor 实例。
  - 或为 `_load_yolo_model` 添加互斥保护。

## 10. 工程实践建议

1. 声呐噪声高时优先调 `hough_min_line_length` 与 `canny_threshold`，减少误检。
2. 对实时性要求高的部署建议 `backend_mode=opencv`，YOLO 仅作为离线标定或兜底方案。
3. 若系统需统计检测稳定度，可在上层追加“连续检出计数器”，不要侵入本处理器保持单一职责。

该处理器是融合链路的第一道结构化门槛，输出格式稳定性比单帧精度更重要。
