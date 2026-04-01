# Camera Processor Workflow

## 文档元信息

- 处理器名称：CameraProcessor
- 文档版本：v1.0.0
- 最后更新：2026-04-01
- 作者：Trae GPT-5.3-Codex
- 源码位置：`src/array_cable_tracking/perception/processors.py`

## 1. 处理器职责

CameraProcessor 负责从光学图像中提取目标中心、深度近似与姿态近似字段，并输出标准检测载荷。  
它与 SonarProcessor 共享基类流程，但在 OpenCV 分支中使用轮廓与最小外接矩形算法，额外生成 `zL/phiL/thetaL/psiL` 字段。

输出 `detect_payload` 核心字段：

- `classL`：是否检测到目标。
- `xL/yL`：目标中心像素。
- `zL`：由目标尺度估算的近似距离。
- `phiL/thetaL/psiL`：姿态角近似值，当前主要用 `psiL`。
- `backend` 与可选 `confidence`。

## 2. 流程状态机

```mermaid
stateDiagram-v2
    [*] --> decode_input
    decode_input --> failure: 解码失败
    decode_input --> opencv_detect: 解码成功
    opencv_detect --> success: 轮廓面积与长宽比满足阈值
    opencv_detect --> yolo_detect: OpenCV未通过且允许YOLO
    yolo_detect --> success: YOLO框存在
    yolo_detect --> failure: 模型不可用/推理失败/无框
    success --> [*]
    failure --> [*]
```

## 3. 状态切换明细表

| 源状态 | 目标状态 | 触发条件 | 前置条件 | 后置动作 |
| --- | --- | --- | --- | --- |
| decode_input | failure | 无法解码图像 | OpenCV 或输入异常 | 输出 `classL=0` 默认结构 |
| decode_input | opencv_detect | 图像可用 | payload 有效 | 进入灰度、平滑、边缘、轮廓提取 |
| opencv_detect | success | 轮廓面积 > `min_area_ratio` 且长宽比 > `min_aspect_ratio` | 存在轮廓 | 输出 OpenCV 检测结果 |
| opencv_detect | yolo_detect | 阈值不满足或无轮廓 | backend_mode 支持 YOLO | 执行模型推理 |
| yolo_detect | success | 最高置信框存在 | 模型加载成功 | 生成 yolo 检测结构 |
| yolo_detect | failure | 推理失败或无框 | 任意 | 输出失败结果并回退图像 |

## 4. 典型时序

```mermaid
sequenceDiagram
    participant Broker as MQTT输入
    participant Camera as CameraProcessor
    participant Fusion as TrackingFusionProcessor
    participant Risk as CollisionWarningProcessor

    Broker->>Camera: camera_raw_image(payload)
    Camera->>Camera: decode + detect(opencv/yolo)
    Camera-->>Fusion: camera_detect(classL,xL,yL,zL,psiL)
    Camera-->>Risk: 通过app缓存最近姿态与图像
    Camera-->>Broker: camera_progress_image
```

## 5. 触发条件参数化说明

- 事件类型：`camera_raw_image` 到达。
- 信号量：轮廓存在性、面积阈值通过标记、长宽比通过标记、YOLO boxes 存在性。
- 阈值参数（CameraOpenCvConfig）：
  - `gaussian_kernel_size`
  - `canny_threshold1`
  - `canny_threshold2`
  - `min_area_ratio`
  - `min_aspect_ratio`
- 深度估算公式：`zL = clamp(1000 / (major + 1), 0.1, 10.0)`。
- 时间条件：处理器无跨帧时序门限，按“单帧事件驱动”执行。

## 6. 状态转换映射关系

- `decode_input -> failure`：输入不可解析。
- `opencv_detect -> success`：几何规则明确检出。
- `opencv_detect -> yolo_detect -> success`：规则法失败后由学习法补偿。
- `yolo_detect -> failure`：模型不可用或目标不存在。

映射目标是保证输出结构稳定，即使失败也产出规范化空检测包，避免下游分支爆炸。

## 7. 异常处理与错误状态转换

| 状态 | 异常 | 捕获方式 | 转换结果 |
| --- | --- | --- | --- |
| decode_input | OpenCV/NumPy 不可用 | `_decode_image` | 进入 failure |
| opencv_detect | 图像算子异常 | 依赖上层失败回退 | 返回 None 并转 yolo/failure |
| yolo_detect | 模型路径不存在 | `_load_yolo_model` 路径检查 | 转 failure |
| yolo_detect | 推理异常 | `try/except` | 转 failure |
| encode | JPEG 编码失败 | `_encode_image` | 返回 fallback |

## 8. 状态持久化策略

- 业务状态：无跨帧持久化，单帧无记忆。
- 性能状态：懒加载 YOLO 模型实例 `_yolo_model`，仅内存缓存。
- 外部存储：不落库、不写缓存。
- 设计意义：减少状态耦合，方便在不同部署模式下横向扩展。

## 9. 并发场景同步机制

- 当前编排下为串行调用，默认不会产生同实例竞态。
- 并发风险主要在模型首次加载和 GPU 资源竞争。
- 推荐策略：
  - 启动预热模型，避免并发首次初始化。
  - 每 worker 独立实例，减小锁开销。
  - 若共享实例，模型调用层加互斥并设置超时。

## 10. 与下游模块协同

1. 融合模块使用 `xL/yL/zL` 做坐标归一化与质量估计。
2. 风险模块通过应用层缓存获取 `phiL/thetaL/psiL`，增强风险提升判定。
3. 控制模块间接受 `camera_alignment` 与 `psi` 影响中距对齐控制。

因此 CameraProcessor 既是检测模块，也是后续姿态与安全决策的重要观测来源。
