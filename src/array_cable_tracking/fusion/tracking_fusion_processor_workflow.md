# Fusion Processor Workflow

## 文档元信息

- 处理器名称：TrackingFusionProcessor
- 文档版本：v1.0.0
- 最后更新：2026-04-01
- 作者：Trae GPT-5.3-Codex
- 源码位置：`src/array_cable_tracking/fusion/processor.py`

## 1. 处理器定位与主流程

TrackingFusionProcessor 是多源观测聚合与短时预测中心，负责统一 camera、sonar、usbl 输入，输出规范化目标跟踪状态。  
入口方法是 `update(source, payload, received_at)`，执行链如下：

1. 解析载荷并转换为 `_Observation`。
2. 执行时间窗裁剪，剔除超过 `alignment_window_sec` 的陈旧观测。
3. 选择活跃观测（`class_l == 1`）。
4. 无活跃观测时进入 prediction-only 分支。
5. 单源走“观测+预测”加权融合，多源走质量加权融合。
6. 融合姿态、相机居中偏移，更新内部状态向量与速度。
7. 编码输出 `target_tracking_state`。

## 2. 状态机定义

该处理器的状态并非单字段，而是由 `source_mode` 与 `pre` 共同定义。可视为四个业务状态：

- `prediction_disabled`：无观测且预测禁用。
- `prediction`：无观测但启用预测外推。
- `single`：单源观测融合。
- `multi`：多源观测融合。

```mermaid
stateDiagram-v2
    [*] --> prediction
    prediction --> single: active_observations==1
    prediction --> multi: active_observations>=2
    single --> multi: 新增有效第二源
    multi --> single: 仅剩一个有效源
    single --> prediction: active_observations==0
    multi --> prediction: active_observations==0
    prediction --> prediction_disabled: enable_prediction_fusion=False
    prediction_disabled --> single: active_observations==1
    prediction_disabled --> multi: active_observations>=2
```

## 3. 状态切换明细表

| 源状态 | 目标状态 | 触发条件 | 前置条件 | 后置动作 |
| --- | --- | --- | --- | --- |
| prediction/prediction_disabled | single | 活跃观测数 = 1 | 观测测量有效且时间有效 | 计算 `_single_source_fuse`，`pre=0` |
| prediction/prediction_disabled | multi | 活跃观测数 >= 2 | 至少两源通过有效性检查 | 质量加权融合，`sources` 排序输出 |
| single | multi | 新增另一有效源 | 未超时间窗，`class_l=1` | 改走 `_multi_source_fuse` |
| multi | single | 其他源过期或失效 | `_drop_stale` 后仅一源活跃 | 回到单源融合策略 |
| single/multi | prediction | 活跃观测数 = 0 且预测启用 | `enable_prediction_fusion=True` | `_prediction_steps_without_measurement += 1` |
| single/multi | prediction_disabled | 活跃观测数 = 0 且预测禁用 | `enable_prediction_fusion=False` | 位置保持，`prediction_confidence=0` |

## 4. 时序说明

```mermaid
sequenceDiagram
    participant Sensor as Camera/Sonar/USBL
    participant Fusion as TrackingFusionProcessor
    participant Risk as CollisionWarningProcessor
    participant Control as DecisionControlProcessor

    Sensor->>Fusion: update(source, payload, received_at)
    Fusion->>Fusion: _to_observation + _drop_stale
    alt 有效观测
        Fusion->>Fusion: single/multi fuse + update_state
    else 无有效观测
        Fusion->>Fusion: _emit_prediction_only
    end
    Fusion-->>Risk: tracking_payload
    Risk-->>Control: warning_payload
    Control-->>Fusion: apply_decision_feedback(motion_payload)
```

## 5. 触发条件参数细化

- 事件类型：传感器新消息到达事件、控制反馈事件。
- 时间阈值：
  - `alignment_window_sec=1.5`
  - `clock_future_tolerance_sec=0.8`
  - `clock_stale_tolerance_sec=4.0`
  - `prediction_tracking_dt_cap_sec=1.8`
  - `prediction_search_dt_cap_sec=0.9`
- 置信/质量：
  - `confidence` 归一并映射为 `quality`
  - `fusion_quality = avg(1 / (1 + quality))`
- 信号量：
  - `classL`
  - `measurement_valid`
  - `time_valid`
  - `feedback_mode`（search/tracking）

## 6. 源状态到目标状态映射关系

- `无有效观测 -> prediction/prediction_disabled`
- `恰好一源有效 -> single`
- `两源及以上有效 -> multi`
- `search 反馈模式 -> 预测尺度降级（状态不变但动力学参数变化）`

映射核心由两个维度决定：观测数量与预测开关。系统保证每次 `update` 都只产出一个确定目标状态。

## 7. 异常处理机制与错误状态转换

| 状态 | 异常 | 捕获点 | 转换与恢复 |
| --- | --- | --- | --- |
| 任意 | JSON 解析失败 | `_loads_payload` | 构造空观测并按无效观测处理 |
| 任意 | 时间戳格式错误 | `_extract_timestamp` | `time_valid=False`，该观测降级失效 |
| 任意 | 时钟未来漂移过大 | `_validate_timestamp` | 丢弃观测，回到 prediction 分支 |
| 任意 | 测量字段缺失 | `_measurement_is_valid` | `class_l=0`，不参与融合 |
| 任意 | 数值非法 NaN/Inf | `_coerce_float` | 用默认值，防止传播异常 |

## 8. 状态持久化策略

- 当前策略：全内存态，不落库。
- 持久化对象：位置、速度、姿态、`_last_state_at`、预测步数、反馈模式。
- 进程重启行为：状态归零，输出先进入 prediction 或 prediction_disabled。
- 工程含义：适合低延迟短记忆融合，不追求跨进程连续轨迹。
- 扩展建议：如需容灾，可周期性快照 `_state_*` 到缓存，但应附时间戳并在恢复时校验新鲜度。

## 9. 并发同步机制

- 当前执行模型中，融合处理器单实例由应用编排串行调用，不与自身并行执行。
- `_observations`、`_state_*`、`_last_state_at` 为共享可变状态，天然要求串行语义。
- 若后续引入多 worker 并发调用，应采用以下之一：
  - 外部分区：按 source 或 topic 分片到不同融合实例。
  - 临界区保护：为 `update` 与 `apply_decision_feedback` 增加同一锁。
  - 事件溯源：把状态更新迁移到单线程 actor，外部只投递事件。

## 10. 反馈闭环说明

`apply_decision_feedback` 将控制输出映射回融合预测参数：

- 当控制模式为 `search` 或 `tracking_stage=target_lost`，切入 `feedback_mode=search`，预测尺度降为 `feedback_search_linear_scale=0.4`。
- 否则保持 `tracking` 模式，尺度为 1.0。
- 该闭环抑制“目标丢失时外推过冲”，提升预测稳定性。

这意味着融合并非纯前馈模块，而是具有控制耦合的自适应预测器。
