# Control Processor Workflow

## 文档元信息

- 处理器名称：DecisionControlProcessor
- 文档版本：v1.0.0
- 最后更新：2026-04-01
- 作者：Trae GPT-5.3-Codex
- 源码位置：`src/array_cable_tracking/control/processor.py`

## 1. 处理器职责与输入输出

DecisionControlProcessor 负责把融合状态与风险状态转换为两类下游控制输出：  
一类是 ROV 运动控制指令 `motion_payload`，另一类是碰撞规避指令 `avoidance_payload`。  
处理器入口为 `evaluate(tracking_payload, warning_payload, received_at)`，其内部顺序固定为：

1. 解析输入 JSON 载荷，容错失败时回退为空对象。
2. 构建统一跟踪中间态 `tracking_info`，并在该阶段驱动内部状态机更新。
3. 依据风险等级先生成避碰指令，形成速度上限与是否接管信息。
4. 再生成运动控制，受避碰限幅与应急接管约束。
5. 统一编码成 UTF-8 JSON bytes 输出。

该顺序是有意设计：先避碰后运动，保证同一帧中风险高优先级覆盖运动决策。

## 2. 状态机

本处理器核心状态字段为 `tracking_stage`，离散状态集合如下：

- `target_lost`：目标丢失，进入搜索模式。
- `far_guidance`：远距离导引阶段。
- `mid_adjustment`：中距离姿态与居中调整阶段。
- `near_precision`：近距离精细跟踪阶段。

```mermaid
stateDiagram-v2
    [*] --> target_lost
    target_lost --> far_guidance: detected=True
    far_guidance --> mid_adjustment: sonar_stable_hold>=1.0s or camera_stable_hold>=1.5s
    mid_adjustment --> near_precision: camera_aligned_hold>=2.0s and fusion_quality>=0.2
    mid_adjustment --> far_guidance: sonar_unstable>=1.0s and camera_unstable>=1.5s
    near_precision --> mid_adjustment: camera_unstable>=2.0s
    far_guidance --> target_lost: all_lost_hold>=2.0s
    mid_adjustment --> target_lost: all_lost_hold>=2.0s
    near_precision --> target_lost: all_lost_hold>=2.0s
```

## 3. 状态切换明细表

| 源状态 | 目标状态 | 触发条件 | 前置条件 | 后置动作 |
| --- | --- | --- | --- | --- |
| target_lost | far_guidance | `detected=True` | `classL>0.5` 且非预测帧且 `tracking_valid` 且质量/置信度阈值满足 | 写入 `_last_detected_at`，`lost_sec=0` |
| far_guidance | mid_adjustment | `sonar_stable_since>=1.0s` 或 `camera_stable_since>=1.5s` | source 元数据存在且对应源持续可用 | 更新 `_stage`，进入中距增益 |
| mid_adjustment | near_precision | `camera_alignment_since>=2.0s` 且 `fusion_quality>=min_near_quality(0.2)` | camera 可用，平行误差与中心偏移均小于阈值 | 更新 `_stage`，切换为低速精调 |
| mid_adjustment | far_guidance | `sonar_unstable_since>=1.0s` 且 `camera_unstable_since>=1.5s` | 两传感器均持续不稳定 | 回退阶段，恢复较大速度上限 |
| near_precision | mid_adjustment | `camera_unstable_since>=camera_alignment_hold_sec(2.0s)` | 已在近距阶段 | 退出精调，防止误锁定 |
| any | target_lost | `all_lost_since>=2.0s` | `detected=False` 连续保持 | 搜索模式激活，`lost_sec` 持续累积 |

## 4. 状态切换矩阵

下表展示所有状态组合，其中 `✓` 表示存在实现路径，`×` 表示无直接转换。

| From \ To | target_lost | far_guidance | mid_adjustment | near_precision |
| --- | --- | --- | --- | --- |
| target_lost | ✓（保持） | ✓ | × | × |
| far_guidance | ✓ | ✓（保持） | ✓ | × |
| mid_adjustment | ✓ | ✓ | ✓（保持） | ✓ |
| near_precision | ✓ | × | ✓ | ✓（保持） |

## 5. 时序说明

典型流程为“检测到目标 -> 风险评估 -> 限速跟踪 -> 反馈融合”：

```mermaid
sequenceDiagram
    participant Fusion as TrackingFusionProcessor
    participant Control as DecisionControlProcessor
    participant Risk as CollisionWarningProcessor
    participant Actuator as ROV执行层

    Fusion->>Control: tracking_payload
    Risk->>Control: warning_payload
    Control->>Control: _build_tracking_info() 更新stage
    Control->>Control: _build_avoidance_command()
    Control->>Control: _build_motion_command()
    Control-->>Actuator: rov_motion_command
    Control-->>Actuator: collision_avoidance_command
    Actuator-->>Fusion: motion_feedback(由app转发apply_decision_feedback)
```

## 6. 触发条件参数化说明

- 事件类型：融合状态到达事件、风险状态到达事件、应急等级变更事件。
- 信号量：`detected`、`tracking_valid`、`camera_alignment_available`、`sources`。
- 阈值：
  - `parallel_error_threshold_deg=12.0`
  - `center_offset_threshold=0.12`
  - `min_fusion_quality=0.12`
  - `min_near_quality=0.2`
  - `min_prediction_confidence=0.35`
- 时间条件：
  - `sonar_stable_hold_sec=1.0`
  - `camera_stable_hold_sec=1.5`
  - `camera_alignment_hold_sec=2.0`
  - `all_lost_hold_sec=2.0`
  - `sonar_unstable_hold_sec=1.0`
  - `camera_unstable_hold_sec=1.5`

## 7. 幂等性保证措施

处理器以“同帧输入 -> 同帧输出”为幂等目标，采取以下策略：

1. 阶段切换由持续时间门限驱动，避免抖动输入导致频繁往返切换。
2. 同一风险等级重复输入只会重算同等限速，不产生额外副作用。
3. 速度离散化统一通过 `_to_discrete_gear`，相同连续值区间映射到同一档位。
4. JSON 解析失败降级为空对象，进入保守路径而非异常中断，保证重复失败时行为一致。

## 8. 状态监听器注册与注销机制

本仓库未实现独立“监听器对象”接口，当前采用编排层回调链实现监听效果：

- 注册机制：`TrackingApp.start()` 中把 `_handle_bus_message` 注册到异步流水线，控制处理器在链路内被动接收输入。
- 注销机制：`TrackingApp.stop()` 停止流水线与 MQTT，回调链断开，控制处理器不再被调度。
- 状态监听等价点：`_build_controlled_payloads()` 在每次融合输出后统一调用 `DecisionControlProcessor.evaluate()`。

该方案属于“中心路由驱动式监听”，优点是无额外订阅对象管理，缺点是监听粒度依赖主编排器。

## 9. 状态持久化策略

- 内存态：`_stage`、`_last_detected_at`、各类 `*_since` 时间戳、`_search_heading_deg`。
- 落库策略：当前不落库，不写外部缓存，进程重启后状态清零。
- 一致性影响：重启后会回到 `target_lost`，属于可接受退化，适合实时控制场景。
- 可扩展建议：若需跨进程连续性，可将 `_stage` 与 `_last_detected_at` 持久化到 Redis，并设置 TTL 防止陈旧状态污染。

## 10. 并发场景下的状态同步机制

- 当前同步模型：处理器对象在 `TrackingApp` 内单实例，消息经 `AsyncMessagePipeline` 串行回调到业务逻辑，避免同一实例并行写状态。
- 风险点：若未来把控制计算并行化，多线程并发访问 `_stage` 将产生竞态。
- 推荐机制：
  - 方案 A：每个输入分区绑定独立处理器实例，避免共享写。
  - 方案 B：为 `evaluate` 增加互斥锁，确保状态更新原子性。
  - 方案 C：改造成纯函数 + 外部状态存储，以 CAS 保证并发一致。

## 11. 异常处理与错误状态转换

| 所在阶段 | 异常类型 | 捕获机制 | 转换策略 |
| --- | --- | --- | --- |
| 任意阶段 | JSON 解码异常 | `_loads_payload` 捕获 `Exception` 返回 `{}` | 降级为 `target_lost` 或保守控制输出 |
| 任意阶段 | NaN/Inf 或非法数值 | `_coerce_float` 过滤非有限数 | 使用默认值继续计算 |
| 跟踪阶段 | 源元数据缺失 | `has_source_meta=False` 分支 | 保持当前阶段或回退 `target_lost` |
| 避碰阶段 | 风险字段缺失 | 默认 `risk_level=none` | 关闭接管，保持监测 |

## 12. 单元测试伪代码示例

```python
def test_control_stage_transition_and_idempotency():
    processor = DecisionControlProcessor()
    now = utc_now()
    tracking = build_tracking(classL=1, source_mode="single", sources=["camera"], tracking_valid=True)
    warning = {"risk_level": "medium", "risk_score": 2}

    out1 = processor.evaluate(
        tracking_payload=json_bytes(tracking),
        warning_payload=json_bytes(warning),
        received_at=now,
    )
    out2 = processor.evaluate(
        tracking_payload=json_bytes(tracking),
        warning_payload=json_bytes(warning),
        received_at=now,
    )

    assert decode(out1.motion_payload)["mode"] == decode(out2.motion_payload)["mode"]
    assert decode(out1.avoidance_payload)["speed_limit_mps"] == decode(out2.avoidance_payload)["speed_limit_mps"]
```
