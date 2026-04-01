# Risk Processor Workflow

## 文档元信息

- 处理器名称：CollisionWarningProcessor
- 文档版本：v1.0.0
- 最后更新：2026-04-01
- 作者：Trae GPT-5.3-Codex
- 源码位置：`src/array_cable_tracking/risk/processor.py`

## 1. 处理器职责

CollisionWarningProcessor 基于融合跟踪状态与最近相机姿态，评估碰撞风险并产出三类结果：

1. `warning_payload`：风险等级与建议，供控制模块决策。
2. `detect_payload`：更完整的风险检测结构，供监控或记录。
3. `image_payload`：叠加风险信息的可视化告警图。

入口为 `evaluate(tracking_payload, camera_detect_payload, image_payload, received_at)`，执行顺序为：  
更新姿态缓存 -> 更新图像缓存 -> 风险评估 -> 构建文本输出 -> 构建图像输出。

## 2. 风险状态机

风险等级离散状态集合：`none`、`low`、`medium`、`high`、`critical`。

```mermaid
stateDiagram-v2
    [*] --> none
    none --> low: classL=1
    low --> medium: distance<=5m or ttc<=8s
    medium --> high: distance<=3m or ttc<=5s
    high --> critical: distance<=1.5m or ttc<=2.5s
    low --> none: classL=0
    medium --> none: classL=0
    high --> none: classL=0
    critical --> none: classL=0
    low --> medium: yaw_raise/posture_raise
    medium --> high: yaw_raise/posture_raise
    high --> critical: yaw_raise
```

## 3. 状态切换明细表

| 源状态 | 目标状态 | 触发条件 | 前置条件 | 后置动作 |
| --- | --- | --- | --- | --- |
| none | low | `classL=1` 且未命中更高阈值 | 风险模块启用 | 输出建议“维持当前策略并持续跟踪” |
| low | medium | `distance<=5` 或 `ttc<=8` 或提升规则触发 | 检测有效 | `risk_score=2` |
| medium | high | `distance<=3` 或 `ttc<=5` 或提升规则触发 | 检测有效 | `risk_score=3` |
| high | critical | `distance<=1.5` 或 `ttc<=2.5` 或偏航提升 | 检测有效 | 建议立即制动，应急态可被控制模块接管 |
| any | none | `classL=0` 或模块禁用 | 无目标或功能关闭 | 清空风险动作，仅保留监测态 |

## 4. 时序说明

```mermaid
sequenceDiagram
    participant Fusion as TrackingFusionProcessor
    participant Risk as CollisionWarningProcessor
    participant Control as DecisionControlProcessor
    participant UI as 可视化端

    Fusion->>Risk: tracking_payload
    UI->>Risk: camera_detect_payload/image_payload(最近帧缓存)
    Risk->>Risk: _assess_risk()
    Risk->>Risk: _build_warning_payload()
    Risk->>Risk: _build_detect_payload()
    Risk->>Risk: _build_warning_image()
    Risk-->>Control: warning_payload
    Risk-->>UI: detect_payload + warning_image
```

## 5. 触发条件与参数约束

- 事件类型：融合状态更新事件、相机检测更新事件、图像更新事件。
- 阈值参数：
  - `critical_distance_m=1.5`
  - `high_distance_m=3.0`
  - `medium_distance_m=5.0`
  - `critical_ttc_sec=2.5`
  - `high_ttc_sec=5.0`
  - `medium_ttc_sec=8.0`
  - `yaw_raise_threshold_deg=25.0`
  - `yaw_raise_distance_m=5.0`
  - `posture_raise_threshold_deg=45.0`
- 派生信号：
  - `approach_speed=max(0, -dot(p,v)/|p|)`
  - `ttc=distance/approach_speed`，approach 为 0 时记为无穷大
  - `yaw_gap=|angle_diff(psi,bearing)|`

## 6. 源状态到目标状态映射关系

映射规则优先级为“基础等级判定 -> 风险提升规则”：

1. 先由距离与 TTC 直接确定基础等级。
2. 再依据偏航关系 `yaw_gap` 与姿态偏置 `posture_bias` 做升级。
3. 升级操作只向更高风险单向推进，不会在同一轮次降级。
4. 丢失目标时直接回到 `none`，确保控制链路快速解除危险动作。

## 7. 异常处理机制

| 场景 | 异常 | 捕获机制 | 行为 |
| --- | --- | --- | --- |
| tracking 解码 | JSON 非法 | `_loads_payload` 捕获异常 | 返回空对象，按无目标处理 |
| 姿态来源缺失 | `camera_detect_payload` 不可用 | 使用 `_last_pose` 缓存 | 保持连续估计，不中断 |
| 图像不可解码 | OpenCV/NumPy 缺失或坏图 | `_build_warning_image` 退化 | 回传最近图像或空底图 |
| 数值异常 | NaN/Inf | `_coerce_float` | 使用默认值，避免崩溃 |

## 8. 状态持久化策略

- 内存状态：
  - `_last_pose`：最近一次有效姿态。
  - `_last_image_payload`：最近可用图像。
- 外部持久化：当前未落库，不写缓存。
- 影响：进程重启后姿态与底图缓存清空，风险计算仍可基于新融合数据即时恢复。
- 扩展：若需追溯，可由上游总线统一持久化 `warning_payload` 与 `detect_payload`。

## 9. 并发场景同步

- 当前流程由应用层顺序调用，风险处理器单实例串行执行。
- 共享字段 `_last_pose` 与 `_last_image_payload` 在串行语义下安全。
- 若并行化同一实例，需：
  - 对 `evaluate` 加锁，确保读取与写入一致。
  - 或按相机流分片实例，避免跨流污染缓存。

## 10. 输出策略与控制耦合

- `risk_level` 与 `risk_score` 会直接影响控制模块速度上限与是否接管。
- `critical` 等级通常触发控制层 `emergency_takeover`。
- 文本建议字段为下游解释层提供人类可读动作语义。
- 图像叠加信息用于排障，定位“阈值触发是否符合现场态势”。

整体上，该处理器承担“风险语义标准化”职责，把几何量与运动量翻译为一致、可执行、可可视化的安全状态。
