# 电控底盘微调接口与 6 kg 防打滑改造说明（给电控）

> **目的**：解决 6 kg 麦轮车纯靠编码器长距离行驶后整体偏移、易擦黄区、工位与启停区停不准的问题。不新增硬件，通过在电控侧开放**统一底盘微调 + 里程计清零接口**（供树莓派下视视觉和激光雷达共用），并优化底盘加减速与纵横比例系数，实现“单段不打滑、每站清零累积误差”。

---

## 一、核心需求：新增/打通底盘微调接口（供视觉 & 雷达共用）

目前 `Core/Src/route.c`（第 335–350 行）已经预留了 `TYPE_VISION (0x30)` 协议帧，但回调函数 `__weak void Route_OnVision(const RouteVision_t *vision)` 是空的，底盘不会动作也不会修正内部里程计。

建议**直接复用现有 `TYPE_VISION (0x30)` 协议**（零上位机协议破坏），或按同样字段新增一条独立底盘微调指令。以下按**复用 `TYPE_VISION (0x30)`** 给出完整规范：

### 1. 串口帧格式（与现有 `route.c` 100% 一致）

- **消息类型**：`TYPE_VISION = 0x30`
- **载荷长度**：`20 字节`（小端序）

| 字节偏移 | 字段名 | 类型 | 单位 / 范围 | 语义说明 |
| :---: | :--- | :---: | :--- | :--- |
| `0..3` | `route_id` | `uint32_t` | 与当前任务一致 | 当前路线 ID（独立测试模式下可传 `0`） |
| `4..5` | `point_index` | `uint16_t` | `0..63` | 当前停靠的路线点索引 |
| `6..7` | `work_id` | `uint16_t` | `101..108` | 当前工位号（`103/106` 粗加工，`104/107` 暂存，`108` 启停区等） |
| `8..11` | `dx_mm` | `int32_t` | `mm`（建议限幅 `±150`） | **车体坐标系**前后微调量：**`+` 向前，`-` 向后** |
| `12..15` | `dy_mm` | `int32_t` | `mm`（建议限幅 `±150`） | **车体坐标系**左右微调量：**`+` 向左，`-` 向右** |
| `16..17` | `dyaw_cdeg` | `int16_t` | `0.01°`（建议限幅 `±1500`） | **车体坐标系**偏航微调量：**`+` 逆时针，`-` 顺时针**（不需要转角时传 `0`） |
| `18..19` | `confidence` | `uint16_t` | `0..1000` | 置信度/标志位：`0` 忽略；`1..999` 仅微调底盘；**`1000` 表示微调完成后将里程计重置为当前工位真值**（或单独约定标志位） |

> **说明**：所有微调量统一采用 **车体坐标系**（与 `Chassis_MoveForwardHold` / `Chassis_MoveLeftHold` / `Chassis_TurnRelative` 方向完全一致），视觉（2 号环对准）和雷达（启停区点云对齐）都会统一换算成车体 `(dx_mm, dy_mm, dyaw_cdeg)` 后调用同一接口。

---

### 2. 允许调用的状态与前置安全校验

1. **允许调用的状态**：
   - 整车路线模式下：`route_status.state == ROUTE_WAIT_WORK`（`point_index` 与 `work_id` 匹配，且当前没有正在执行的底盘微调）。
   - **重要补充**：请确保**回到启停区（`ROUTE_WORK_HOME = 108`）**也能进入 `ROUTE_WAIT_WORK`（或允许在 `ROUTE_DONE` 前停留等待 `TYPE_WORK_DONE`），这样树莓派才有机会在启停区用雷达点云执行回库微调，微调到位后再发 `TYPE_WORK_DONE` 结束任务。
   - **独立调试兼容**：如希望在不跑整条路线时单独测试微调，建议在 `ROUTE_EMPTY / ROUTE_READY` 且 `route_id == 0` 时也允许触发微调（可选）。
2. **安全限幅校验**（超限直接返回 `ROUTE_BAD_VALUE`，拒绝运动）：
   - `|dx_mm| <= 150`、` |dy_mm| <= 150`、` |dyaw_cdeg| <= 1500`（`±15°`）。
   - 如果 `dx_mm == 0 && dy_mm == 0 && dyaw_cdeg == 0`：底盘不动，直接按 `confidence == 1000` 执行里程计坐标清零（若有需要）并返回 `ROUTE_OK`。
3. **机械臂安全互锁**：
   - 底盘微调前需检查云台状态：确认云台当前不在下降作业中（如 `arm` 未运动且 `z_cdeg` 处于顶部安全高度，避免爪子拖地或撞物料）。若云台未就绪，返回 `ROUTE_BUSY` 或 `ROUTE_BAD_STATE`。
4. **防重入**：
   - 若上一次微调仍在运行中，收到新的 `TYPE_VISION` 直接返回 `ROUTE_BUSY`。

---

### 3. 底盘微调执行流程与状态反馈

为了让树莓派精准判断“底盘微调什么时候走完、可以开始拍照/抓放”，**建议新增一个 `route_status.phase` 值**（无需改动 `TYPE_STATUS` 帧格式）：

- 现有 `route_status.phase`：`0 plan, 1 turn, 2 forward, 3 left, 4 work, 5 continuous path, 6 work alignment`
- **新增**：`phase = 7` 表示 **`FINE_TUNE`（视觉/雷达微调执行中）**

#### 推荐执行顺序（低速、防打滑）：
1. 收到合法 `TYPE_VISION` 后，保存本次微调目标 `(dx_mm, dy_mm, dyaw_cdeg, reset_odom)`，置 `route_status.phase = 7`，立即回复 `ACK (ROUTE_OK)`。
2. 在 `Route_Task()` 的 `ROUTE_WAIT_WORK` 分支中，如果 `phase == 7`，按顺序依次执行（**用低速 `fine_rpm = 15..25 rpm`，旋转用 `10..15 rpm`**）：
   - ① 若 `|dyaw_cdeg| > 30`（`> 0.3°`）：调用 `Chassis_TurnRelative(dyaw_cdeg * 0.01f, fine_turn_rpm)`；
   - ② 若 `|dx_mm| >= 3`：调用 `Chassis_MoveForwardHold((float)dx_mm, fine_move_rpm)`；
   - ③ 若 `|dy_mm| >= 3`：调用 `Chassis_MoveLeftHold((float)dy_mm, fine_move_rpm)`；
   - 每一步等待 `chassis_motion.state == CHASSIS_DONE` 再进下一步；若遇 `CHASSIS_FAULT` 则转 `route_fail(ROUTE_CHASSIS_FAULT)`。
3. **微调完成后（核心：清零累积误差）**：
   - 若 `confidence == 1000`（上位机确认已对齐到标准工位）：
     - 直接将 **`route_status.estimated_x_mm = goal.x_mm`**、**`route_status.estimated_y_mm = goal.y_mm`**（即把本次之前所有路段累积的打滑误差彻底清零！）。
     - 若执行了 `dyaw` 对齐，同步刷新 `travel_yaw` / `anchor_raw_yaw` 基准，防止下一段开走时又转回歪角度。
   - 若微调后不要求重置真值（例如只是中间临时微调），则正常累加本次实际位移或保持坐标。
   - 最后将 **`route_status.phase` 恢复为 `4`（`work`）**。
4. **上位机侧判断完成的方式**：
   - 树莓派发完 `TYPE_VISION` 收到 `ROUTE_OK` 后，轮询 `TYPE_STATUS`：先看到 `phase == 7`（或短暂微调已结束），等 `state == ROUTE_WAIT_WORK && phase == 4` 时，即确认底盘停稳到位，再进行下一次拍照复核或直接启动云台抓放。

---

## 二、6 kg 麦轮车防打滑与里程计基础优化（强烈建议同步改）

微调接口负责“到站归零误差”，但**路上不碰黄色禁区**还需要把电控底层最明显的 4 处打滑诱因一起修掉：

### 1. 标定纵横滑移比例系数（`Core/Src/chassis_motion.c:13`）
当前代码为默认值 `1.0f`：
```c
volatile ChassisConfig_t chassis_config = {
    {1, 2, 4, 3}, {1, -1, 1, -1}, 76.0f, 1.0f, 200, 16, 1.0f, 1.0f
};
// 最后两个参数为 forward_correction, left_correction
```
- **标定方法**：满载 6 kg 在比赛同款地面上，分别发 3 次直行 `1000 mm` 和横移 `1000 mm`，用卷尺量实际移动距离 `L_real`：
  - `forward_correction = 1000.0f / L_real_forward`
  - `left_correction = 1000.0f / L_real_left`（6 kg 麦轮横移通常在 `1.05 ~ 1.15` 之间）
- 填入 `chassis_config` 后，单段长距离的系统性欠跑/过跑会立刻消除。

### 2. 降低 6 kg 车体的加速度斜坡与运行转速（`Core/Src/chassis_heading.c:16`）
当前默认值对 6 kg 车过猛：
```c
volatile ChassisHeadingConfig_t chassis_heading_config = {
    0.20f, 1.5f, 0.0f, 12.0f, 120.0f, 3.0f, 1.0f, 20.0f, -1
};
// 第 5 个参数 ramp_rpm_per_s = 120.0f
```
- **建议调整**：
  - `ramp_rpm_per_s`：从 `120.0f` 降至 **`50.0f ~ 65.0f`**（起步/刹车不打滑，编码器才可信）。
  - 行驶 `move_rpm`：从 `100` 降至 **`65 ~ 80`**；`Emm_V5_Vel_Control` 如电机固件支持平滑加速度挡位，也可避免传 `0` 硬切。

### 3. 拐弯先关闭连续过弯，改为定点停稳变向（`Core/Src/route.c:23`）
- 当前 `route_continuous_enabled = 1U`，6 kg 车带速直角变向时麦轮侧向惯性打滑非常严重。
- **建议**：先改为 `route_continuous_enabled = 0U`（或在拐角强制 `corner_rpm = 0` 停稳再换向），优先保证全程不碰黄色禁区，稳了之后再提速。

### 4. 检查 `WAIT_WORK` 到站位置容差与分段重规划
- 今天（12/04 14:13）日志在粗加工区（`work_id=103`）出现 `x_mm=1219`（比目标 `1200` 偏 `19 mm`）触发上位机 `WAIT_WORK position outside arrival tolerance` 停机。
- 原因是单段长直行 `1694 mm` + 180° 原地旋转后，旋转期间的轮子轻微错动带偏了 `estimated_x_mm` 19 mm，而 `route.c` 在 `phase==6` 转完后没有再补一小段平移就直接进了 `WAIT_WORK`。
- **建议**：在 `phase==6` 转向完成后，若 `dx² + dy² > position_tolerance_mm²`，允许再补走一次修正（或结合上面的 `TYPE_VISION` 到站微调，由视觉/雷达统一收尾）。

---

## 三、联调验收清单（电控改完后双方一起测）

1. **单次微调测试**：停在粗加工区（`work_id=103`）进入 `ROUTE_WAIT_WORK`，上位机发 `TYPE_VISION(dx=+30, dy=-20, dyaw=0, conf=1000)` → 电控 `phase` 切 `7` → 低速前移 `30 mm`、右移 `20 mm` → `estimated_x/y` 重置为工位标准值 → `phase` 回 `4`。
2. **启停区测试**：路线终点 `work_id=108` 进入 `ROUTE_WAIT_WORK` → 上位机通过雷达点云算出偏差并发送 `TYPE_VISION` → 电控微调入框 → 上位机发 `TYPE_WORK_DONE` → 路线进入 `ROUTE_DONE`。
3. **超限与互锁测试**：发 `dx=300` 应返回 `ROUTE_BAD_VALUE` 且不动；微调执行中重复发送应返回 `ROUTE_BUSY`。
