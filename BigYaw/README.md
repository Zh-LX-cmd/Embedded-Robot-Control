# SteerSentry_2026 大 Yaw 控制说明

本文根据当前代码整理，重点说明大 Yaw 板与底盘板、小云台板之间的通信，以及不同状态下大 Yaw 目标角由谁控制。

## 1. 相关代码

| 文件 | 作用 |
| --- | --- |
| `Task/Init/Task_Init.cpp` | 创建大 Yaw 控制对象、遥控器和板间通信对象 |
| `Task/BigYaw/BigYaw_Task.cpp` | 等待 IMU 初始化，并以约 1 kHz 运行大 Yaw 控制循环 |
| `App/BigYaw/BigYaw_Ctrl.hpp` | 通信数据结构、状态变量和控制接口 |
| `App/BigYaw/BigYaw_Ctrl.cpp` | 板间通信回调、模式切换、目标角计算和电机输出 |
| `App/BigYaw/BigYaw_Config.cpp` | DM4310 的 CAN ID、PID 和输出限制 |

## 2. 初始化与任务执行

`Task_Init()` 在任务运行前调用 `BigYaw_Init()`，完成以下初始化：

- 初始化本机 DR16 遥控器。
- 在 FDCAN3 上建立大 Yaw 板与底盘板的通信。
- 在 FDCAN1 上建立大 Yaw 板与小云台板的通信。
- 创建受击转向、全向感知转向和小云台偏转等超时保护对象。

![Task_Init 初始化位置](picture/image-1.png)

IMU 必须在 RTOS 任务中初始化完成，因此 `BigYaw_Task()` 会先等待 `getImuPtr()->init_flag` 置位，再执行以下操作：

1. 取得 IMU 数据指针。
2. 初始化 DM4310 大 Yaw 电机。
3. 令 `Actual_Angle` 始终指向 IMU 的 `Yaw`。
4. 用当前 IMU yaw 初始化 `Target_Angle`。
5. 每隔约 1 ms 调用一次 `TaskLoop()`。

![大 Yaw 任务中的 IMU 初始化](picture/image.png)

> `Actual_Angle` 始终是 IMU yaw。编码器闭环不会改变这个指针，而是在 `MotorCalc()` 中改用 DM4310 的编码器角度计算位置误差。

## 3. 板间通信总览

```mermaid
flowchart LR
    C[底盘板\n遥控/导航/裁判系统信息]
    B[大 Yaw 板\n模式判断与 DM4310 控制]
    S[小云台板\n视觉、射击与小 yaw 状态]

    C -->|FDCAN3 RX 0x01\n2 个分包| B
    B -->|FDCAN3 TX 0x02\n底盘控制输入与相对角| C
    S -->|FDCAN1 RX 0x520\n目标偏角/转向请求| B
    B -->|FDCAN1 TX 0x666\n模式/火控/比赛信息| S
```

大 Yaw 板是两条链路的中间节点：底盘板把导航、遥控和裁判系统信息送到大 Yaw 板，大 Yaw 板再把小云台需要的信息转发出去；小云台板返回视觉偏角和转向请求，大 Yaw 板同时把小云台相对角转发给底盘板。

### 3.1 大 Yaw 板与底盘板

通信使用 **FDCAN3、标准帧、8 字节数据**。

| 方向 | CAN ID | 调用位置 | 说明 |
| --- | --- | --- | --- |
| 底盘板 → 大 Yaw 板 | `0x01` | 接收回调 `Chassis_Info_Receive_Deal()` | 接收两个分包，更新 `Ctrl_Info` |
| 大 Yaw 板 → 底盘板 | `0x02` | `Send_to_Chassis()` | 每两个控制周期发送一次，约 500 Hz |

#### 底盘板发送给大 Yaw 板

报文第 0 字节是分包号，其余 7 字节由位域压缩。

| 分包 | 主要字段 | 大 Yaw 板用途 |
| --- | --- | --- |
| `id = 0` | `ch0`、`BigYaw`、`ch4`、`rs2` | 保存底盘转发的通道值；其中 `BigYaw` 用作导航角度增量输入 |
| `id = 0` | `Being_hit_Num` | 表示受击装甲板编号，用于计算受击方向 |
| `id = 0` | `priority`、`pre_aim` | 选择视觉优先、导航优先或导航前哨站预瞄模式 |
| `id = 0` | `shooter_heat`、`is_over_fire`、`can_fire` | 枪管热量、超射速和是否允许开火 |
| `id = 0` | `robot_1/2/3/4/7` | 敌方机器人免伤状态 |
| `id = 0` | `my_color`、`OutPost_state`、`pre_aim_small_device` | 比赛颜色、前哨站状态和小装置预瞄状态 |
| `id = 1` | `rs1`、`ch1` | 补充遥控器开关和通道数据 |
| `id = 1` | `Being_hit_Count` | 计数增加时生成一次新的受击事件 |
| `id = 1` | `game_begin` | 只有对局开始后才允许累加导航角度 |
| `id = 1` | `reload_speed`、`allowance_17mm` | 发弹速度和 17 mm 剩余允许发弹量 |

接收回调只负责解析并更新 `Ctrl_Info`。真正的模式判断、抢占处理和目标角计算在下一次 `TaskLoop()` 中完成。

#### 大 Yaw 板发送给底盘板

大 Yaw 板发送以下 8 字节数据：

| 字段 | 来源 | 用途 |
| --- | --- | --- |
| `ch[0]` | 本机 DR16 `ch[2]` | 向底盘转发平移/底盘控制通道 |
| `ch[1]` | 本机 DR16 `ch[3]` | 向底盘转发平移/底盘控制通道 |
| `s[0]`、`s[1]` | 本机 DR16 `s1`、`s2` | 向底盘转发两个拨杆状态 |
| `yaw_angle[2]` | 小云台板反馈 | 把小 yaw 与大 yaw 的相对角原样转发给底盘板 |

### 3.2 大 Yaw 板与小云台板

通信使用 **FDCAN1、标准帧、8 字节数据**。

| 方向 | CAN ID | 调用位置 | 说明 |
| --- | --- | --- | --- |
| 小云台板 → 大 Yaw 板 | `0x520` | 接收回调 `SmallYaw_Info_Receive_Deal()` | 当前复制并使用前 7 字节 |
| 大 Yaw 板 → 小云台板 | `0x666` | `Send_to_SmallYaw()` | 每个控制周期发送一次，约 1 kHz |

#### 小云台板发送给大 Yaw 板

| 字段 | 含义 | 对大 Yaw 的影响 |
| --- | --- | --- |
| `emery_offset_angle` | 小云台识别目标后给出的敌人偏角，单位按双方协议约定 | `feed_cmd` 有效后，大 Yaw 目标角设置为“当前 IMU yaw + 该偏角” |
| `yaw_angle[2]` | 小 yaw 与大 yaw 的相对角，两个原始字节 | 大 Yaw 不解算，直接转发给底盘板 |
| `feed_cmd` | 请求大 Yaw 配合转向 | 将 `Yaw_Rangle` 切到 `Left`，并刷新 2 s 偏转保持计时 |
| `yaw_big_turn` | 全向感知请求掉头 | 满足条件时令目标角变为“当前 IMU yaw + 179.5°” |

当 `feed_cmd` 不再持续刷新时，`YawRangle_Offset_Time` 超时后会把 `Yaw_Rangle` 恢复为 `Normal`，小云台不再占用大 Yaw 目标角。

#### 大 Yaw 板发送给小云台板

| 字段组 | 主要字段 | 说明 |
| --- | --- | --- |
| 大 Yaw 状态 | `Yaw_Rangle`、`Woring`、`Being_Attack` | 当前偏转范围、是否有力、是否因受击请求小云台配合 |
| 模式 | `JianLu`、`Navi_Mode`、`OutPost_Aim_In_Advance`、`vision_manual` | 检录、导航、前哨站预瞄和视觉手动状态 |
| 射击控制 | `Shoot_Ready`、`Shoot_Cmd`、`manual_single_shot`、`Can_Fire` | 摩擦轮、射击方式和热量开火许可 |
| 裁判系统信息 | `Fire_Hot`、`allowance_17mm`、`reload_speed` | 热量、剩余允许发弹量和发弹速度 |
| 比赛信息 | `pre_aim_small_device`、`robot_1/2/3/4/7_AgainstHarm` | 预瞄状态和敌方免伤状态 |
| 手动输入 | `Pitch_CH` | 本机 DR16 pitch 通道 |

## 4. 大 Yaw 在什么时候由谁控制

大 Yaw 的控制分为三层：

1. **本机 DR16 决定是否有力，以及使用 IMU 还是编码器闭环。**
2. **当前模式和临时事件决定谁修改 `Target_Angle`。**
3. **`MotorCalc()` 根据闭环反馈计算误差，PID 最终向 DM4310 输出扭矩。**

### 4.1 本机 DR16 决定基础工作模式

代码以本机 DR16 的 `s2` 选择大模式，以 `s1` 细分检录模式。

| `s2` | `s1` | 状态 | 闭环反馈 | 正常目标角来源 | 电机状态 |
| --- | --- | --- | --- | --- | --- |
| 上 | 上 | 检录：底盘跟随 | IMU yaw | 本机 DR16 `ch[0]` | 有力，手动单发 |
| 上 | 下 | 检录：底盘小陀螺 | IMU yaw | 本机 DR16 `ch[0]` | 有力 |
| 上 | 中 | 检录：大 Yaw 自锁打弹 | DM4310 编码器角 | 本机 DR16 `ch[0]` | 有力 |
| 中 | 任意 | 导航/比赛模式 | IMU yaw | 导航、视觉偏转或自动转向 | 有力 |
| 下或其他组合 | 任意 | 无力模式 | 不参与有效控制 | 目标角同步为当前 IMU yaw | 输出扭矩为 0 |

如果本机 DR16 离线，`Working` 会被强制清零，大 Yaw 电机无力。也就是说，底盘板或小云台板可以修改导航和视觉相关目标，但不能越过本机遥控器的工作使能。

![闭环角度来源切换](picture/image-2.png)

### 4.2 检录模式：本机遥控器控制

当 `s2 = 上` 时进入检录模式，`Jian_Lu = true`：

- `Target_Angle` 只通过本机 DR16 `ch[0]` 按时间积分改变。
- `s1 = 上/下` 时使用 IMU yaw 作为位置反馈，适合底盘跟随或小陀螺。
- `s1 = 中` 时进入大 Yaw 电机自锁，使用 DM4310 编码器角作为位置反馈。
- 进入某个新闭环时，目标角会先同步到对应的当前角度，防止 IMU/编码器切换造成突跳。
- 视觉优先、导航优先、底盘导航增量、受击转向和全向感知均不接管目标角。

> 新增的大 Yaw 编码器自锁模式尚未上实车验证，可能存在问题。建议只在有急停开关、能够立即断力的条件下测试。

### 4.3 导航模式：正常情况下由谁控制

当 `s2 = 中` 时进入导航模式，固定使用 IMU yaw 闭环。底盘板提供的 `priority` 和 `pre_aim` 会选择 `Vision`、`Navigation` 或 `Navi_PreAim_and_SelfDefense`，并把相应模式位通知小云台板。

当前代码中，`Vision` 和 `Navigation` 对大 Yaw 目标角的处理相同，实际控制权按下面的优先关系决定：

| 优先级 | 条件 | 控制者 | 对 `Target_Angle` 的操作 |
| --- | --- | --- | --- |
| 1 | 小云台 `feed_cmd` 有效，`Yaw_Rangle == Left` | 小云台板 | 每周期设置为“当前 IMU yaw + `emery_offset_angle`” |
| 2 | 新受击事件通过条件检查 | 大 Yaw 板自动响应，方向信息来自底盘板 | 设置为计算出的受击方位 |
| 3 | 小云台 `yaw_big_turn` 出现有效上升沿 | 大 Yaw 板自动响应，请求来自小云台板 | 设置为“当前 IMU yaw + 179.5°” |
| 4 | `game_begin = 1` 且不在等待自动转向到位 | 底盘板导航输入 | 按 `Ctrl_Info.ch[2]` 和时间增量累加目标角 |
| 5 | 未被小云台偏转接管 | 本机 DR16 | 本机 `ch[0]` 仍可按时间增量微调目标角 |

受击转向和全向感知转向发生后，`Auto_Turn_Waiting` 会暂时阻止底盘导航角度继续累加；当角度误差进入 ±1°，或等待超过 2 s，导航累加恢复。该等待不会屏蔽本机 DR16 的微调。

### 4.4 自动转向的抑制和互斥

以下状态会抑制受击转向和全向感知掉头：

- 底盘板设置 `pre_aim = 1`，即导航前哨站预瞄模式。
- `pre_aim_small_device = 1`，即小装置预瞄状态。

自动转向之间还有以下互斥关系：

- 同一周期发生受击时，不再执行全向感知掉头。
- 小云台已经通过 `feed_cmd` 接管偏转时，不执行受击转向或 180° 掉头。
- 全向感知只响应 `yaw_big_turn` 的上升沿，并有 1 s 冷却时间。
- 受击转向会在短时间内屏蔽相差过大的其他受击方向，避免连续受击造成来回摆动。

### 4.5 最终电机输出

![MotorCalc 中的闭环切换](picture/image-3.png)

`MotorCalc()` 根据 `Closed_Loop` 选择反馈量：

| 闭环 | 位置误差 |
| --- | --- |
| `Encoder` | `Target_Angle - DM4310 relative_angle_180`，按 ±180° 最短角计算 |
| `Imu` | `Target_Angle - Actual_Angle`，按 ±180° 最短角计算 |

当 `Working = true` 时，位置误差经过电机 PID 计算，结果作为 MIT 模式扭矩指令发送给 DM4310；当 `Working = false` 时，扭矩指令固定为 0。控制循环还会每 1000 次重新发送一次电机使能命令，降低电机偶发掉线后的失控风险。

## 5. 联调注意事项

- 当前底盘板通信接收处只有“后续增加通信掉线检测”的注释，尚未看到超时后清空导航或裁判数据的处理。
- 大 Yaw 与小云台报文结构依赖 C++ 位域和 1 字节对齐，两个板必须使用完全一致的字段顺序、位宽和编译器约定。
- 小云台返回的 `emery_offset_angle` 单位和正方向必须与大 Yaw 的 IMU yaw 约定一致，否则会出现反向跟随或比例错误。
- `yaw_angle[2]` 当前只做原始字节转发，大 Yaw 板不负责大小端转换或角度缩放。
- README 中的约 1 kHz/500 Hz 是根据 `vTaskDelay(1)` 和发送分频推算；实际周期会受到 RTOS tick、任务调度和总线负载影响。
- 自锁模式未实车验证，首次测试必须限制输出，并确保急停可用。
