# SteerSentry_2026
## 头部云台主控说明文档
### 第一部分 任务函数所在位置
![alt text](Picture/image.png)
所有任务函数除Safe 和 IMU 之外都在TASK文件里
### 第二部分 常见程序卡死位置
#### 1.陀螺仪初始化卡死，如果陀螺仪初始化过不去会在这个循环里
![alt text](Picture/image-1.png)
#### 2.初始化之后，电机归位函数
![alt text](Picture/image-2.png)

![alt text](Picture/image-4.png)
此函数会强制要求PITCH电机必须在线，也就是说如果电机不在线会一直卡死在这个函数里，该函数绝对不能加在屏蔽中断的代码区间里，因为要求在执行这个函数期间必须能进入电机回调函数


### 第三部分 整体代码逻辑讲解
![alt text](Picture/image-5.png)
云台的切换模式是根据大YAW发送给云台的数据进行切换的，其中如果是想添加锁电机角度的模式只需要关注 JIANLU 这一个模式就好了，只要DT7 s1在中间位置 s2在上位置，就一直是检录模式，此模式下，左摇杆实现前后左右，右摇杆左右转的是大Yaw ,上下转的云台PITCH ，在检录模式下小YAW 是用的电机的角度，陀螺仪的速度，PITCH是全陀螺仪 

![alt text](Picture/image-6.png)

switch这几个模式切换只需要关注JIANLU 模式就好了 这个模式就是遥控器模式 只要把   PITCH 的陀螺仪角度改成编码器角度就好了，或者更干脆一点使用电机反馈的速度 ，这样的话需要改变PID的反馈值 还需要重新调一套完整的PID参数


### 第四部分 常见需要更改的地方
#### 1.APP文件的作用
![alt text](Picture/image-7.png)
Fire 是摩擦轮和拨弹盘的 ，Motor_Calc 是旧版本LQR和PID切换的目前没有用不需要管，Config 是所有电机的配置文件，包括PID配置，Ctrl是实现任务函数的地方 

#### 2.初始化
![alt text](Picture/image-8.png)
这其中最重要的就是更改PID反馈值得指针 只有用到这里的函数在可以改变反馈值指针 PITCH 得速度反馈值指针在PITCH电机的初始化里


#### 3.电机计算
![alt text](Picture/image-9.png)
可以看到必须小Yaw电机在线才能进入计算函数
![alt text](Picture/image-10.png)
可以看到这里有一个Closed_Loop 这个可以通过函数设置 分为电机角度和陀螺仪角度 不同闭环会进入不同的条件下计算



#### 4.电机限位
此代码最难懂的就是它的电机限位 首先它PID计算用的陀螺仪角度，但是限位用却是电机角度 ，建议把所有电机限位的函数全部看一遍，因为锁电机角度主要改的是PITCH 所以可以只看PITCH的限位 YAW的限位不需要看，小YAW的限位跟大YAW也有关系，比较绕


### 新增电机自锁模式
通过这个函数实现PITCH电机的自锁切换
![alt text](Picture/image-12.png)
新增代码主要集中在MotorCalc里
![alt text](Picture/image-11.png)
通过标志位实现切换

---

## 第五部分 新手先看：TASK 与 APP 的关系

本工程中，`Task/` 负责“什么时候运行”，`App/` 负责“具体做什么”。新手阅读时建议沿着下面的调用链进入，不要一开始就钻进电机驱动或 HAL：

```text
FreeRTOS 调度器
    ↓
Task/SmallGimbal/SmallGimbal_Task.cpp
    ├─ SmallGimbal_Init()             初始化 APP、视觉、发射机构和电机
    ├─ Limit_Calibration_Blocking()   上电后执行 PITCH 机械限位校准
    └─ 每 1 ms 调用 TaskLoop()        云台主控制循环，约 1000 Hz
            ↓
App/SmallGimbal/SmallGimbal_Ctrl.cpp
    ├─ 收发视觉数据
    ├─ 读取大 Yaw 板下发信息
    ├─ 决定 JianLu / Vision / Scan / Keep 模式
    ├─ 生成云台与发射命令
    ├─ 计算并发送电机控制量
    └─ 向大 Yaw 板回传信息
```

### 5.1 TASK 文件

| 文件 | 作用 | 新手需要关注的内容 |
| --- | --- | --- |
| `Task/Init/Task_Init.cpp` | 调度器启动前预初始化 DWT | 避免多个任务首次并发访问 DWT 单例导致 IMU 初始化异常 |
| `Task/SmallGimbal/SmallGimbal_Task.cpp` | 小云台任务入口 | 初始化、PITCH 限位校准以及 1 kHz 主循环 |
| `Task/SmallGimbal/SmallGimbal_Task.h` | 对外声明任务入口 | 提供给 FreeRTOS/CubeMX 任务创建代码调用 |

任务运行信息：

```text
任务名称：SmallGimbal_Task
任务频率：约 1000 Hz（循环末尾 vTaskDelay(1)）
输入数据：视觉接收数据、大 Yaw 板 CAN 数据、IMU 与电机反馈
输出数据：电机控制量、视觉发送帧、大 Yaw 板 CAN 回传帧
是否阻塞：正常循环不长时间阻塞；启动阶段的限位校准会阻塞等待
共享资源：视觉 FIFO、Visual_Rx/Visual_Tx、CAN 收发缓存、电机反馈数据
```

注意：`Limit_Calibration_Blocking()` 必须在电机反馈中断能够正常进入时运行。PITCH 电机不在线或反馈异常时，任务会停留在校准阶段。

### 5.2 APP 文件

| 文件 | 作用 |
| --- | --- |
| `App/SmallGimbal/SmallGimbal_Ctrl.hpp/.cpp` | 小云台核心业务：模式切换、角度控制、视觉数据使用、板间通信和发射条件判断 |
| `App/SmallGimbal/SmallGimbal_Config.hpp/.cpp` | PITCH、YAW、左右摩擦轮和拨弹盘电机配置，包括 CAN ID、PID 与输出限幅 |
| `App/SmallGimbal/Fire.hpp/.cpp` | 摩擦轮和拨弹盘状态机、单发/连发以及卡弹回退 |
| `App/SmallGimbal/FrictionSpeedLimiter.hpp` | 根据剩余允许发弹量限制摩擦轮速度 |
| `App/SmallGimbal/Motor_Calc.hpp/.cpp` | 旧版电机计算相关代码，当前主控制重点不在这里 |
| `App/Vision/visual_config.h` | 视觉收发协议结构体 |
| `App/Vision/Vision.h/.c` | 视觉 FIFO 初始化、协议解析与 USB CDC 发送 |

`SmallGimbal_Ctrl_c::TaskLoop()` 是理解整个 APP 的首要入口。推荐按以下顺序阅读：

1. `Init()`：确认各模块、回调和 CAN 通信对象如何创建。
2. `TaskLoop()`：确认每一周期的数据流和模式切换。
3. `MotorCalc()` / `MotorCtrl()`：确认目标角如何转换成电机输出。
4. `Send_to_BigYaw()`：确认小云台向其他板件回传什么。
5. `Fire.cpp`：最后单独理解发射状态机。

---

## 第六部分 TASK / APP 与视觉通信

视觉上位机通过 **USB CDC** 与小云台通信。当前实现没有单独创建视觉任务，视觉收发直接放在 `SmallGimbal_Ctrl_c::TaskLoop()` 中，以减少额外调度并保持通信连续。

### 6.1 视觉接收链路

```text
视觉上位机发送 USB 数据
    ↓
USB_DEVICE/App/usbd_cdc_if.c
CDC_Receive_FS()
    ↓ 将本次收到的字节写入 FIFO
App/Vision/Vision.c 中的 usb_info（96 字节）
    ↓ TaskLoop() 每周期调用
Virtual_recive()
    ↓ 解析成功
Visual_Rx
    ↓
模式选择、目标角、前馈量和开火条件
```

接收帧固定为 **39 字节**，采用 1 字节对齐，帧头为 `0xFF`，帧尾为 `0xFE`。字段定义位于 `App/Vision/visual_config.h`：

| 字段 | 类型 | 作用 |
| --- | --- | --- |
| `header` | `uint8_t` | 帧头，应为 `0xFF` |
| `fire_flag` | `uint8_t` | 视觉侧发射标志 |
| `pitch` / `yaw` | `float` | 视觉解算后的目标角 |
| `pitch_vel` / `yaw_vel` | `float` | 目标角速度，用于速度前馈 |
| `pitch_acc` / `yaw_acc` | `float` | 目标角加速度，用于电流/加速度前馈 |
| `distance` | `float` | 目标距离；大于 0 表示存在有效目标，普通开火还受 `MAX_FIRE_DISTANCE` 限制 |
| `yaw_of_Emery_Center` | `float` | 指向敌方旋转中心的 Yaw 角 |
| `attack_mode` | `uint8_t` | 视觉攻击模式，代码注释约定定头为 2、摆头为 1 |
| `armor_ID` | `uint8_t` | 当前识别到的装甲板/机器人编号 |
| `armor_nums` | `uint8_t` | 识别到的装甲板数量 |
| `big_yaw_cmd` | `uint8_t` | 视觉全向感知标志，回传给大 Yaw 板 |
| `trailer` | `uint8_t` | 帧尾，应为 `0xFE` |

`Virtual_recive()` 连续收到 30 帧头尾正确的数据后才将返回值置 1。`TaskLoop()` 用该返回值参与普通视觉连发判断；每次成功解析还会通过 `Have_Visual_Com->Online()` 刷新视觉在线状态。视觉数据超时后，安全任务会清除接收数据，避免继续使用旧目标。

### 6.2 视觉发送链路

`TaskLoop()` 每周期调用 `Virtual_send()`，通过 `CDC_Transmit_FS()` 发送 **23 字节**数据：

| 字段 | 作用 |
| --- | --- |
| `header` / `trailer` | 固定为 `0xFF` / `0xFE` |
| `Roll` / `Pitch` / `Yaw` | 当前 IMU/云台姿态；Pitch 会叠加 `Send_Pitch_Compeny` |
| `bullet_speed` | 大 Yaw 板下发的弹速，接收后除以 100 转为 `reload_speed` |
| `detect_color` | 敌方颜色，当前调用固定发送 1 |
| `mode` | 1：普通自瞄；2：小符；4：前哨站预瞄 |
| `reset_tracker` | 重置视觉跟踪器，当前固定为 0 |
| `fired` | 发射反馈，当前固定为 0 |
| `is_aiming` | 协议保留字段，当前发送函数没有单独赋值 |

视觉模式并不等于“视觉一发命令就立即开火”。最终开火还会同时受到目标距离、装甲板编号、敌方无敌状态、角度误差、枪管热量、大 Yaw 板 `Shoot_Cmd` 以及视觉通信稳定状态等条件限制。

---

## 第七部分 板件通信（小云台板 ↔ 大 Yaw 板）

板间通信在 `SmallGimbal_Ctrl_c::Init()` 中通过 `BSP_n::Can_c` 创建：

```text
CAN 外设：CAN1
小云台发送 ID：0x520
小云台接收 ID：0x666
帧类型：标准帧
接收长度：8 字节
发送长度：7 字节
发送周期：大于 10 ms 发送一次，约 100 Hz
```

### 7.1 大 Yaw 板发送给小云台板

CAN ID `0x666` 的接收回调为 `Info_Receive_Deal()`。回调只完成 8 字节复制和少量数据换算，主要业务判断仍放在 `TaskLoop()` 中。

接收联合体为 `BigGimbal_Send_SmallGimbal_Info_t`，重点字段如下：

| 字段 | 小云台中的用途 |
| --- | --- |
| `Yaw_Rangle` | 选择小 Yaw 可运动范围 |
| `Fire_Hot` | 发射热量限制；当前多处以 `< 8` 作为允许条件 |
| `Shoot_Ready` | 是否启动摩擦轮准备状态 |
| `Shoot_Cmd` | 发射总指令 |
| `JianLu` | 进入检录/遥控模式 |
| `Woring` | 云台总工作使能（变量名沿用源码拼写） |
| `Can_Fire` | 裁判系统允许发射标志；当前主要判断代码保留为注释方案 |
| `Being_Attack` | 受击后进入扫描逻辑 |
| `Navi_Mode` | 导航模式，影响云台保持方式 |
| `pre_aim_small_device` | 小符预瞄模式 |
| `allowance_17mm` | 17 mm 弹丸剩余允许发射量，传给 `Fire` 限制摩擦轮速度 |
| `Pitch_CH` | 遥控器 PITCH 通道，接收后减去 660 得到居中值 |
| `OutPost_Aim_In_Advance` | 前哨站预瞄模式，同时发送给视觉改变工作模式 |
| `vision_manual` | 小符模式下选择手动单发或自动定时单发 |
| `reload_speed` | 当前弹速，接收值除以 100 后发送给视觉 |
| `manual_single_shot` | 非视觉模式下选择单发或连发 |
| `robot_x_AgainstHarm` | 对应敌方机器人是否处于无敌状态，决定是否进入视觉攻击 |

### 7.2 小云台板发送给大 Yaw 板

`Send_to_BigYaw()` 组装 `BigGimbal_Receive_SmallGimbal_Info_t`，通过 CAN ID `0x520` 回传：

| 字段 | 作用 |
| --- | --- |
| `emery_offset_angle` | 根据视觉目标中心和小 Yaw 位置计算出的敌方方向偏移角 |
| `yaw_angle[2]` | 小 Yaw 相对角度乘 100 后转为 `int16_t`，按小端序发送；1 LSB = 0.01° |
| `feed_cmd` | 敌方方向偏移角是否有效；无目标或 Yaw 掉线时清零 |
| `yaw_big_turn` | 视觉 `big_yaw_cmd` 的转发结果，用于通知大 Yaw 执行全向转动 |

板间通信的数据流可以概括为：

```text
大 Yaw 板
  ├─ 下发：工作模式、遥控量、发射条件、热量、弹速、无敌状态
  ↓ CAN 0x666
小云台 TaskLoop
  ├─ 决定云台模式和发射行为
  ├─ 将弹速/预瞄模式转发给视觉
  └─ 结合视觉结果计算敌方方向
  ↓ CAN 0x520
大 Yaw 板
  └─ 接收敌方偏角、小 Yaw 角度和全向转动命令
```

---

## 第八部分 Fire 文件与发射流程

发射机构由 `App/SmallGimbal/Fire.hpp` 和 `App/SmallGimbal/Fire.cpp` 管理，包括左右摩擦轮和拨弹盘三个电机。

### 8.1 三个电机

| 成员 | 电机 | 作用 |
| --- | --- | --- |
| `L_Motor` | 左摩擦轮 M3508 | 提供弹丸出口速度 |
| `R_Motor` | 右摩擦轮 M3508 | 与左摩擦轮反向旋转，提供弹丸出口速度 |
| `F_Motor` | 拨弹盘 M2006 | 将弹丸送入摩擦轮 |

它们的 PID、CAN ID、方向和输出限幅不在 `Fire.cpp` 中配置，而在 `SmallGimbal_Config.cpp` 中统一定义。

### 8.2 发射状态机

| 状态 | 行为 |
| --- | --- |
| `NoWork` | 摩擦轮停止，拨弹盘开环输出 0 |
| `Ready` | 摩擦轮转到 `ReadySpeed`，拨弹盘保持停止 |
| `ShootSpeed` | 摩擦轮保持转动，拨弹盘使用速度环连续发射 |
| `ShootPos` | 摩擦轮保持转动，拨弹盘使用位置环执行单发/定量发射 |
| `Return` | 检测到卡弹后，拨弹盘反向开环回退，结束后回到 `Ready` |

`Fire_state_e` 中还保留了 `Shoot` 枚举值，但当前 `Motor_Calc()` 没有对应处理分支，新手不要把它当作现行发射入口。

常用接口：

| 接口 | 作用 |
| --- | --- |
| `Init()` | 创建三个电机对象、使能电机并同步拨弹盘当前位置 |
| `Ready(bool)` | 根据上层 `Shoot_Ready` 指令启停摩擦轮准备状态 |
| `ShootOne(bool)` | 对输入做上升沿检测，每次有效上升沿推进一个拨弹编码器步长 |
| `ShootSpeedMode(bool)` | 切换拨弹盘速度环，实现连续发射 |
| `ShootSome(uint8_t)` | 按数量增加目标角，实现定量发射；当前主循环未直接调用 |
| `ShootContinuous_HaveInterval()` | 按 `frequency` 控制发射间隔；当前主循环未直接调用 |
| `Friction_LimitSpeed(float)` | 根据 `allowance_17mm` 限制摩擦轮目标速度 |
| `Motor_Calc()` | 每个云台控制周期执行状态机并写入三个电机目标值 |

### 8.3 从指令到电机的完整发射链路

```text
大 Yaw 板下发 Shoot_Ready / Shoot_Cmd / Fire_Hot 等信息
    ↓
TaskLoop() 选择 JianLu / Vision / Scan / Keep 模式
    ↓
结合视觉瞄准误差、通信稳定性、热量和模式生成 ShootCmd
    ↓
Fire.Ready() + Fire.ShootOne() 或 Fire.ShootSpeedMode()
    ↓
Fire.Motor_Calc() 更新摩擦轮与拨弹盘目标
    ↓
SmallGimbal_Ctrl_c::MotorCtrl()
    ↓
统一计算 PID 并通过 CAN 发送电机控制量
```

单发模式下，`ShootOne()` 只响应 `false → true` 的上升沿。如果上层一直保持 `true`，不会不断追加单发目标。普通视觉模式下，代码使用 `Virtual_recive()` 返回的连续有效帧标志参与连发许可；小符自动模式则使用约 600 ms 的单发间隔。

### 8.4 卡弹处理

`ShootSpeed` 和 `ShootPos` 状态都会检查拨弹盘电机的 `force_feedback`：

1. 反馈值连续高于 `JamTorqueThreshold`（当前默认 8800）约 0.2 s，判定卡弹。
2. 状态切换到 `Return`。
3. 拨弹盘以开环负电流回退，当前默认回退电流 3000、计数 100 个控制周期。
4. 回退结束后自动回到 `Ready`，等待下一次发射命令。

调试发射问题时，建议在 Ozone 中同时观察：

```text
Fire.State
Fire.ReadySpeed
Fire.ShootSpeed
Fire.ShootNumWhere
Fire.JamCurrentOverStartTime
Fire.ReturnTime
Fire.F_Motor->motor_data_.motor_raw_data.force_feedback
Receive_Big_Info.Struct.Shoot_Ready
Receive_Big_Info.Struct.Shoot_Cmd
Receive_Big_Info.Struct.Fire_Hot
Visual_Rx.fire_flag
shoot_cmd_flag
```

---

## 第九部分 新手排查顺序

遇到“云台不动、视觉不跟踪或不能发射”时，建议按数据流从上到下排查：

1. 确认 `SmallGimbal_Task` 已进入循环，且没有卡在 PITCH 限位校准。
2. 确认 CAN ID `0x666` 正常接收，`Receive_Big_Info.Struct.Woring` 为 1。
3. 确认 USB 接收回调持续向 `usb_info` 写入数据，视觉帧头尾和 39 字节长度正确。
4. 确认 `Visual_Rx.distance`、目标角和 `armor_ID` 合理，视觉在线安全任务没有超时。
5. 确认当前 `Mode` 与预期一致，并检查 `ShootCmd` 是在哪个条件被清零。
6. 确认 `Shoot_Ready` 已使 `Fire.State` 进入 `Ready`，再检查热量、上升沿或连续有效帧条件。
7. 最后检查摩擦轮和拨弹盘在线状态、目标值、反馈电流以及是否进入 `Return`。

不要直接在 `main.c`、`can.c`、`usart.c` 或中断函数中加入业务判断。任务调度放在 `Task/`，云台、视觉和发射业务保持在现有 `App/` 文件中。

