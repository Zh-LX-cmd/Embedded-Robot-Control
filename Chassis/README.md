# SteerSentry 2026 底盘工程

本工程是 RoboMaster 哨兵机器人底盘控制程序，运行于 STM32H723，使用 STM32 HAL、FreeRTOS、ACE_ECF_26、C/C++、CMake 和 GCC。

这份文档面向刚加入队伍的成员，重点说明三件事：

1. `App/` 中每组代码负责什么。
2. 主要 FreeRTOS 任务如何调用这些代码。
3. 底盘与导航之间在哪里收发数据、当前具体收发什么。

> 工程约束：`Core/`、`Drivers/`、`USB_DEVICE/` 等 CubeMX 自动生成内容以及 `ACE_ECF_26/` 框架核心默认只读。业务功能优先在 `App/` 和 `Task/` 中完成，不要直接把业务逻辑写入 `main.c`、`freertos.c` 或外设初始化文件。

## 1. 先看懂整体运行流程

工程上电后的主要调用关系如下：

```text
main()
├─ CubeMX 生成的 HAL 与外设初始化
├─ Task_Init()
│  └─ ChassisInit()
│     └─ Chassis_Ctrl_c::Init()
│        ├─ 创建 4 个 M3508 行走电机实例
│        ├─ 创建 4 个 DM6220 舵向电机实例
│        ├─ 初始化 DR16、裁判系统和大 Yaw DM4310
│        ├─ 建立底盘—云台 FDCAN 通信
│        └─ 初始化底盘功率控制
└─ 启动 FreeRTOS 调度器
   ├─ StartDefaultTask()   → 初始化 USB Device
   ├─ ChassisCalc_Task()   → 模式选择、运动解算、电机控制、功率控制
   ├─ ChassisComm_Task()   → 电机发送、云台通信、导航 USB 收发
   ├─ UI_Task()            → 哨兵指令与导航路径转发到裁判系统
   └─ Safe_Task()          → ACE_ECF_26 安全/离线检测
```

理解代码时，建议先把 `Chassis_Ctrl_c` 看成整个底盘 App 层的核心对象。电机、裁判系统、遥控器、导航数据、云台通信数据和控制状态都汇总在该单例中。

## 2. 重点目录

```text
Chassis/
├─ App/                    # 本工程的应用与控制逻辑，本文重点
│  ├─ BigYaw/              # 大 Yaw 控制与控制器计算
│  ├─ Chassis/             # 底盘初始化、模式、运动解算和参数
│  ├─ DM/                  # 大 Yaw DM4310 的设备封装与配置
│  ├─ UI/                  # 裁判系统 UI、哨兵指令和路径发送
│  └─ USB/                 # 与导航上位机的 USB CDC 协议
├─ Task/                   # FreeRTOS 任务入口
├─ ACE_ECF_26/             # 框架、算法、BSP 和通用设备模块，默认只读
├─ Core/                   # CubeMX 生成的启动和外设代码，默认只读
├─ USB_DEVICE/             # CubeMX USB Device/CDC 代码，默认只读
├─ Tests/                  # 用户层测试
└─ CMakeLists.txt          # 构建入口，未经确认不要修改
```

## 3. App 层文件说明

### 3.1 `App/Chassis/`：底盘核心

这是新人最先需要阅读的目录。

| 文件 | 主要内容 | 关键入口 |
| --- | --- | --- |
| `Chassis_Ctrl.hpp` | 定义底盘核心单例、轮组编号、底盘—云台通信结构、导航数据和全部运行状态 | `Chassis_Ctrl_c`、`ChassisInit()`、`ChassisBehaviorChoose()`、`ChassisModeCalculation()`、`USB_RX_TX()` |
| `Chassis_Ctrl.cpp` | 创建电机和通信实例；选择模式；调度行为计算；控制与发送电机；向云台和导航发送信息 | `Chassis_Ctrl_c::Init()`、`SwitchChassisMode()`、`SendChassisToGimbal()` |
| `Chassis_Behavior.hpp` | 定义底盘模式枚举和各模式接口 | `Chassis_Behavior_e` |
| `Chassis_Behavior.cpp` | 实现全向移动、小陀螺、高速小陀螺、导航控制、受击模式、跟随、自锁及轮组运动学 | `F_Visual_Navigation_Mode()`、`F_Chassis_*()`、`ChassisForwardKinematicsCalc()` |
| `Chassis_Config.hpp` | 底盘尺寸、轮半径、速度换算、输出限幅和 PID 宏 | `WHEEL_BASE`、`TRACK_WIDTH`、`RADIUS_WHEEL` |
| `Chassis_Config.cpp` | M3508、DM6220、FDCAN、机械参数及速度/跟随 PID 的实例化配置 | `GetM3508ConfigPtr()`、`GetDM6220ConfigPtr()`、`GetChassisSpeedX()` |
| `Fire_Heat_Limit.hpp` | 根据裁判系统在线状态、比赛阶段、枪管热量、冷却值和冷却增益判断当前是否允许发射 | `FireHeatLimit_c::Update()` |

#### 底盘模式

`Chassis_Behavior_e` 当前定义了以下模式：

| 枚举值 | 模式 | 说明 |
| ---: | --- | --- |
| 0 | `Chassis_Zero_Force` | 无力模式，关闭或清零输出 |
| 1 | `Chassis_Omni_Move` | 全向移动 |
| 2 | `Chassis_Gyro_Spin` | 小陀螺 |
| 3 | `Chassis_High_Spin` | 高速小陀螺 |
| 4 | `Chassis_NAVI_Ctrl` | 导航控制平移和朝向 |
| 5 | `Chassis_Normal_Bit` | 受击相关运动模式 |
| 6 | `Chassis_Follow` | 底盘跟随云台 |
| 7 | `Chassis_Position_Lock` | 底盘自锁 |

遥控器右拨杆位于中间时，`ChassisBehaviorChoose()` 会进入导航/视觉选择逻辑，由导航发来的 `chassis_mode` 在模式 1～5 中选择。非法模式会把导航平移速度清零并退回全向移动模式。

#### 一次底盘控制循环做什么

`ChassisCalc_Task()` 每轮按以下顺序执行：

```text
ChassisBehaviorChoose()        选择并切换底盘模式
    ↓
ChassisModeCalculation()       读取遥控/导航速度，执行对应行为和轮组解算
    ↓
DjiMotorControl()              计算 M3508 PID
    ↓
ChassisDMControl()             分频计算 DM6220 控制量
    ↓
PowerCtrlLoop()                执行功率控制
    ↓
set_GiveCurrent()              把 PID 输出写入电机发送缓冲
```

在导航模式下，代码把 `navi_data.control.speed_y` 映射为底盘左右输入，把 `speed_x` 映射为底盘前后输入。`F_Chassis_NAVI_Ctrl()` 还会使用 `follow_angle` 计算旋转量，并结合云台—底盘夹角进行坐标转换和四轮转向解算。

### 3.2 `App/USB/`：导航通信

| 文件 | 主要内容 | 关键入口 |
| --- | --- | --- |
| `usb.hpp` | 定义导航接收包、控制/路径数据、底盘发送包及各类负载结构 | `Control_t`、`Path_t`、`RecievePacket`、`navi_t`、`navi_send_t` |
| `usb.cpp` | 解析导航数据；封装裁判系统、雷达、地图和底盘数据；管理发送缓存并调用 USB CDC | `USB_DataRecive()`、`Send_0x*()`、`Send_Chassis_Info()`、`SerialSendCache_send()` |

这里的 `USB` 指 STM32 USB CDC 虚拟串口，不是普通 UART。导航通信的完整流程见第 5 节。

### 3.3 `App/UI/`：裁判系统交互与路径转发

| 文件 | 主要内容 | 关键入口 |
| --- | --- | --- |
| `rm_cilent_ui.hpp` | 定义裁判系统 UI 帧、图形结构、哨兵自主指令和路径数据长度 | `Auto_sentry_cmd_Send()`、`Auto_Robot_Path_Send()` |
| `rm_cilent_ui.cpp` | 组装 CRC、交互数据帧、图形帧、哨兵指令和路径帧，通过裁判系统发送 | `Referee_Send_Frame()`、`Auto_sentry_cmd_Send()`、`Auto_Robot_Path_Send()` |

文件名中的 `cilent` 是仓库现有拼写，查找和包含时必须保持一致。

`UI_Task()` 会读取导航发来的姿态、能量机关预瞄和路径数据：

- 机器人死亡且裁判系统在线时，优先发送复活确认。
- 导航请求预瞄小能量机关且机关未激活时，发送激活确认。
- 其他情况把导航姿态转换为裁判系统的哨兵姿态位。
- 把导航提供的 16 组路径增量复制到裁判系统要求的 49 组数组，剩余位置补零后发送。

### 3.4 `App/DM/`：大 Yaw DM4310 封装

| 文件 | 主要内容 | 关键入口 |
| --- | --- | --- |
| `DM_Config.hpp/.cpp` | 配置大 Yaw DM4310 的 FDCAN3 ID、PID、MIT 范围和输出限制 | `GetBigYawPrameConfigPtr()`、`GetBigYawMotorConfigPtr()` |
| `DM_Ctrl.hpp/.cpp` | 封装 DM4310 初始化、MIT 控制发送、回调解析和角度归一化 | `DM_Motor_c::Init()`、`DM_Motor_c::SendCtrl()`、`YawCallBack()` |

需要特别区分：此目录配置的是大 Yaw 的 DM4310；底盘四个舵向 DM6220 的配置位于 `App/Chassis/Chassis_Config.cpp`。

`YawCallBack()` 收到 DM4310 反馈后，会更新 `Chassis_Ctrl_c::Gimbal_Chasssis_Angle`。该角度既用于底盘坐标变换，也会作为底盘状态的一部分发给导航。

### 3.5 `App/BigYaw/`：大 Yaw 主动控制

| 文件 | 主要内容 | 关键入口 |
| --- | --- | --- |
| `BigYaw_Ctrl.hpp/.cpp` | 大 Yaw 单例、目标角、工作状态、遥控增量、PID/MIT 输出和电机发送 | `BigYaw_Ctrl_c::Init()`、`TaskLoop()`、`MotorCalc()`、`MotorCtrl()` |
| `Motor_Calc.hpp/.cpp` | 可复用的 LQR、位置/速度双环 PID、积分项和滤波计算 | `LqrCalc()`、`PidCalc()` |

当前工程需要注意：

- `Task/BigYaw/BigYaw_Task.cpp` 中存在 1 ms 控制循环。
- `Task_Init.cpp` 中的 `BigYaw_Init()` 当前被注释。
- `Core/Src/freertos.c` 当前没有创建 `BigYaw_Task`。
- 但是 `Chassis_Ctrl_c::Init()` 会直接初始化 `DM_Motor_c`，用于获取大 Yaw 反馈和云台—底盘夹角。

因此，“读取大 Yaw 反馈”目前在底盘初始化链中启用，而 `BigYaw_Ctrl_c::TaskLoop()` 的主动角度控制任务目前没有进入实际调度。

## 4. 主要 Task

### 4.1 当前实际创建的任务

| 任务 | 循环节拍 | 主要输入 | 主要输出/职责 |
| --- | --- | --- | --- |
| `StartDefaultTask` | `osDelay(1)` | 无 | 启动 `MX_USB_DEVICE_Init()`，之后保持空循环 |
| `ChassisCalc_Task` | `vTaskDelay(1)` | 遥控器、导航、裁判系统、电机反馈 | 模式选择、运动解算、PID、功率控制；DM6220 控制按计数器约二分频 |
| `ChassisComm_Task` | `vTaskDelay(1)` | 电机状态、裁判数据、导航 USB、云台数据 | 发送电机报文、向云台发送状态、执行导航收发 |
| `UI_Task` | `vTaskDelay(1)` | 导航姿态/路径、裁判系统状态 | 发送复活、姿态、能量机关确认和路径数据 |
| `Safe_Task` | 由框架实现 | 已注册设备状态 | 离线检测和安全回调 |

这些任务当前都以 `osPriorityNormal` 创建。`vTaskDelay(1)` 表示延迟 1 个 RTOS tick；只有当 tick 为 1 ms 时才对应约 1 kHz，调试时不要只依据源码注释判断实际频率。

### 4.2 `Task_Init()`

`Task_Init()` 在 HAL 外设初始化之后、FreeRTOS 调度开始之前执行。当前流程会暂时关闭中断，调用 `ChassisInit()`，再重新开启中断。

初始化期间主要完成：

- 获取底盘参数和 PID 配置。
- 创建 M3508、DM6220、DR16、裁判系统、FDCAN 和安全检测实例。
- 绑定电机反馈指针并使能电机。
- 初始化大 Yaw DM4310 反馈链路。
- 初始化底盘功率控制。

### 4.3 `ChassisCalc_Task()`

这是主要计算任务。每轮执行底盘模式选择、行为计算和 M3508 PID；DM6220 控制报文计算使用 `dm_count` 每两轮执行一次。最后运行功率控制并把电流给定写入发送缓冲。

### 4.4 `ChassisComm_Task()`

这是主要通信任务，也是导航收发真正执行的位置。每轮顺序为：

```text
按计数分频发送底盘电机控制报文
    ↓
SendChassisToGimbal()     底盘 → 大云台，FDCAN3
    ↓
USB_RX_TX()               底盘 ↔ 导航，USB CDC
    ↓
vTaskDelay(1)
```

当裁判系统显示比赛中 HP 为 0 时，任务进入死亡状态；所有电机重新在线后清除死亡状态。死亡状态下不走正常电机控制报文发送分支，而是继续尝试使能电机。云台和导航通信仍继续执行。

### 4.5 `UI_Task()`

任务每 50 个循环切换一次发送时隙：一个时隙发送复活/能量机关/姿态指令，下一个时隙发送路径。若 tick 为 1 ms，则每类数据约每 100 ms 发送一次，即约 10 Hz。

### 4.6 `BigYaw_Task()`

任务文件已存在，设计为每轮调用 `BigYaw_Ctrl_c::TaskLoop()` 后延迟 1 tick，但当前没有在 FreeRTOS 初始化中创建，不能把它当作正在运行的任务。

## 5. 与导航通信

### 5.1 通信在哪里执行

USB 的底层启动和业务收发位于不同位置：

```text
StartDefaultTask()
└─ MX_USB_DEVICE_Init()                         只负责启动 USB Device

USB CDC 收到数据
└─ CDC_Receive_HS()                             底层回调，累计长度并置 temp1.flag
   └─ ChassisComm_Task()                        业务通信任务
      └─ USB_RX_TX()
         ├─ USB_DataRecive(&navi_data)          解析导航 → 底盘
         ├─ 每约 101 轮调用各 Send_*()          组装底盘 → 导航数据
         └─ SerialSendCache_send()              合并后调用 CDC_Transmit_HS()
```

也就是说：默认任务只初始化 USB，持续处理导航业务的是 `ChassisComm_Task()`。

### 5.2 导航发给底盘什么

接收包由 `RecievePacket` 定义：

```text
0xFF | id | Control_t 或 Path_t | 0xFE
```

结构体使用紧凑字节对齐。当前没有长度字段和 CRC，App 层只检查帧头 `0xFF`、帧尾 `0xFE` 和消息 ID。

#### ID 0：控制数据 `Control_t`

| 字段 | 含义 | 当前去向 |
| --- | --- | --- |
| `speed_x` | 前后平移输入 | 导航模式下进入底盘速度计算 |
| `speed_y` | 左右平移输入 | 导航模式下进入底盘速度计算 |
| `speed_rz` | 大 Yaw 旋转速度 | 转换后通过底盘—云台 FDCAN 数据转发 |
| `follow_angle` | 底盘跟随目标角，单位为度 | `F_Chassis_NAVI_Ctrl()` 计算底盘旋转量 |
| `chassis_mode` | 底盘模式 | `F_Visual_Navigation_Mode()` 选择模式 1～5 |
| `priority` | 导航/视觉优先级 | 转发给云台；0 为导航优先，1 为视觉优先 |
| `pre_aim` | 普通预瞄开关 | 转发给云台 |
| `pre_aim_small_device` | 小能量机关预瞄/激活请求 | 转发给云台，并供 `UI_Task()` 决策 |
| `posture` | 哨兵姿态 | `UI_Task()` 转换为裁判系统姿态指令 |
| `pitch_up_flag` | pitch/收腿控制标志 | 当前 App/Task 中只接收保存，尚未发现实际消费者 |

#### ID 1：路径数据 `Path_t`

| 字段 | 含义 | 当前去向 |
| --- | --- | --- |
| `intention` | 路径意图：忽略、攻击、防守或移动 | `UI_Task()` 转发给裁判系统 |
| `start_position_x/y` | 路径起点坐标 | `UI_Task()` 转发给裁判系统 |
| `delta_x[16]`、`delta_y[16]` | 16 组路径增量，单位为 dm | 补齐为 49 组后转发给裁判系统 |

接收到有效包后，数据写入 `Chassis_Ctrl_c::navi_data`。该对象同时被通信任务写入、底盘计算任务和 UI 任务读取，当前没有额外的队列或互斥封装，因此扩展协议时要注意多任务共享数据的一致性。

### 5.3 接收超时会怎样

`USB_DataRecive()` 每次由通信任务调用时都会增加 `Receive_count`；USB CDC 完成一包接收时会清零该计数。超过 250 个通信循环后，代码执行以下降级：

- `speed_x`、`speed_y`、`speed_rz` 和 `follow_angle` 清零。
- `priority` 恢复为导航优先。
- `pre_aim` 清零。
- `chassis_mode` 设置为 `Chassis_Omni_Move`。
- `posture` 设置为移动姿态 3。

若通信任务约 1 ms 一轮，这相当于约 0.25 s。源码注释中提到“自旋”，但当前实际赋值是 `Chassis_Omni_Move`，本文以执行代码为准。路径、`pre_aim_small_device` 和 `pitch_up_flag` 当前不会在该超时分支中清零。

### 5.4 底盘当前会发给导航什么

`USB_RX_TX()` 每轮先接收，然后令 `time_game` 加一；当 `time_game > 100` 时，把下表 8 类数据依次写入 2048 字节发送缓存，最后统一调用 `CDC_Transmit_HS()`。若通信任务约 1 ms 一轮，业务数据批次约为 10 Hz。

| USB 消息 ID | 当前发送内容 | 主要数据来源 |
| ---: | --- | --- |
| 1 | 比赛阶段、阶段剩余时间 | 裁判系统 `Game_Status` |
| 2 | 己方英雄/工程/步兵/哨兵/前哨/基地血量、敌方前哨/基地血量、伤害差值 | 裁判系统 `Robot_HP` |
| 4 | 机器人 ID、等级、当前/最大 HP、枪管冷却、热量上限、底盘功率上限 | 裁判系统 `Robot_Status` |
| 6 | 17 mm 弹丸余量、金币、当前枪管热量、当前哨兵姿态 | 裁判系统弹丸、热量和哨兵状态 |
| 3 | 场地事件位 | 裁判系统 `Event_Data` |
| 13 | 9 个机器人雷达信息、无人机起飞状态、前哨站摧毁状态 | 裁判交互数据，命令 ID `0x0207` |
| 8 | 新的地图目标点坐标 | 裁判系统 `map_download_` |
| 12 | 云台—底盘夹角、底盘速度、大小 Yaw 差角、底盘角速度、底盘功率 | 底盘反馈、云台反馈、超级电容数据 |

发送帧由 `navi_send_t` 定义：

```text
0xFF | id | 对应 Id* 负载所在的 union | 0xFE
```

所有子发送函数会先清空联合体，再填入对应负载，并把完整的 `navi_send_t` 写入批量发送缓存。

几个容易误解的细节：

- ID 8 的包会周期发送，但只有比赛中出现新的非零目标点时负载才带新坐标，否则该次负载为零。
- ID 13 使用最近保存的雷达交互数据。代码对底盘内部“敌方无敌状态”的使用设置了 1 s 有效期，但发给导航的 ID 13 缓存本身不会在超时函数中自动清零。
- ID 12 中 `Chassis_Vx` 和 `Chassis_Vy` 由底盘反馈量交叉映射后发送，这是当前坐标约定，联调时不要只按成员名字猜方向。

### 5.5 已定义但当前周期链路没有发送的内容

`usb.cpp` 还提供以下接口，但 `USB_RX_TX()` 当前没有调用它们：

| USB 消息 ID | 接口 | 内容 |
| ---: | --- | --- |
| 0 | `USB_DataSend_YawTheta()` | 单独发送大小 Yaw 差角 |
| 5 | `Send_0x0202()` | 缓冲能量和枪管热量 |
| 11 | `Send_0x0204()` | 恢复、冷却、防御、易伤、攻击等增益 |
| 7 | `Send_0x0209()` | RFID 状态 |
| 10 | `Send_debug()` | 调试浮点数据 |

判断“当前会不会发”时，应从 `Chassis_Ctrl.cpp` 的 `USB_RX_TX()` 调用链出发，而不能只看 `usb.hpp` 中是否声明了接口。

### 5.6 导航数据最终流向

```text
导航控制包 ID 0
├─ speed_x / speed_y ─────────→ ChassisCalc_Task → 底盘运动解算与电机
├─ follow_angle / chassis_mode → ChassisCalc_Task → 模式与旋转控制
├─ speed_rz / priority / pre_aim
│                              └→ ChassisComm_Task → FDCAN3 → 大云台
└─ posture / pre_aim_small_device
                               └→ UI_Task → 裁判系统哨兵指令

导航路径包 ID 1
└─ path ───────────────────────→ UI_Task → 补齐 49 点 → 裁判系统路径帧
```

## 6. 新人推荐阅读顺序

1. `Task/Init/Task_Init.cpp`：确认初始化入口。
2. `Task/Chassis/Chassis_Task.cpp`：看清“计算”和“通信”两条主循环。
3. `App/Chassis/Chassis_Ctrl.hpp`：认识核心对象和共享数据。
4. `App/Chassis/Chassis_Ctrl.cpp`：看初始化、模式调度、云台通信和 `USB_RX_TX()`。
5. `App/Chassis/Chassis_Behavior.cpp`：理解每种底盘模式的具体运动学。
6. `App/USB/usb.hpp` 与 `usb.cpp`：理解导航协议结构和收发内容。
7. `Task/UI/ui_task.cpp` 与 `App/UI/rm_cilent_ui.cpp`：理解导航路径和姿态如何进入裁判系统。
8. `App/Chassis/Chassis_Config.*`：最后再看电机、机械和 PID 参数。
9. 需要调试大 Yaw 时，再阅读 `App/DM/`、`App/BigYaw/` 和 `Task/BigYaw/`。

## 7. 常用调试观察点

使用 Ozone 调试时，可以优先观察：

| 变量 | 用途 |
| --- | --- |
| `Chassis_Ctrl_c::navi_data` | 确认导航控制包和路径包是否正确更新 |
| `Receive_count` | 判断导航数据是否持续到达、是否接近超时 |
| `SerialSendCache_size_cache` | 判断底盘是否正在组装发送批次 |
| `Chassis_Ctrl_c::Rc_Behavior` | 查看当前实际底盘模式 |
| `Chassis_Rc_x`、`Chassis_Rc_y` | 查看遥控/导航输入映射后的底盘输入 |
| `Chassis_Vx`、`Chassis_Vy`、`Chassis_Omega` | 查看运动解算前的底盘目标量 |
| `Feedback_Chassis_Vx/Vy/Omega` | 查看底盘正运动学反馈 |
| `Gimbal_Chasssis_Angle`、`yaw_theta` | 查看云台—底盘夹角和大小 Yaw 差角 |
| `control_hz`、`transmit_hz`、`ui_count` | 粗略确认主要任务是否持续运行 |

导航联调建议按以下顺序排查：

1. USB 是否完成枚举，`hUsbDeviceHS.dev_state` 是否为 `USBD_STATE_CONFIGURED`。
2. `CDC_Receive_HS()` 是否置位 `temp1.flag`。
3. `USB_DataRecive()` 是否把 ID 0/1 写入 `navi_data`。
4. `Rc_Behavior` 是否切换到期望模式。
5. `SerialSendCache_size_cache` 是否周期增长并在发送后归零。
6. 导航端是否按 `0xFF ... 0xFE` 和当前结构体紧凑布局解析。

## 8. 修改功能时去哪里

| 需求 | 优先修改位置 |
| --- | --- |
| 修改底盘运动模式或轮组解算 | `App/Chassis/Chassis_Behavior.*` |
| 修改机械尺寸、电机配置、PID 或限幅 | `App/Chassis/Chassis_Config.*` |
| 修改底盘初始化和控制调度 | `App/Chassis/Chassis_Ctrl.*` |
| 修改导航收发字段或消息 | `App/USB/usb.*`，并同步导航端协议 |
| 修改导航姿态、复活、能量机关或路径转发 | `Task/UI/ui_task.cpp`、`App/UI/rm_cilent_ui.*` |
| 修改大 Yaw DM4310 配置或反馈 | `App/DM/*` |
| 修改大 Yaw 主动控制算法 | `App/BigYaw/*` |
| 修改任务内调用节奏 | 对应 `Task/*`；不要直接改 CubeMX 生成文件 |

修改通信结构体时必须同步确认两端的字段顺序、字段宽度、浮点格式、字节序和紧凑对齐。当前协议没有 CRC 与显式长度字段，任何一端结构体不一致都可能使后续字段整体错位。

