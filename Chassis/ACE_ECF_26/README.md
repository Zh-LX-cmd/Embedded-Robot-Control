# ACE_ECF_26
## V26.1.2
作者 ：ACE 26赛季全体电控组成员
## 当前状态

- 仓库主标识版本：`ACE_ECF_CPP_V26.1.2`
- 代码包含 F4（CAN）与 H7（FDCAN）两套常见分支
- 部分模块仍在持续测试与迭代

ACE_ECF_26 是一个面向 RoboMaster 电控开发的 STM32 C/C++ 框架，采用 **Algorithm / Bsp / Module / App** 分层，支持按模块开关进行裁剪，便于在不同车型和硬件平台中复用。
## 版本说明
`ACE_ECF_CPP_V26.1.2` 
更新日期 `2026-05-7` 继续修复了串口双缓冲 DMA 异常，并增加了部分新功能
该版本为RMUC 2026 上场版本
`ACE_ECF_CPP_V26.1.1` 
更新日期 `2026-04-13` 修复了串口双缓冲 DMA 异常，并增加了部分新功能
`ACE_ECF_CPP_V26.1.0` 
该版本为RMUL 2026 上场版本，首次发布

### 更新内容
#### V26.1.2
- `Algorithm`：新增alpha-beta滤波算法
- `tof`:新增tfminiPlus测距
#### V26.1.1
- `Algorithm`：新增 `GravityComp`（重力补偿）模块实现与说明文档。
- `App/debug_light`：新增灯效队列能力（默认队列长度为 `3`），支持同优先级灯效按顺序播放；补充闪烁参数动态调整能力。
- `Module/motor`：修复电机错误灯效在部分 ID 条件下显示异常的问题。
- `Module/ws2812`：配合灯效能力增强，完善驱动侧行为。
- `Bsp/USART`：修复串口双缓冲 DMA 异常（`usart_hotfix` 已合入 `new_dev`）。
- `ecf_configList.h.example`：更新示例配置以匹配新增/调整后的模块能力。

### 必要说明

- `debug_light` 相关行为有升级：若业务依赖旧的单灯效流程，请检查任务调度与触发顺序是否符合预期。
- 闪烁周期配置过小（例如小于 `0.08f`）可能受控制频率影响导致显示不稳定，建议按硬件实测参数配置。
- 合并到 `main` 后，建议至少完成一次串口收发、灯效队列与电机错误灯场景回归测试。

## 目录结构

```text
Algorithm/   算法层（PID、LQR、Kalman、滤波、RLS、数学工具）
Bsp/         外设抽象层（CAN/FDCAN、USART、SPI、PWM、DWT、ADC、I2C、EXTI、FLASH）
Module/      设备模块层（电机、DR16、Referee、IMU、WS2812、Servo、Log...）
App/         应用组合层（robo_cmd、power_ctrl、safe_task、debug_light、music_task）
template/    CMake 接入模板
```
## 3. 模块清单、功能与版本号


## 3.1 Algorithm 层

| 模块 | 主要功能 | 版本 |
|---|---|---|
| `PID` | 反馈控制（位置/速度/电流等闭环） | `2.1` |
| `lqr` | LQR 控制器实现 | `1.1` |
| `kalman_filter` | 通用卡尔曼滤波 | `V1.2.2` |
| `quaternion_kalman` | 四元数 EKF 姿态估计 | `V1.2.0` |
| `ab_filter` | AB 滤波，支持 Predict/Correct 分离与外部变化率融合 | `v26.1.0` |
| `filter_alg` | 低通/滑动窗口等滤波工具 | `1.1` |
| `RLS` | 递推最小二乘相关矩阵/估计 | （未统一标注） |
| `user_maths` | 数学工具/FIFO 等通用函数 | `V1.0.0`（头文件）/`0.2 beta`（C实现） |
| `CRC` | CRC 校验实现 | （未标注） |

## 3.2 BSP 层

| 模块 | 主要功能 | 版本 |
|---|---|---|
| `CAN/can` | 经典 CAN 收发与分发 | `V26.0.1.1` |
| `CAN/fdcan` | FDCAN 收发，含 BusOff 恢复处理 | `V26.0.2.2` |
| `USART` | 串口通信封装（DMA/双缓冲等） | `V1.0` |
| `SPI` | SPI 设备通信接口 | `v26.1.0.0` |
| `PWM` | PWM 通道控制 | `v1.0` |
| `DWT` | 高精度计时/延时基准 | `V1.2` |
| `ADC` | 模拟采样 | `0.1` |
| `I2C` | I2C 总线访问 | `v0.1`（文件内含后续版本记录） |
| `EXTI` | 外部中断封装 | `V1.0` |
| `FLASH` | 内部 Flash 操作 | `v26.1.1.0` |

## 3.3 Module 层

| 模块 | 主要功能 | 版本 |
|---|---|---|
| `motor/DM` | 达妙电机驱动封装 | `v26.0.7.6` |
| `motor/DJI` | DJI 电机驱动封装 | `v26.0.7.6` |
| `motor/Cybergear` | Cybergear 电机驱动封装 | `V2.0` |
| `motor/Snail` | 蜗牛电机驱动 | （未标注） |
| `dr16` | DR16/DT7 遥控器解析 | `v26.1.4.2` |
| `referee/referee_new` | 新版裁判系统通信与数据处理 | `v26.2.0.0` |
| `imu` | BMI088 驱动及温控/校准流程 | `v26.0.1.0` |
| `ina226` | INA226 电流/功率监测 | （未标注） |
| `servo` | 舵机控制封装 | `v1.0` |
| `ws2812` | WS2812 灯效驱动 | 未标注（模板注释） |
| `log` | 日志抽象接口 | `v26.0.0.0` |
| `log/LocalFlash` | 本地 Flash 日志存储 | `v26.1.1.0` |
| `buzzer` | 蜂鸣器控制模块 | （未标注） |

## 3.4 App 层

| 模块 | 主要功能 | 版本 |
|---|---|---|
| `robo_cmd` | 输入设备到机器人控制命令的聚合/转换 | `v26.1.4.2` |
| `power_ctrl/RLS` | 基于 RLS 的功率限制策略 | （以文档/实现为准，未统一注释） |
| `power_ctrl/noRLS` | 非 RLS 功率限制策略 | `v26.0.0.0` |
| `safe_task` | 安全守护任务（掉线/异常保护） | `V1.0` |
| `debug_light` | 调试灯逻辑（配合 WS2812/PWM/SPI） | 未标注（模板注释） |
| `music_task` | 蜂鸣器曲目播放任务 | 未标注（模板注释） |

---
## 快速接入（新版）

运行ConfigFileGenerator.exe脚本执行程序

"环境文件配置"页面下，用哪个就勾哪个，注意F4和H7的区别

"CMakeList自定义"可以设置项目名称并添加你当前工程额外需要链接的文件夹

"ecf_configList编辑"可以修改各个模块用到的宏定义

点击生成后，会生成三个文件

- CMakeList.txt 生成在你选择的文件夹下
- ecf_configList 生成在当前文件夹下
- CFG_User.json 生成在ConfigFileGenerate/UserConfig中，用于储存你当前工程自定义的这套配置

## 快速接入（老版）

1. 用 **STM32CubeMX** 生成基础工程（时钟、GPIO、外设、HAL 启动文件）。
2. 将本仓库目录并入你的工程。
3. 参考 `template/CMakeLists.txt`：
   - 通过 `ADD_MODULE(NAME ON/OFF ...)` 控制模块启用；
   - 通过 `USER_ADD_DIR(...)` 加入目录源码。
4. 复制 `ecf_configList.h.example` 为项目配置头，并完成句柄映射和参数配置。
5. 编译验证后，再逐步开启更多模块。

## 常用模块开关示例

- `USE_DR16`
- `USE_REFEREE`
- `USE_IMU`
- `USE_DJI_MOTOR` / `USE_DM_MOTOR`
- `USE_POWER_CTRL_RLS` / `USE_POWER_CTRL_NORLS`
- `USE_DEBUG_LIGHT`
- `USE_LOCAL_FLASH_LOG`

## 芯片差异说明

- **STM32H7**：通常使用 `FDCAN`
- **STM32F4**：通常使用 `CAN`

请确保模块开关、外设句柄（`hfdcanx/hcanx/huartx/...`）与 CubeMX 生成代码一致。

## 文档

- 详细说明文档：[`docs/框架说明与使用指南.md`](docs/框架说明与使用指南.md)
- 部分模块目录内也提供独立说明（如 `App/power_ctrl/`、`Module/imu/`、`Bsp/USART/` 等）

## 维护建议

- 优先保持框架源码目录稳定，项目差异集中在配置头和业务任务层。
- 建议以“最小系统先跑通，再逐模块开启”的方式集成。
