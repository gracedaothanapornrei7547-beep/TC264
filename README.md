# 第21届全国大学生智能汽车竞赛 - 单车定向组控制系统工程 (Infineon TC264)

本项目为**第21届全国大学生智能汽车竞赛——单车定向组（室外操场、无飞轮纯转向自平衡两轮车）**的完整嵌入式控制工程源码，基于**英飞凌 AURIX™ TC264D（双核 TriCore）**与逐飞开源库开发。

工程严格遵循第 21 届竞赛规则（无动量飞轮、无负压吸附、标准窄胎、非 RTK 导航），采用**六层模块化架构（`code/` 内按 `driver/`、`debug/`、`algorithm/`、`app/` 四层解耦）**与**前轮转向自平衡（Steer-into-Fall）+ 增广 Stanley + 双曲率前馈 + 物理临界增益调度**控制体系，将省赛三个科目（直线往返竞速、八字慢速绕桩、坡道草地锥桶往返）集成于统一的双核实时固件中，在 AURIX Development Studio 中可直接导入编译烧录。

---

## 一、 系统架构与硬件配置

### 1. 硬件清单与引脚分配

| 模块名称 | 型号 / 规格 | 接口 / 引脚 | 所属核心 | 功能说明 |
| :--- | :--- | :--- | :--- | :--- |
| **主控芯片** | Infineon AURIX™ TC264D | 双核 TriCore (`--fp-model=fastSingle`) | CPU0 + CPU1 | 全工程统一采用 UTF-8、`float` 与单精度 `f` 后缀数学函数，充分发挥硬件 FPU 算力 |
| **姿态传感器** | 逐飞 IMU660RB（六轴） | 硬件 SPI0 | **CPU0 独占** | 1ms Mahony 四元数姿态解算 + 倾斜补偿地理系航向积分 + 纵向坡度角解算 |
| **转向执行器** | 高速数字舵机（默认 200Hz） | `ATOM2_CH1_P33_5` | **CPU0 独占** | 唯一平衡与转向执行器（中位 `92.5°`，限幅 `37.5°~147.5°`，支持宏切 50Hz） |
| **动力电机驱动** | 逐飞双路小无刷电调 | `UART3 (P15_6 / P15_7)` | **CPU0 TX / CPU1 RX** | 460800 bps 闭环驱动后轮并回传速度脉冲，内置 200ms 断流心跳自动重发 |
| **人机交互屏幕** | 1.14 寸 IPS114 彩屏 (240×135) | 硬件 SPI2 | **CPU1 独占** | ~20Hz 实时刷新科目相位、姿态、航向、车速、坐标、横向偏差与电机占空比 |
| **交互按键** | 板载 4 路独立按键 | `P20_6 / P20_7 / P11_2 / P11_3` | **CPU1 独占** | 非阻塞 25ms 消抖扫描，实现平衡启停、动力启停、科目切换与 IMU 重标定 |
| **校准指示灯** | 板载 LED | `P21_4`（低电平点亮） | **CPU0 独占** | IMU 上电/手动静态零漂采集期间常亮，标定完成后自动熄灭 |
| **无线/调试上位机** | 串口 / 无线串口 / 蓝牙 / WiFi | `UART0` / `UART2` / `SPI3` | **CPU1 独占** | 50Hz 逐飞助手 8 通道波形回传与在线 PID 调参，支持 `DEBUG_COMM_MODE` 一键切换 |
| **可选 GPS** | 逐飞 TAU1201（非 RTK） | `UART1 (P02_2 / P02_3)` | **CPU0 独占** | 默认关闭（`ENABLE_GPS_FUSION=0`），启用时仅用于科目一/三组合导航，科目二自动禁用 |

### 2. 双核解耦分工与实时中断体系

系统采用**两阶段启动同步屏障（`cpu_wait_event_ready()`）+ 普通 DSPR 单写者无锁邮箱 + `__dsync()` 跨核内存屏障 + 49.7 天单调 1ms 时基 `g_sys_tick_ms`**实现 CPU0 与 CPU1 严格解耦；所有中断向量表号统一为 `0` 且 21 路外设优先级全局唯一：

| 核心 | 任务 / 中断源 | 周期 / 频率 | 优先级 | 核心职责 |
| :--- | :--- | :--- | :--- | :--- |
| **CPU0** | `CCU60_CH0` 定时中断 | **1ms** (1000Hz) | **35**（最高控制级） | 单调时基递增 → IMU 姿态解算 → 1ms 航位推算（单写者） → 消抖倾倒保护 → 角速度内环 (1ms) / 角度中环 (5ms) / 转向外环 (10ms) → 舵机 PWM 输出（中断内零串口阻塞） |
| **CPU0** | `CCU60_CH1` 定时中断 | **10ms** (100Hz) | **30**（可被 1ms 抢占） | 消费 CPU1 按键命令与在线调参邮箱 → 电调回传心跳维护 → 速度/里程与可选 GPS 融合 → 科目状态机与原子增益调度 → 后轮速度闭环与 UART3 唯一发送 |
| **CPU0** | `core0_main` 主循环 | 空载低开销 | 主线程 | 专职硬实时控制核，剥离屏显与无线通信以消除总线争用 |
| **CPU1** | `core1_main` 主循环 | 1ms 按键 / 20ms 上位机 / 50ms 屏显 | 主线程 | 非阻塞按键扫描投递邮箱 + 无线/蓝牙/WiFi/串口逐飞助手 50Hz 收发 + IPS114 彩屏 20Hz 刷新 |
| **CPU1** | `UART3_RX` 接收中断 | 异步帧触发 | **20** | 解析无刷电调 7 字节速度报文（带索引越界保护与 `__dsync()` 发布屏障） |
| **CPU1** | `UART0` / `UART2` 中断 | 异步帧触发 | **10~12 / 16~18** | 与 `Debug_Comm` 同核响应调试串口与无线/蓝牙/WiFi 串口，读取 FIFO 时采用短关中断消除同核竞态 |

**双核驱动可靠性设计要点**：
- **两阶段启动序列化**：CPU0 串行完成时钟、底层驱动、IMU 与电调初始化后才在 `cpu_wait_event_ready()` 放行 CPU1，杜绝跨核外设配置结构与 `STM1` 延时资源竞态。
- **电调先清零再开中断**：`small_driver_uart_init()` 先执行 `small_driver_init()` 清零状态机再使能 `UART3_RX` 中断，避免上电早期误踩共享缓冲。
- **防撕裂快照与原子调度**：`imu_get_angle()`、`Map_GetPose()`、`Subject_ApplySpeedGainSchedule()` 及按键命令/调参应用均采用嵌套安全短临界区，防止 1ms 抢占读到半更新结构体或半更新 PID 增益。
- **49.7 天单调时基**：由 CPU0 `CCU60_CH0` 维护 `g_sys_tick_ms`，替代 42.95s 回绕的 `system_getval_ms()`，彻底消除按键消抖、刹停超时与刷新计时的长时运行误触发。

---

## 二、 核心控制与导航算法

### 1. 控制与导航闭环链路

```mermaid
flowchart TD
    S["科目状态机 (10ms · code/app/Subject_Tasks.c)<br/>科一: 直线冲刺+圆弧掉头 | 科二: G1 切线圆弧八字 | 科三: 坡道滞回+草地抗扰+锥桶 S 弯"]
    NAV["定位与航位推算 (1ms/10ms · code/algorithm/Map_Nav.c)<br/>轮速里程 + 倾斜补偿航向 + 坡度 cos 投影 (+ 可选 TAU1201 1D 卡尔曼)"]
    ST["增广 Stanley + 双曲率前馈 (10ms · code/algorithm/Stanley.c)<br/>前轴投影 (L=0.205m) · 低速软化 k_s · 高速衰减 k_v · 航向阻尼 · 单调滑窗"]
    STR["转向航向环 (10ms / 100Hz)<br/>最短弧平滑步进 + 跨界安全测量微分"]
    CMP["倾角合成限幅<br/>Control_CombineLean(steer_lean, g_lean_ff)"]
    ANG["角度平衡中环 (5ms / 200Hz)<br/>测量微分 + 积分分离/死区/抗饱和 + 1/v² 增益调度"]
    GYR["角速度阻尼内环 (1ms / 1000Hz)<br/>LPF(alpha=0.70) + 测量微分 + 叠加 g_steer_ff"]
    SRV["前轮转向数字舵机 PWM (200Hz · code/driver/Servo.c)"]
    SPD["后轮速度闭环 (10ms / 100Hz)<br/>斜坡限速 + 抗积分饱和 PID"]
    ESC["逐飞双路小无刷电调 (UART3 · 460800bps)"]

    NAV -->|"pose (x, y, x_f, y_f, yaw, v)"| S
    NAV -->|"pose"| ST
    S -->|"参考直线/圆弧/路径表"| ST
    ST -->|"g_yaw_ref"| STR
    ST -->|"g_lean_ff"| CMP
    ST -->|"g_steer_ff"| GYR
    STR -->|"steer_lean"| CMP
    CMP -->|"total_lean"| ANG
    ANG -->|"target_rate"| GYR
    GYR --> SRV
    S -->|"speed_ref"| SPD
    SPD --> ESC
    ESC -.->|"回传速度脉冲 (CPU1 RX)"| NAV
```

### 2. 关键算法设计说明

#### 1. Mahony 四元数解算与倾斜补偿航向（`code/driver/IMU.c`）

- 1kHz 高频 Mahony 互补滤波（`Kp = 3.7`, `Ki = 0.003`）解算车身横滚、俯仰与偏航角，并实时输出纵向坡度角 `balance_roll`。
- 上电及按键 4 触发 600 点静态陀螺仪零漂自动标定（角速度与加速度联合静止判据，标定期间 `P21_4` LED 常亮提示）。
- 自动锁存倒置安装下的重力轴符号，通过旋转矩阵将三轴陀螺仪角速度投影至地理铅垂轴积分，消除大倾角压弯与上下坡时的航向串扰误差。

#### 2. 物理自适应三环串级平衡控制（`code/algorithm/Control.c`, `code/app/Subject_Tasks.c`）

- **时间片解耦**：1ms 角速度内环强力阻尼倾倒趋势、5ms 角度中环维持目标侧倾、10ms 航向环平滑跟踪期望航向。
- **抗冲击与抗饱和设计**：内/中/外环统一采用测量值微分（避免目标阶跃微分冲击），转向环微分经 `normalize_angle` 处理消除 $\pm 180^\circ$ 跨界尖峰；角度环与速度环集成积分分离、死区与条件抗饱和。
- **基于临界增益的 1/v² 增益调度**：两轮单车维持自平衡的前轮等效临界增益满足 $K_{\mathrm{crit}}(v) = gL/v^2$。系统依据实时车速与 `BALANCE_GAIN_MARGIN` 连续动态调度内环刚度，在高速冲刺段抑制共振摆振，在低速慢骑段维持充足恢复力矩；同时在起步阶段采用无扰速度参考衔接（`LAUNCH_MIN_SPEED_MPS`），避免推车发车瞬间反拖刹车。

#### 3. 增广 Stanley 与双曲率前馈（`code/algorithm/Stanley.c`）

- **前轴投影与低速软化**：以前轮接地投影点（轴距 $L = 0.205\ \mathrm{m}$）计算有符号横向误差 $e_{\mathrm{ct}}$，采用低速软化项 $k_s$、高速衰减项 $k_v$ 与航向角速度阻尼项：

$$
\psi_{\mathrm{ref}} = \psi_{\mathrm{path}} + \mathrm{sgn}_{\mathrm{ct}} \cdot \arctan\left(\frac{K \cdot e_{\mathrm{ct}}}{k_s + k_v |v|}\right) - k_{\mathrm{damp}} \cdot \dot{\psi}
$$

- **双曲率同步前馈**：依据路径局部曲率 $\kappa$ 同步输出稳态向心倾角前馈 $\phi_{\mathrm{ff}} = \arctan(v^2 \kappa / g)$ 与运动学前轮转角前馈 $\delta_{\mathrm{ff}} = \arctan(L \kappa)$，经统一一阶低通平滑后分别注入角度中环与舵机内环，消除纯反馈压弯时的稳态倾角放大与过冲。
- **单调前向滑窗搜索**：离散路径跟踪仅在当前索引前向窗口内搜索最近点，彻底避免八字交叉点跳段或回退。

#### 4. 2D 航位推算与可选非 RTK GPS 组合导航（`code/algorithm/Map_Nav.c`）

- 1ms 航位推算结合后轮脉冲里程（`MAP_COUNTS_PER_CM = 285.0f`）与倾斜补偿航向，在坡度 `> 4°` 时自动启用 $\cos(\theta_{\mathrm{slope}})$ 水平位移投影。
- 预留非 RTK GPS（TAU1201）低权重航向偏置估计与门控 1D 卡尔曼位置融合（默认 `ENABLE_GPS_FUSION=0`），坐标投影使用整型角分差保持 TC264 单精度 FPU 效率；编译器层面内置 `UART_3` 串口冲突拦截保护。

#### 5. 多层安全防护与两阶段闭环刹停

- 消抖倾倒保护（科一/科二 `38° / 50ms`，科三颠簸路段 `42° / 80ms`），触发后立即切断动力并将舵机回中 `92.5°`；
- 直线段航向发散保护（`90° / 300ms`）、总里程跑飞兜底与掉头超时保护；
- 到达终点后进入两阶段闭环刹停：先闭环斜坡减速至 `< 0.20 m/s`（保持车身直立），停稳后再切断后轮动力。

---

## 三、 第21届三科目任务策略与参数配置

工程在 [`code/app/Subject_Tasks.c`](code/app/Subject_Tasks.c) 与 [`code/app/Subject_Tasks.h`](code/app/Subject_Tasks.h) 中完整实现了省赛三科目状态机，可通过 `DEFAULT_SUBJECT_MODE` 指定上电默认科目或通过按键 3 现场切换：

### 1. 科目一：直线往返竞速（`SUBJECT_MODE_1`）
- **赛道适配**：15~30m 直线去程 + 180° 圆弧掉头 + 直线返程（支持左右任一掉头方向 `S1_TURN_DIR`）。
- **控制策略**：起步平稳加速至巡航速度 `2.00 m/s` → 中段提速冲刺 `2.60 m/s` → 距掉头区 `3.50 m` 提前斜坡减速至 `1.25 m/s` → 圆弧增广 Stanley + 双曲率前馈平稳完成 180° 掉头 → 返程直线加速并在终点前进入两阶段闭环刹停。

### 2. 科目二：八字慢速绕桩（`SUBJECT_MODE_2`）
- **赛道适配**：R = 2 m 边界圆内双锥桶（中心距 `2.00 m`），单次穿越不折返，追求极限稳定慢速。
- **控制策略**：
  - 生成精确 **G¹ 连续切线圆弧 + 直线过渡八字轨迹**（单环半径 `S2_LOOP_R_M = 0.78 m`，最大外接半径 `1.78 m < 2.00 m`，锥桶侧向净空充裕，零曲率尖峰）；
  - 启用增广 Stanley（`k_s = 0.55` 低速软化）+ 单调滑窗搜索（`S2_SEARCH_WINDOW = 12` 防止交叉点 `M` 跳段）+ 交叉点倾角反转低通平滑（`S2_LEAN_FF_LPF_ALPHA = 0.88`）；
  - 强制关闭 GPS 融合，避免小尺度场地受非 RTK 定位漂移干扰；默认目标慢速 `1.15 m/s`，可按场地附着与坡度微调。

### 3. 科目三：坡道、草地与锥桶绕桩往返（`SUBJECT_MODE_3`）
- **赛道适配**：20~30m 综合路段（宽坡道 + 草地颠簸段 + 掉头区 + 2~5m 间距锥桶返程绕桩）。
- **控制策略**：
  - **坡道滞回状态机**：利用 `balance_roll` 实现上坡（`≥ 7.0°` 持续 50ms 提速至 `1.80 m/s` 补动力）、下坡（`≤ -6.0°` 降速至 `1.25 m/s` 控速）、回平（`≤ 4.0°` 持续 100ms 恢复）滞回防抖；
  - **草地颠簸抗扰**：结合里程区间与加速度模长波动检测（`|acc_norm - 1.0| > 0.25g`），自动降低横向纠偏增益并增大误差滤波权重，避免凹凸路面误打舵；
  - **返程平滑 S 弯绕桩**：依据 `s_s3_cones_x[]`（默认 `{18.0f, 14.5f, 11.0f}`）自动生成光滑绕桩参考路径，以 `1.30 m/s` 连续绕过全部锥桶后闭环刹停。

### 4. 核心参数速查（`code/app/Subject_Tasks.h` / `code/algorithm/Control.c`）

| 分类 | 参数宏 / 变量 | 默认值 | 说明 |
| :--- | :--- | :--- | :--- |
| **底层标定** | `MAP_COUNTS_PER_CM` / `MAP_WHEELBASE_L` | `285.0f` / `0.205f` | 里程脉冲标定系数与车辆轴距 (m) |
| **底层极性** | `STANLEY_CT_SIGN` / `LEAN_FF_SIGN` / `STEER_FF_GAIN` | `-1.0f` / `1.0f` / `1.0f` | 横偏纠偏符号、倾角前馈符号、运动学转角前馈比例 |
| **平衡调度** | `BALANCE_GAIN_MARGIN` / `LAUNCH_MIN_SPEED_MPS` | `2.7f` / `0.60f` | $1/v^2$ 临界增益裕度系数与无扰起步参考车速 |
| **内/中环 PID** | `Gyro_PID` (`kp/kd`) / `Angle_PID` (`kp/kd`) | `0.08 / 0.60` · `10.5 / 12.5` | 1ms 角速度内环与 5ms 角度中环基础参数 |
| **外环/速度环** | `Steering_PID` (`kp`) / `Speed_PID` (`kp/ki/kd`) | `0.45` · `5.5 / 1.4 / 5.0` | 10ms 转向环与后轮无刷速度环基础参数 |
| **科目一** | `S1_OUT_DIST_M` / `S1_TURN_RADIUS_M` / `S1_TURN_DIR` | `15.0f` / `0.90f` / `1` | 直道距离 (m)、掉头半径 (m)、掉头方向 (`+1` 左 / `-1` 右) |
| **科目一速度** | `S1_V_CRUISE_MPS` / `S1_V_SPRINT_MPS` / `S1_V_TURN_MPS` | `2.00` / `2.60` / `1.25` m/s | 起步巡航 / 中段冲刺 / 掉头目标速度 |
| **科目二** | `S2_CONE_DIST_M` / `S2_LOOP_R_M` / `S2_TARGET_SPEED_MPS` | `2.00f` / `0.78f` / `1.15f` | 双锥桶间距、八字单环半径与慢速巡航目标 |
| **科目二 Stanley** | `S2_STANLEY_K` / `S2_STANLEY_KS` / `S2_STANLEY_KV` | `0.45f` / `0.55f` / `0.50f` | 增广 Stanley 横偏增益、低速软化项与高速衰减项 |
| **科目三** | `S3_COURSE_LEN_M` / `S3_TURN_DIR` / `S3_CONE_SLALOM_AMP_M` | `25.0f` / `-1` / `0.60f` | 赛道总长、掉头方向与绕桩横向幅值 |

---

## 四、 项目六层架构与目录结构

工程遵循严格的单向无环依赖（DAG），自底向上划分为 **芯片/开源库 → 底层驱动 → 调试交互 → 核心算法 → 应用调度 → 双核系统入口** 六层，`code/` 内按职能分为四个子目录：

```text
TC264/
├── .cproject                               # AURIX Development Studio 工程配置（含 4 层头文件路径）
├── .project                                # Eclipse 工程描述文件
├── Lcf_Tasking_Tricore_Tc.lsl              # TriCore 双核内存与中断向量链接脚本
├── .gitignore                              # Git 忽略规则（根目录 /Debug/ 与 /Release/ 锚定）
├── README.md                               # 项目技术说明文档
│
├── code/
│   ├── driver/                             # 【第 2 层：底层驱动层】传感器、执行器与按键驱动
│   │   ├── IMU.c / .h                      #   IMU660RB (SPI0)、Mahony 解算、倾斜补偿航向与防撕裂快照 [CPU0]
│   │   ├── Servo.c / .h                    #   前轮转向舵机 PWM 封装（200Hz/50Hz 可配）[CPU0]
│   │   ├── small_driver_uart_control.c/.h  #   逐飞双路小无刷电调 UART3 协议、越界防护与屏障 [CPU0 TX/CPU1 RX]
│   │   └── Key.c / .h                      #   板载 4 键非阻塞 25ms 消抖状态机（基于 g_sys_tick_ms）[CPU1]
│   │
│   ├── debug/                              # 【第 3 层：调试交互层】无线/蓝牙/WiFi/串口与屏显 [CPU1 独占]
│   │   ├── Debug_Comm.c / .h               #   统一调试通信抽象层 + 逐飞助手 50Hz 波形与在线调参
│   │   └── Debug_Display.c / .h            #   IPS114 (SPI2) 1.14 寸彩屏 20Hz 状态监控刷新
│   │
│   ├── algorithm/                          # 【第 4 层：核心算法层】纯控制与导航算法 [CPU0]
│   │   ├── Control.c / .h                  #   三环串级平衡 PID、速度环、前馈合成与抗饱和工具
│   │   ├── Map_Nav.c / .h                  #   1ms 2D 航位推算（单写者）、坡度投影与可选 GPS 融合
│   │   └── Stanley.c / .h                  #   增广 Stanley（直线/圆弧/单调滑窗路径）与双曲率前馈
│   │
│   └── app/                                # 【第 5 层：应用调度层】双核数据总线与比赛状态机
│       ├── Shared_Data.c / .h              #   单写者 DSPR 邮箱、__dsync() 屏障与 49.7 天单调时基
│       └── Subject_Tasks.c / .h            #   第 21 届三科目状态机、原子增益调度与多层保护
│
├── user/                                   # 【第 6 层：系统入口与中断路由层】
│   ├── cpu0_main.c / .h                    #   CPU0 纯实时控制核（两阶段启动 + 1ms/10ms PIT）
│   ├── cpu1_main.c                         #   CPU1 人机交互核（按键/屏显/调试通信 + UART3_RX）
│   ├── isr.c / .h                          #   外设中断向量表入口
│   └── isr_config.h                        #   全局唯一优先级与双核路由表（UART0/2/3 → CPU1）
│
└── libraries/                              # 【第 1 层：芯片 SDK 与逐飞开源库】（零侵入保持原样）
```

---

## 五、 编译烧录与现场使用指南

### 1. 编译与烧录步骤

1. **开发环境**：安装 **AURIX™ Development Studio (ADS) v1.10.2** 或更高版本（内置 Tasking TriCore 编译器，工程已开启单精度浮点模式 `--fp-model=fastSingle` 并预配 4 层头文件路径）。
2. **导入工程**：打开 ADS → `File` → `Import...` → `General` → `Existing Projects into Workspace` → 选择本工程根目录 `TC264` → 点击 `Finish`。
3. **编译下载**：右键工程执行 `Clean Project` → `Build Project` 生成 `.elf` / `.hex` 固件，连接 **Infineon miniWiggler / 逐飞 DAP 下载调试器** 点击 `Debug` 或使用 AURIX Flasher 烧录至 TC264D 主板。

### 2. 调试通信链路切换（`code/debug/Debug_Comm.h`）

修改宏 `DEBUG_COMM_MODE` 即可一键切换无线/蓝牙/WiFi/串口上位机链路；无线与 WiFi 初始化内置有限重试（`DEBUG_COMM_RETRY_MAX = 3`），连接失败自动回退至 `DEBUG_UART` 防止阻塞启动：

| `DEBUG_COMM_MODE` 宏值 | 编号 | 物理通道 / 引脚 | 备注 |
| :--- | :--- | :--- | :--- |
| `DEBUG_COMM_MODE_NONE` | `0` | 关闭 | 静默运行，仅保留 IPS114 屏显与按键 |
| `DEBUG_COMM_MODE_DEBUG_UART` | `1`（默认） | `UART0 (P14_0 / P14_1)` | 同核短关中断读 FIFO 防竞态 |
| `DEBUG_COMM_MODE_WIRELESS_UART` | `2` | `UART2 (P10_5 / P10_6 / P10_2)` | 逐飞无线转串口透传 |
| `DEBUG_COMM_MODE_BLE6A20` | `3` | `UART2` | 逐飞 BLE6A20 蓝牙透传 |
| `DEBUG_COMM_MODE_CH9141` | `4` | `UART2` | CH9141 蓝牙透传 |
| `DEBUG_COMM_MODE_WIFI_UART` | `5` | `UART2` | 逐飞 WiFi 转串口（需填 SSID/IP/端口） |
| `DEBUG_COMM_MODE_WIFI_SPI` | `6` | `SPI3 (P22_0~3 / P15_8 / P23_1)` | 逐飞高速 WiFi SPI（无 RX 中断，读取不关中断） |

### 3. 按键操作与 IPS114 屏显说明

- **按键 1（`P20_6`）**：启停自平衡控制（开启时先清零 PID、里程、航位原点与科目状态机，再原子置位使能）
- **按键 2（`P20_7`）**：启停后轮无刷动力电机
- **按键 3（`P11_2`）**：安全停机并循环切换比赛科目（科目 1 → 科目 2 → 科目 3 → 科目 1）
- **按键 4（`P11_3`）**：停机并重新触发 IMU 零漂标定（保持车身静止直至 `P21_4` LED 熄灭、屏幕显示 `C:2`）

**IPS114 实时监控字段（240×135，CPU1 刷新）**：
- 第 0 行：`S` 当前科目 / `P` 科目相位 (`0..6`) / `C` IMU 校准状态 (`0/1/2`) / `F` 故障码 (`0`正常/`1`倾倒/`2`航向发散) / `I` IMU 就绪
- 第 1 行：`Pit` 车身侧倾角 (°) / `Slp` 纵向坡度角 (°)
- 第 2 行：`Yaw` 当前航向 (°) / `Ref` 目标航向 (°)
- 第 3 行：`V_m` 实测车速 (m/s) / `eCT` 前轴横向偏差 (m)
- 第 4 行：`X_m` / `Y_m` 航位坐标 (m)
- 第 5 行：`Dcm` 累计里程 (cm) / `Tms` 当前科目计时 (ms)
- 第 6 行：`Lff` 曲率倾角前馈 (°) / `PWM` 后轮电机占空比

### 4. 逐飞助手上位机监控与在线调参（50Hz）

- **示波器 8 通道**：`0: pitch`、`1: pitch_rate`、`2: yaw`、`3: yaw_ref`、`4: v_mps`、`5: pose_y`、`6: cross_err`、`7: lean_ff`
- **在线调参 8 通道**：`0: Angle.kp`、`1: Angle.ki`、`2: Angle.kd`、`3: Steering.kp`、`4: Steering.kd`、`5: Speed.kp`、`6: Speed.ki`、`7: Speed.kd`

### 5. 赛场切换微调清单

- **科目一**：根据现场测量调整 `S1_OUT_DIST_M`（15~30m）与掉头方向 `S1_TURN_DIR`；
- **科目二**：可根据跑道地面摩擦与风速微调 `S2_TARGET_SPEED_MPS` 与 `S2_STANLEY_K`；
- **科目三**：按现场丈量修改 `S3_COURSE_LEN_M`、坡道/草地区间宏及 `code/app/Subject_Tasks.c` 中的锥桶坐标数组 `s_s3_cones_x[]`；
- **启用可选 TAU1201 GPS**：先在 `libraries/zf_device/zf_device_gnss.h` 中将 `GNSS_UART` 从 `UART_3` 修改为 `UART_1`（`UART1_TX_P02_2 / UART1_RX_P02_3`），再将 `code/algorithm/Map_Nav.h` 中 `ENABLE_GPS_FUSION` 置 `1` 重新编译即可。

---

## 六、 开源协议与致谢

- 本项目遵循 **GPL-3.0** 开源许可证。
- 感谢**成都逐飞科技有限公司**提供的 TC264 开源驱动库与硬件平台支持。
