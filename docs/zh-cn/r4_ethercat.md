# LQR-RL 的 EtherCAT 底盘收发

入口为 `r4-r10-u10000-handoff-ethercat.yaml`。以 RMCS 上游 `a78ab876e97420f44ffafbc0532a52b7b1edacd5` 的 `WheelLeg::ChassisBoard` 为六轴收发和 IMU 回调的参考。本线保留独立的 `R4Ethercat` 组件，R10 与 u10000 的观测、力矩门控、切换逻辑及原 USB 入口不变。主循环 1 kHz，RL 策略 50 Hz。

**默认入口会发帧**。`receive_only: false` 配合 `calibration_confirmed: false`，每拍两轮电流为零，四腿在发送拍一起发送失能命令。该模式会改变电机状态，不可与其他主站同时使用。需要纯监听时保留 `receive_only: true`，此时不发送电机命令，但 EtherCAT 主站依然占用网口并交换周期数据。未配置 `receive_only` 时组件默认只接收。

## 同步周期

`wheel_leg.leg_command_divider` 只取 1 或 2。默认 1 沿用上游的每拍四腿同发。值为 2 时，在 1 kHz 主循环下四腿每两拍同步发送，轮指令和接收处理仍为 1 kHz。默认左右不交替。重连后的首拍发送全部四腿，出现新的失能请求时立即发送，随后重新计算间隔。

## 1 kHz 控制器的左右分时发送

`wheel_leg.stagger_leg_batches` 默认为 false。开启时要求 1 kHz 执行器、独立 500 µs 主站、`leg_command_divider: 1`、双向收发且不同时启用失能试验入口。组件会检查执行器配置，主站周期需单独回读。仓库默认 SDK 的主站周期仍为 1 ms。

同一个控制周期先提交两轮及左髋膝，在执行器计划起点后 500 µs 再检查连接并提交右髋膝及可选的航向查询。两批共用同一拍的控制结果，沿用使能回执、失能命令和遥控时效检查。等待第二批会占用本周期的部分时间预算。执行器晚到或更新耗时过长时，两个批次间隔会缩短，需同步检查跳拍、反馈间隔和 SDK 错误。

`/wheel_leg/ethercat/left_tx_ns`、`right_tx_ns` 记录两批主机提交时间。此模式下 `tx_sequence` 在左批提交后递增，`leg_tx_sequence` 在右批提交后递增。两者均为主机计数。标定确认仅按本次部署配置生效，仓库默认仍锁定。离线 staggered 用例验证遥控离线时状态为故障、四腿失能且轮电流为零。

## 六轴接口

| 通道 | 发送内容 | 接收与发布 |
| --- | --- | --- |
| CAN0 | 两轮共用一帧，其余槽位补零 | 左、右轮分别发布在索引 4、5 |
| CAN1 | 左髋、右髋各一帧 | 左、右髋分别发布在索引 0、2 |
| CAN2 | 左膝、右膝各一帧 | 左、右膝分别发布在索引 1、3 |

- 沿用上游四腿同拍发送顺序，移除本插件的左右轮询。收发共用通道映射。接收时按总线和主站 ID 匹配，忽略扩展帧、远程帧、非 8 字节帧和设备 ID 错误的腿反馈。两轮沿用 15.62 减速比。腿侧保持力矩接口。
- 底盘六轴和独立航向编码器分别判断反馈有效期。保留遥控时效检查、使能回执和独立的 20 ms 反馈检查。保留 SDK 版本校验。收发和只接收均支持后台重连，重连时清空有效时间，板时钟和姿态滤波重新初始化。
- `/wheel_leg/ethercat/tx_sequence` 在下一拍反映含轮指令的批次数，`/wheel_leg/ethercat/leg_tx_sequence` 只计含四腿指令的批次。两者都无法证明总线送达。六轴 `feedback_sequence` 和 `feedback_steady_ns` 反映主机收到的有效反馈。断连时清零时间戳，序号继续累计。`feedback_available` 代表本次连接已收到全部六轴反馈，`feedback_fresh` 还要求六轴均在有效期内。
- `/wheel_leg/imu/last_steady_ns` 和 `sequence` 统计收到的陀螺仪样本，包括板时钟尚未建立时的样本。`filtered_steady_ns` 和 `filtered_sequence` 只统计成功更新姿态的样本。两个时间戳均须有效。`chassis_imu_gyro_bias_rad_per_sec` 在传感器坐标系扣除，默认全零，沿用本线安装标定设置。配置不直接套用其他车辆的标定值。

## 独立航向编码器

两个 EtherCAT 入口都显式设置 `poll_heading_encoder: true`，省略时默认关闭。主控制入口每拍附带一次状态读取，2 kHz 失能试验仅在右侧时隙附带读取，目标均为 1 kHz。默认使用已有的只读状态请求。`receive_only: true` 时不发查询，也不发轮腿指令。

`/wheel_leg/heading/` 下的 `request_sequence` 统计主机已打包的请求，`can3_sequence` 统计 CAN3 回调，`id_sequence` 统计其中匹配标准 ID 的帧。仅含角度的有效数据帧更新 `feedback_sequence` 和 `feedback_steady_ns`。这些计数分别采样，单拍可能不同步。断线时接收时间清零。无样本或超时会置位 `control_ready_blockers` 的第 12 位（从 0 起算），默认有效期 20 ms。

`/gimbal/yaw/raw_angle` 为原始计数，`/gimbal/yaw/angle` 为按零点换算的弧度值。未收到有效帧时也可能有数值，分析时应核对有效位和接收时间。

## 手动云台

默认入口只读取航向编码器。实车配置可设置 `wheel_leg.gimbal_manual_enabled: true`，同时指定 `board_serial_gimbal_board` 与 `pitch_motor_zero_point`，并加载 `SimpleGimbalController` 及双轴角度环、速度环和前馈组件。偏航沿用 EtherCAT 底板，俯仰和云台 IMU 沿用原 USB 板。R10 的手动配置用左摇杆控制两轴，并在松杆后保持参考方向。驱动接口每轴限幅 ±3.0 N·m。

驱动要求遥控有效、控制已使能、底盘驱动激活、双轴编码器与云台 IMU 反馈新鲜。首次使能前只读取两轴状态。使能撤销或反馈超时后连续发送零电流。反馈超时后须退出使能再恢复。

`/gimbal/{yaw,pitch}/drive_phase` 记录驱动阶段（0 失能、1 清错、2 使能中、3 工作）。`/gimbal/{yaw,pitch}/command_current_raw` 记录主机打包的电流字段。`/gimbal/manual_feedback_fresh` 反映两轴角度及云台姿态的反馈有效性。

## u10000 RL 默认跟随

R10/u10000 的接管配置设置 `wheel_leg_controller.default_gimbal_follow: true`。右拨杆上拨进入 RL 后，默认把实测云台偏航误差换算成策略的底盘角速度指令，沿用 `following_velocity_kp` 和 `yaw_rate_max`。按 Z 可切至 A/D 直接转向，再按 Z 恢复默认跟随。LQR 仍使用原来的航向跟踪和操作逻辑。

`/r4_classical/remote/rl_yaw_rate_radps` 为遥控层请求，`/wheel_leg/rl/input/command/z` 为 CSV 中送入策略的角速度指令，单位均为 rad/s。

## SDK 与构建

`07342559` 是之前车端核心库的 SHA-256 前缀，用于标识已回读的 SDK 来源。协议源码以本次指定的 `a78ab87` 为准。

Linux x86-64 构建在启用 EtherCAT、未显式指定 `RMCS_LIBRMCS_SOURCE_DIR` 且仓库根目录存在 `librmcs-sdk/07342559/` 时，使用该目录下的 `include/librmcs`、`lib/liblibrmcs-sdk.a` 和 `lib/liblibrmcs_soem.a`。CMake 会校验 `rmcs_ws/src/rmcs_core/cmake/07342559.sha256`。SDK 在本地忽略目录中，单独克隆 Git 不会带上它。缺少目录时仍按原有构建逻辑选择依赖。核对配置日志中的 `Using verified EtherCAT SDK from vehicle build 07342559` 及最终链接路径。不要把本线生成的核心库哈希与车端整库哈希等同。

## 离线回归

在已加载 Jazzy、依赖包与本线合并安装环境的 Ubuntu 构建容器内，设置 `RMCS_PATH` 指向本线，然后在单独的结果目录中执行 `bash "$RMCS_PATH/tests/ethercat/run.sh"`。测试使用实际执行器和模型，以模拟板替代硬件，不打开实际网卡。模拟板在收到对应的腿命令后才返回该轴反馈。双向模式的编码器仅在收到只读查询时应答，只接收模式由模拟板独立广播。测试检查锁定时的发帧内容、轴序、错误帧过滤、逐轴超时、断线重连、原始和滤波计数、只接收对照。模拟结果不能证明实际电机响应、带载稳定性或控制切换通过。

## 交替 2 kHz 独立试验

`r4-ethercat-alternating-probe.yaml` 仅加载底盘和采集器。该试验要求独立的 500 µs EtherCAT 主站构建，仓库默认 SDK 仍为 1 ms，直接使用会耗尽发送缓冲区。更改执行器频率不能同时改变主站周期。主控制入口仍为 1 kHz。

试验按左、右顺序交替，每侧目标 1 kHz。每个左时隙额外打包两轮零电流，每个腿时隙只使用固定失能帧。此路径不使用控制器输出。每拍记录上一批的主机发送时间与计数，`tx_sequence` 统计包含轮指令的批次，`leg_tx_sequence` 统计单侧腿批次。调用时间与计数不能证明 SDK 已接受、总线已送达或两侧在物理总线上恰好相隔 500 µs。检查时还需核对主站定时器、SDK 日志和各轴反馈时间戳。
