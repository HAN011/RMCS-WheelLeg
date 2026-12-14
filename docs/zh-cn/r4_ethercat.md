# LQR-RL 的 EtherCAT 只接收配置

入口为 `r4-r10-u10000-handoff-ethercat.yaml`。主循环 1 kHz，RL 策略 50 Hz。保留 R10 和 u10000 的观测及切换接口。当前配置保持 `receive_only: true` 和 `calibration_confirmed: false`。主站仍占用网口并交换周期数据。原 USB 入口没有改动。

## 版本与构建

参考车端 `librmcs_core.so` 的 SHA-256 为 `07342559df2ea4a179eee1af0ea5600a3d569d4a327891757147d30ab356004b`。未取得该二进制的确切构建提交。底层使用车端回读的 SDK 和 SOEM，保留本线 R4Ethercat，网口解析、后台重连和传感器坐标系零偏参数参考上游 `dev/wheel_leg_real2sim` 的 `a78ab87`。车端辨识配置中的反馈超时设置不适用于本线，本线仍按 20 ms 判断电机与 IMU 反馈时效。

Linux x86-64 构建在启用 EtherCAT、未显式指定 `RMCS_LIBRMCS_SOURCE_DIR` 且仓库根目录存在 `librmcs-sdk/07342559/` 时，使用该目录下的 `include/librmcs`、`lib/liblibrmcs-sdk.a` 和 `lib/liblibrmcs_soem.a`。CMake 会校验 `rmcs_ws/src/rmcs_core/cmake/07342559.sha256`。SDK 在本地忽略目录中，单独克隆 Git 不会带上它。缺少目录时仍按原有构建逻辑选择依赖。核对配置日志中的 `Using verified EtherCAT SDK from vehicle build 07342559` 及最终链接路径。不要把本线生成的核心库哈希与车端整库哈希等同。

## 记录与复核

- `en[op]*` 只允许唯一匹配。只接收模式下，掉线后在后台重建 SDK 会话、板时钟和 IMU 滤波器。连接计数记录重新打开会话的次数。反馈是否恢复另看六轴和 IMU 的时间戳。
- `feedback_available` 表示本次连接已收到全部六轴反馈，`feedback_fresh` 还要求六轴反馈均在有效期内。`dm_control_ready` 按本线四腿回执与反馈时效计算。原有 `control_ready` 及阻塞位仍独立生效。只接收模式下第 13 位始终置位。
- 六轴和加速度计序号统计收到的有效样本，IMU 序号统计成功更新滤波器的陀螺仪样本。序号跨重连递增，断连时时间戳置零。这些是主机计数，不能单独据此判断总线丢包率。
- `chassis_imu_gyro_bias_rad_per_sec` 为传感器坐标系的三轴零偏，单位 rad/s，在安装旋转前扣除。默认全零。车端日志里的机体角速度均值不能直接填入。原有横滚零位仍须按实际安装复核。
