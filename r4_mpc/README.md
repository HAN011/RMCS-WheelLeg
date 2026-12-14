# R4 实车平地 MPC

此分支在 R10 的 RMCS 主仓库 `34ef389` 上接入 Line B `f6ac1cf`。预测模型与参数来自 `29cf542` 的 `mujoco/line_b/results/tracking/generated-damped`，使用标称零附加传输延迟和七个腿长工作点。生成的 OSQP C 代码、模型常数和 R10 备用 ONNX 均已入库。构建时无需 Python 求解器。修改 rmcs_config.json 本身不会更新编译进库的矩阵，需在模型工作树重新生成并复核清单。

## EtherCAT 只接收配置

本分支合入了 `ddfbd03` 的 EtherCAT 插件。打包时由 `ethercat_profile.py` 组合 EtherCAT 底盘配置和 MPC 控制配置，生成独立的 `ethercat.yaml`。可在仓库根目录用 `python3 r4_mpc/ethercat_profile.py` 离线检查配置，不访问硬件。新构建应核对 CMake 缓存中 `RMCS_ENABLE_ULTRA_ETHERCAT=ON` 和 SDK 的 EtherCAT 支持。

新增的 `ethercat-locked` 模式保留标定锁和只接收设置，使用被动航向反馈，不加载云台控制器。此模式仍会占用网口并交换周期数据。MPC 组件会加载，锁定时不会接管。该配置未通过实机验收，未提供 EtherCAT 动力模式。现有 vehicle 模式仍对应原 USB 硬件。

## 构建与打包

在 Linux x86_64 的 RMCS ROS 2 Jazzy 开发环境执行，使用 GCC 14、Python 3 和 PyYAML。已有工作树带 fast_tf 与 rmcs_rl。新克隆时只需初始化这两个子模块，版本分别为 713e2a4、f433332。以下命令从 RMCS 仓库根目录运行。

```bash
bash r4_mpc/build.sh
out="$PWD/r4-mpc-$(git rev-parse --short HEAD)"
bash r4_mpc/package.sh "$out"
(cd "$out" && sha256sum --quiet -c SHA256SUMS)
```

构建调用原生 .script/build-rmcs。打包会展开安装目录的符号链接，带上运行库、插件索引、几何数据、模型和配置。目标目录必须是新目录。仅在与构建环境兼容的 RMCS 容器中使用。按 R10 方式把整个版本目录独立放在 /opt/r4-classical-flat 下，保留上一版。启动器不会替换系统服务，也不会停止已有执行器。

## 启动与核对

- 在解包目录先核对 SHA256SUMS、板卡序列号、传感器零点和轮腿标定。vehicle.yaml 与 hil.yaml 是模板，通过 run.sh 解析模型和日志绝对路径。
- 实车入口 `bash run.sh vehicle-locked` 使用标定锁。确认设备由当前容器独占且已具备台架防护。标定锁仅针对底盘，其他硬件组件仍会初始化。锁定期间四腿轴应为 NaN 失能请求、双轮为零，MPC 不应接管。
- 完成标定、确认双下和现场急停条件后，退出锁定进程。显式入口 `bash run.sh vehicle-confirmed` 会将本次有效配置的 calibration_confirmed 设为 true，允许遥控接管。无参数不会启动。进程前台运行，换版前先双下失能并确认输出，再停止当前进程。回退时使用保留的原部署目录及启动配置。
- 每次启动在 records 下保存 effective.yaml 和逐拍 CSV。标准错误输出模型、动态库和配置 SHA-256。停机后用 `python3 check_log.py records/某次运行/对应文件.csv` 检查采样连续性、选择状态、失能输出、限幅与六轴映射。实车还需核对执行器 Update/Skipped、反馈时效、总周期及 CAN 实际收发。duration_us 仅覆盖 MPC 候选计算。
- 配置沿用 R10 的 1 kHz 时钟、交替腿 CAN（每侧 500 Hz）、电机使能确认、20 ms 反馈超时、横滚零点 −0.09564 rad。MPC 平动参考限幅 ±0.30 m/s，斜率 0.30 m/s²。保留原 VMC 准备阶段 35 N·m 上限。平衡阶段腿轴 30 N·m、轮轴 4.5 N·m。模型输出顺序 LH/LK/LW/RH/RK/RW，门控重排至 LH/LK/RH/RK/LW/RW 并对腿轴取反。轮侧传动比由原驱动层处理。
- 备用 R10 每拍参与有效性检查。渐入结束后由 MPC 控制平地，求解失败当拍使用 R10，清空热启动并记录实际选中的门控命令。小陀螺及退出制动使用 R10，退出完成后恢复 MPC。备用推理无效时门控锁存故障，需双下复位。标定锁、失联及硬件状态检查沿用 R10。

## 闭环复测

在含 MuJoCo 与 NumPy 的环境复用传统控制项目的 deployment 反馈脚本与 control/mujoco 模型。若执行器在另一容器中，将末尾命令替换为该容器内的 run.sh。用独立输出目录重复运行，默认交替收发，增加 --sync 可测同步收发。测试标定锁时同时使用 --locked 和 hil-locked。

```bash
project=$(cd ../.. && pwd)
python3 r4_mpc/verify_hil.py --project "$project" --snapshot "$project/control/mujoco" \
    --out "$PWD/test-alternating" -- bash "$out/run.sh" hil
```

仿真用 PipeFeedback 替代硬件，注入 R10 横滚零偏。测试包括站立、前后平动、变腿长、旋转与退出、双下、失联、倾倒、编码器和 IMU 失效、VMC 越界、固定姿态准备接管。最后在不推进物理的单拍注入极端轮速以验证同拍回退，随后重新使能。报告中的常规求解统计截至注入测试之前，CSV 包含故障注入和恢复。PipeFeedback 读到 EOF 后会再触发一次关机更新。固定姿态检查只覆盖状态和力矩交接，尚需实车台架核实收腿受力和实时性。

## 平动部署基线上的 MPC-RL

本入口从 `r4-flat-deployment-20261214` 生成实车配置，保留 500 µs EtherCAT、左右腿分时发送、手动云台、本车 Roll 零点及 u10000 默认跟随。平地切入后由 `b9386c7` 的 Line B MPC 输出，速度参考限幅 ±0.30 m/s、斜率 0.30 m/s²。渐入、小陀螺及 MPC 求解无效时沿用 R10 的原版备用路径。右拨杆上拨沿用 100 ms 接管渐变，完全接管后停止尝试 MPC 求解。

在 Jazzy/GCC 14 的 x86-64 环境运行。构建需要原平动部署线使用的 `librmcs-sdk/07342559`，打包会校验冻结目录，再用其中的 500 µs 静态库重链核心库。

```bash
bash r4_mpc/build.sh
bash r4_mpc/package_mpc_rl.sh /path/to/r4-flat-deployment-20261214 /path/to/new-mpc-rl
```

将部署包放进车端现有容器，使用 `bash run.sh ethercat-locked` 回读失能数据。现场确认后，`bash run.sh ethercat-confirmed` 使用冻结基线的本车标定。两个入口分别在 `records/` 保存生效配置和日志，要求车端网口由本次进程独占。
