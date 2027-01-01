# 实验记录

本轮适用[用户修订的双横偏门槛](REVISION-01.md)与[优化优先级](PRIORITIES.md)。原始数据保持原口径，不改写。

本目录为实际运行记录，基点 81e31a7。遵守 [PROTOCOL.md](PROTOCOL.md)。时间见 clock.json，本地 UTC+8 截止 2027-01-01 10:22:26。**开发数据均不能当作盲测**。资产与评分定义的承诺见 pins.json。主物理和评分实现锁定 d391279。工程目录 microduck_heuristic，使用 .venv/Scripts/python -m experiment01.模块名。各 runs 子目录在本机留存，复现时改用新输出目录。只调用本地工具，不连接设备。

## 基线与模拟器

- Python 3.12.9，MuJoCo 4.2.0，ONNX Runtime 1.32.0，NumPy 2.5.5。加速器使用本机 uv 缓存 triton-windows 3.3.1.post19 附带的 x86_64 TCC 0.9.27，可经 DUCK_CC 指定。build.py 通过源码、编译器和头文件摘要命名动态库，engine.c 直接调用同一 MuJoCo DLL。对照测试见 tests/test_night.py。另对前 110 帧用 Python 重算接触法向力和滑移，最大差分别约 1.3e−11 N 与 1.9e−16 m。连续滚动存在浮点累积差异。
- development 采集导出与三个敏感性分组，输出 runs/ref01。原版开发集 0.16、0.20 m/s 组通过 19/256、12/256，触发目标限位 179、210 回合。均为导出倍率模拟，不能据此推断实机越限。分组汇总见 evidence/reference.json。单回合可以同时有多个失效。固定姿态负对照不能行走。
- history 只读分析同级项目 57 份历史 frames.jsonl（目录 hd1910-check），56 份可做稀疏探索性回放。表见 evidence/historical.json。用记录的生效指令零阶保持，未验证原版版本，不使用里程计充当外部真值。时间间隔中位数约 100 ms，实测电压各场次中位数范围 7.04–7.86 V。至少 5 帧低角速度静止记录的 54 个场次中，陀螺三轴中位偏移约 (0.00471,0.00595,−0.00438) rad/s。需额外考察偏置。关节、控制目标和同步独立位置缺失，无法完成真实 50 Hz 验收。

## 路线 A · 从参考数据辨识局部反馈

1. examples 40000 8192 生成 8192 个开发场景（3,276,800 帧），执行随机命令与扰动。dither 用额外传感器偏差估计偏离步态时的响应。所有数据只在研发阶段使用。标签来自冻结原版的离线输出，不加载或反编译网络权重。
2. fit runs/teach-40000、fit2、fit3 用本地 PyTorch 2.10.0+cu128 在 RTX 5070 Ti 上做聚类和批量岭回归。按相邻工作点插值或最近点选择反馈矩阵，独立 C 代码执行。使用 GPU 数值库，无神经网络训练。GPU 聚类归约可能引入微小差异，最终交付需冻结具体系数。
3. trylocal 扫描 4,608 回合。matrix rob 扫描 18,432 回合。matrix sen 扫描 12,288 回合。结果见 evidence/local.json、rob.json、sen.json。sen6 与 sen11 在同一批 1,024 回合各成功 1,022，失败均出现在同一个偏载个体 51190 的初始站立。多近邻混合未稳定提高成绩。median_abs95 数组含有符号中位数和绝对值 P95。
4. matrix endure 使用 rob512，四组各 128 个体。跨地面 0.16、0.20 通过 15、21，主要失败是漂移。站立通过 5，主要是长时间脚底接触点累计切向路径超标。连续起停通过 0，P95 停距偏大。详见 evidence/endure01.json。停止把这一版直接当终验候选。
5. hybrid.c 改为紧凑最近点查询、重力校正的航向速率，并允许独立平衡器负责初始站立。observer_data 与 observe_fit 用开发集评分器的位移、转角误差做窗口校准，候选输入仅为机载可测信号，真实位置不进入策略。

## 路线 B · 独立物理反馈

- evolve stand01 --jobs 11 --gens 110 搜索对称姿态偏移及姿态反馈参数，未使用 ONNX 轨迹。每代用同批个体比较，单独留存损失、参数及最佳版本。quietsearch 补充低噪声死区和静止脚底运动惩罚。
- quiet01 发现本地 TCC 对含嵌套双精度函数调用的表达式求值不符预期，静止输入竟产生非零偏航速率。已停止该分支，不计入可用结果。把嵌套算式改写为显式中间量后重新验证。quietsearch quiet02 0 5 108 从头重跑。
- stand01 完成 110 代，quiet02 完成 108 代。panel fullstand01 balance 112000 80 11 对比 13 个版本，10 分钟 1,040 回合。stand01-96 无跌倒，72 次承重接触路径超限。quiet02-86 通过 57/80，滑移 18、恢复不及时 6、跌倒 1。后续 holdsearch hold01 0 5 112 以姿态和角速率触发高带宽修正，低扰动阶段抑制命令抖动。

## 方向与收步

- observer_data nav01 8192 11 后执行 observe_fit nav01。8,178 个有效样本，最后 1,636 个留作开发验证。用 6 s Hann 窗均值拟合传感器一阶和二阶多项式，四窗平均航向速率误差 RMS 从 0.00226 降至 0.00139 rad/s。首次 C 实现渐入系数异常为零，已改为显式分支；navcheck 在三套观测器各 480 帧复算，导航状态与行走关节目标最大误差小于 6e−16。
- panel ntest01 position 124000 144 11，3,744 回合。两档对照仅积分陀螺 27、40/144，1-0.001-1 为 77、84/144，最大横偏中位数分别从 535、502 mm 降至 251、260 mm。仍有明显尾部和跌倒风险。brakesearch brake01 6 118 按膝部指令差和滞后分量区分支撑相位，搜索前 15 帧过渡。

## 追加测试和硬件

- [配重](PAYLOAD.md) 先运行 payload_test weights_ref onnx 120000 32 5。[驱动](DRIVES.md) 接续 drive_test drive_ref onnx 171000 32 5。两组独立于盲测，复用原评分，控制器均不读取变体标识。
- 自约 23:13 起 resources 每 30 s 采集一次本机 CPU、可用内存、磁盘及独显利用率、温度、功耗、显存和核心频率。前段没有连续记录，使用各批任务日志辅助核对。多进程物理仿真与 GPU 矩阵求解分开安排。主机总体利用率包含用户其他应用。

## 开跑一小时

- windowfit horizons nav01 与 windowfit impact01 nav01 3 至 16 测试 0.6–12 秒校准窗口及冲击代理量。6 秒效果较好。额外特征收益有限，转向反例泛化。原始情况下的 ntest01 版本 1-0.001-1 两档 50 cm 为 104、113/144，30 cm 为 77、84/144。
- failure cases01 6 在下批 speed01 前执行，原条件、镜像、单因素回退、邻近扰动和新噪声。单独核验原版本 124021 第 100 帧跌倒，124125 全回合未走到 30 mm，124094 在下标 4032 停令、4096 帧跌倒。误差因素若单独恢复即可改变结果，仅说明局部敏感。
- 联合版本 program.py 生成独立 C 程序。pace speed01 speed long 173000 128 6，pace halt01 brake cycle 174000 48 6，pace still01 hold stand 175000 80 5。分别验证起步与加速、收步和抗扰。原 30 cm 结果保留在 stats.jsonl 和 advanced.json，summary.json 为 50 cm。

## 稳定性验证接续命令

- counterreport 核对 runs/cases01。steady guard01 guard 180000 1920 6 ordinary motor 由 risk guard01 汇总。与主任务不同，随机行走为 106–279 帧，起步、至少一次交替、停后 2 秒和末段接触均纳入开发完成率，另列角度变化、扭矩 RMS 代理和硬失败。
- bearing load01 176000 48 5 hold01-52,hold01-90,stand01-96,quiet02-86,onnx nominal warm20 lowSagFloor LLegWeak。额外记录脚心与逐轴驱动信号，已对 112004 核对前 500 帧输出与原引擎一致。reliefsearch relief01 0 6 92 使用安静时段的腿部位置反馈缓慢调节静止支撑姿态。
- steady guard02 landing 183000 2304 5 ordinary motor。launch launch01 205000 864 6。后者 180 帧，交叉执行延迟 15/30 ms 与 IMU 0/1 帧。仅检查前段稳定性，自下令起 1.5 s 内移动 30 mm、2.6 s 内 4 次支撑交替及前进达到指令的 40%。后续仍须完整起停与长测。

- 固定配重与驱动试验分别用 special 输出名 参考目录 候选目录 核查并生成配对 CSV。只有完整回合组成的配对才用于终点差值，observed 字段另记实际终止状态。独立配重对照清单见 checkpoints/refmass。
- landings 在同一初态与相同起步控制下比较四个制动强度，校验停令前轨迹摘要一致。辨识时只允许传感器、已发命令及因果的膝部相位信号。

- omni_data omni01 10240 6，omni_fit omni01，omni omni_ref reference 330000 128 6，omni omni_screen01 first 330000 96 6，omni_variants omni_screen02 lateral 331000 128 6。
- rise_search front01 front 11 3 96 110 与 back01 back 11 2 96 150。续批 front02 front 7 3 91 820、back02 back 11 2 91 930 back01/95。roll_search rollfront01 front 12 5 3 80 511，roll_search rollside01 left 12 4 3 80 519。

- omni_wide omni02 16384 6，再用 omni_fit omni02。direction omni_brake01 braking 389000 224 6，direction omni_launch01 launch 389500 192 6。仅比较多向、变向和收步。
- rise_panel panelback01 back01,back02 380000 512 2，recover_dev recover01 rollfront01_75/rollside01_75/back02_43,rollfront01_65/rollside01_65/back02_60,onnx 398000 160 3 0，rise_panel panelroll01 rollfront01,rollside01 382000 256 3。滑地接触与离地 40 mm 两种初值独立，walk ONNX 为非起身负对照。

- recover_dev recover02 rollfront01_75/rollside01_75/back02_84 400000 96 3 1。balance_rise land01 back02_84 5 fb 928 3 86；land02 back02_84 4 keys 3669 2 73；land03 land01_85 5 combo 925 3 86；land04 land02_72 4 robust 4519 2 83。标称成功样本仅用于生成 40 个时刻的两维姿态参考，不回放舵机指令。

- land01/02 的源码固定在 8bd3093，输出无效。land03 和 land04 采用 7706fe3，旧队列参数 land01_85 与 land02_72 均被跳过，实际起始为 back02_84。direction omni_combined01 combined 415000 224 6 是 32 套多向与收步设置全项复核。

- landing_panel landCompare3 land03 417000 1152 3，landing_panel landCompare4 land04 417000 1152 2。seven seven01。rescue_data rescue01 450000 20480 3 全部有抖动。risk_grid seven02 local 0 0 6，risk_grid delays01 grid 470500 224 6，risk_grid varied01 free 471000 512 6。

- getup_grid dyn01 land03_76,land04_64 dynamic 490000 192 2，barrier01 land03_76 fault 492000 64 2，rising01 land03_76,land03_76-open,land03_85,land04_64,land04_64-open,back02_84 floor 493000 384 5，rising02 land03_76,land03_85,land04_64 stress 494000 96 5。
- rescue_fit rescue01，risk_grid correct01 correct 485000 224 3 free。skill_models 只读已授权路径，skill_panel skills_ref reference 510000 512 2。move_search sit01 sitstand 2 68 4912，low01 crouch 2 65 6832，idle01 idle_chest 2 64 2656，beak01 ground_pick 2 70 3307。新资源释放后 kickL01 kick_left 3 83 12782，kickR01 kick_right 3 83 14433，jump01 hop_stable 2 74 5239，roll01 roulade 2 91 6227。

- skill_identify gains01 520000 1536 6 sitstand ground_pick roulade kick_left kick_right；skill_table table01 tables 522000 128 6。仿真先获得当前观测、上一实际请求和同动作指令下的原版响应，再对偏离样本扰动重查。用 GPU 对可观测状态划区，每区多输出岭回归。无原版的 idle_chest、hop_stable 和跨模式 crouch 不走此路线。

- risk_grid intA integrate 530000 224 3 grid，intB integrate 530400 256 3 free。balance_rise land05 land03_85 5 heated 86212 6 100，landing_panel landCompare5 land05 538500 1536 6。pose_refine low02 crouch 3 57 2319，idle02 idle_chest 3 47 2335，seat02 sitstand 3 49 2321。jump jump02 2 80 5274，jump03 2 74 14671 jump02_79。move_search kickR02 kick_right 2 82 35672 kickL01_70，kickL02 kick_left 2 82 36533 kickL01_70。
