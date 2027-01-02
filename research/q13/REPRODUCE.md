# 离线复核与复现

所有命令从仓库根目录运行。只读复核可反复执行。实验脚本以独占方式创建目录，复跑请使用独立工作树和空输出路径。未包含任何连接设备或写入部署的步骤。

## 仅用公开记录

Python 3.11 及以上标准库即可验证清单、主成绩、同一条件配对关系和逐条步行一致性。图表脚本另需 Node.js，无外部 npm 依赖。

```powershell
python -I -B q13/portable.py
python -I -B q13/teacher_cases.py
node q13/compare.js --verify
node q13/course.js --verify
node q13/test_graphs.js
```

[配对摘要](final01.json)给出每层的臂级统计、个体重采样区间、分组表现与动作误差。[balance](balance) 中每个目录含 manifest.json。每个文件条目依次为 SHA-256、字节数、是否实际收录。false 只代表指纹，不保证可从 Git 还原原始文件。旧导出、全量训练观测和本地中间数组可能只保留摘要。冻结版本没有依赖本轮未收录的轨迹权重。清单内生成物按字节保存，含原始行尾和生成器空格，不宜自动格式化。

## 重建纯 C 和运行校验

在仓库根目录只用 Python 标准库即可[独立重建](export_c.py)冻结候选。第一条只在内存中拼接并验证，第二条独占创建本地源码，不覆盖已有文件。依赖 Git 中的 G37+RR01、V6、抗扰控制器和冻结扩展。无需 ONNX、仿真包或现场数据。此路径只核对控制器源文件，不能验证配套常量、控制频率或完整服务。

```powershell
python -S -B -m q13.export_c
python -S -B -m q13.export_c --write
```

使用项目已经配置好的仿真 Python 环境。完整本地校验和重跑需要 MuJoCo、ONNX Runtime、NumPy、原生编译器、原项目仿真依赖和已有授权模型。含历史工具的模块还需要同级 microduck_deploy/sysid，真实历史窗口需要原始本地资料。缺失这些依赖时，只运行上面的公开复核。

```powershell
python -B -m q13.check3h
Get-FileHash local/balance3h/frozen.c -Algorithm SHA256
```

原实验导出器 `python -B -m q13.delivery` 也可在空的 local/balance3h 目录独立生成同一文件，任选一种导出方式。预期 SHA-256 为 `b67bc4e0d44f109ba8940ccf20719378d332d46b6e0bdfb349bfa87d79c1c7da`。父控制器、原常量、两个模型与配置见[冻结清单](balance/lock/lock.json)。保持同一 4096 个 double 的技能状态和独立步行状态。冻结源只验证过离线接口与本机编译，不是可直接替换的板端服务包。八组不完整标志、199 项接口检查以及非坐起槽状态输出回归见冻结清单 audit。

## 重新运行冻结版

数字表示工作进程数，不影响条件集合。建议设置每个进程的 BLAS 和 OpenMP 线程数为 1。原速度、差分和受推三个面板分别生成，读取的是同一个锁。重跑采用已公开的测试条件，不能作为下一版本的新盲测。

```powershell
python -B -m q13.final smoke
python -B -m q13.final 11
python -B -m q13.summary
python -B -m q13.walktest 2
python -B -m q13.factorial 11
python -B -m q13.tail 11
python -B -m q13.activation 11
python -B -m q13.course 3
python -B -m q13.latewood latewood01 9
python -B -m q13.linger 10
python -B -m q13.window2 10
```

正式记录在 local/balance3h/final01original、final01fir、final01push 下。stats.gz 每行 JSON 是工况键与各臂结果。键依次为个体、额外保持帧数、是否有步行前序、压力类型、地面、驱动配置、低电压标记。受推组再包含相对起立的帧号与有符号冲量。原速度与差分各自前六项为常规，其他六项为压力。独立受推工况是按六个相位区间抽时刻的正负配对，包含低压和不同驱动。SHA 和数值一致性须在同一仿真与编译环境检查。若 Git 检出改变了行尾，以 Python 文本加载后的源码指纹和归档原始字节各自为准。

## 研发路径

|用途|脚本或记录|
|---|---|
|联合版入口和原受推基线|[joint.py](joint.py)、[handoff.py](handoff.py)|
|同观测查询、同状态分叉和限幅|[forks.py](forks.py)、[support.py](support.py)、[repeat.py](repeat.py)|
|分区动作、轨迹偏差、头部消融|[regions.c](regions.c)、[motion.py](motion.py)、[shape.py](shape.py)|
|相位反馈、参数演化和回归|[balance.c](balance.c)、[adapt.py](adapt.py)、[rank.py](rank.py)、[select.py](select.py)、[match.py](match.py)|
|常规、差分及分层推力|[arena.py](arena.py)、[panel.py](panel.py)、[challenge.py](challenge.py)、[final.py](final.py)|
|分数定义、采样与区间|[summary.py](summary.py)、[独立原速度](balance/final01original/plan.json)、[独立差分](balance/final01fir/plan.json)、[独立受推](balance/final01push/plan.json)|
|自然预测、互换、时延与邻域|[校准说明](CALIBRATION.md)、[uncertainty.py](uncertainty.py)、[phasefit.py](phasefit.py)、[nearfits.py](nearfits.py)|
|历史状态与动作|[anchors.py](anchors.py)、[post.py](post.py)、[observed.py](observed.py)|

开环目标回放、特定帧接入和主动施力不能计作从坐下前的自然预测。历史反例和校准邻域不可当作独立个体，也不可将本轮已查看的终验行重新称为独立留出。
