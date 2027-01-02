# 共享控制策略

[仿真](../sim/README.md)和真机适配从同一目录读取 [night01_main](night01_main/manifest.json)。每个策略目录都包含控制器、常量表及描述两者摘要和动作槽位的清单。运行时无需神经网络。第一轮在开发阶段使用了教师输出，见[策略来源](../docs/POLICY_PROVENANCE.md)。

| 文件 | 用途 |
|---|---|
| [controller.c](night01_main/controller.c) | 61 维观测，14 个关节输出，50 Hz |
| [constants.bin](night01_main/constants.bin) | 小端 float64 常量，按清单核对长度和 SHA-256 |
| [manifest.json](night01_main/manifest.json) | 冻结版本、各技能选型、槽位顺序与摘要 |

[实验交付副本](../research/experiment01/release/night01_main/manifest.json)保留在原处，用于历史回放和交叉校验。两个目录中的三份文件逐字节相同，Git 复用相同的文件对象。为兼容 Windows 克隆，无需创建符号链接。新控制器请使用新的版本目录，保留已冻结版本与原始记录。

在项目根运行 `python -I -S policies/verify.py` 核对共享版本与冻结记录。该命令只读，使用 Python 标准库。
