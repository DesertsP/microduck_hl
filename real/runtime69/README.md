# control.69 · 恢复部署适配前的源码

这里记录从 [Microduck control.69](https://github.com/fanhao375/microduck/tree/4d60c300c6d271feaafe75aa9b342cae42b4b9fe) 到首次原生接入基线的差异。上游提交固定为 `4d60c300c6d271feaafe75aa9b342cae42b4b9fe`。上游部分沿用 [Apache-2.0](UPSTREAM-LICENSE)，导出时保留其原始 LICENSE。

| 文件 | 用途 |
|---|---|
| [native.patch](native.patch) | 修改上游的 `duck-control/src/lib.rs`、`duck-control/src/policy.rs`、`robotd/src/main.rs`，接入原生策略后端和离线检查入口 |
| [build.rs](additions/duck-control/build.rs) | 新增原生 C 文件编译步骤 |
| [native_check.rs](additions/robotd/src/native_check.rs) | 新增离线向量检查及控制器切换测试的历史基线 |
| [runtime-pins.json](runtime-pins.json) | 部署适配器读取的八个源码与依赖文件的 SHA-256，统一换行为 LF |
| [restore.py](restore.py) | 从本地 Git 对象导出指定提交，应用差异并核对基线 |

## 离线恢复

需要 Python 3.12 和 Git。准备一份本地上游仓库，包含上述提交的完整 Git 对象。脚本只读取指定提交，忽略工作区中的改动。输出应选择仓库外的新私有目录，父目录须存在。下例在项目根目录执行。

```sh
python -I -S real/runtime69/restore.py /path/to/upstream /private/md69
python -I -S real/runtime69/restore.py --verify /private/md69
```

结果位于 `/private/md69/runtime69/`。脚本只提取 Cargo 工作区源码、构建输入和许可证，不提取模型、测试二进制或媒体。复核涵盖八项锁定输入，另查原版 `duck-control/src/io.rs` 和 LICENSE。已有输出目录不会覆盖。校验失败时请在新的空路径重试。

部署契约包含标定、训练快照和本地路径，留在授权环境。需要原契约时，在**首次恢复**的命令末尾加 `--contract /private/source/deployment-contract.json`。工具只接受原始字节 SHA-256 为 `8ac94b3903dc8af0f75b41281fb245907c0cccf85822530ff8848c8553391f1e` 的文件，写入输出目录的 `native/deployment-contract.json`。后续复核会校验该副本，若未提供则报告 `not supplied`。

## 验证范围

以上命令不启动服务、不连接设备。已离线核对恢复后的八个文件及额外两项摘要，并确认已存在的输出目录、错误契约和被改写的构建源均被拒绝。

此处恢复的是供部署脚本读取的基线。后续适配器按目标版本生成 `native_walk.rs` 及 `native_walk.c`，替换旧检查入口并加入对应保护。旧开发版 C 策略和绑定未收录。请保留基线不动，在独立构建副本上执行适配。这个步骤未验证全量 Cargo 测试、ARM64 产物一致性、手柄行为或带力动作。
