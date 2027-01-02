# Fusion 真机部署与手柄试验

## 版本

- mdfusion-m01 已于 2027-01-02 临时部署到 duck-6376，使用原 Q12 的 robotd、手柄服务、标定和安全写入层，行走接 Fusion 手柄逻辑，坐立使用冻结坐立单元及交接，其他动作走冻结运动单元的动作入口。
- mdfusion-m02 修复归位、一般动作中意外跌倒时无法将控制权交给起身的问题。保留原来定义的翻滚动作窗口，避免把预期翻转中断为起身。原版冻结策略与参数不变。m02 已完成手柄实测，自动起身可以触发。
- mdfusion-m03 以独立临时配置部署并完成一段带载测试。跌倒后电池脱落，断电会清除临时配置。重新上电后先核对 robot.zeroStatus 的 build，勿假定仍运行 m03。参见[实机记录](FIELD.md)。

## 构建

在项目根目录的 WSL 中运行以下命令。上游必须为现场 Q12 二进制对应的私有 q12-expressions 构建目录，默认位于 ~/.cache/md69-zero-replay-po8t2_ez/q12-expressions。还需要首轮离线 Rust、Zig 工具链以及本地契约与动作表。生成器验证 Q12 二进制、Fusion 冻结源及参数身份。仓库提供适配生成器，私有现场基线和设备凭证由部署者持有。

```bash
python3 fusion_manual/service.py
cd ~/.cache/md69-zero-replay-po8t2_ez/fusion-m02
bash build.sh
python3 fixture.py out/debug/robotd test test/q.toml \
  external_home external_stop external_disabled external_skill \
  external_walk external_slow external_lost normal sit_toggle
sha256sum out/aarch64-unknown-linux-gnu/release/robotd
```

生成器从 Q12 重新生成修改过的源码（L2 入口见 [fusion_overlay.py](../fusion_overlay.py)，支持 `--base`/`--out`/`--variant m02|m03` 参数化路径），独立版本目录不会覆盖 Q12 或 m01。主机模拟测试使用私有 Unix socket 和假总线。m02 的起身许可使用真实手柄会话和原服务 500 ms 超时，100 ms 的速度保持仅用于行走。起身必须收到跌倒后的真实心跳。归位请求或正在执行的动作发生确认跌倒时，使用最新关节读数初始化步行槽、清除未完成动作并进入 FALLEN；显式停止、卸力、失联、硬件故障优先。归位中接管成功后保持手柄行走已启用。

## 真机临时切换

只在已确认卸力且 robot.safeToRestart 返回 safe=true 时切换。用已登记指纹的 OpenSSH 传输上面生成的 ARM64 二进制，交互输入密码。下面在设备上运行，假设已上传到 ~/robotd-m02.stage。先核对预期 SHA-256（见电脑构建输出）。

```bash
sha256sum ~/robotd-m02.stage
sudo install -d -m700 /opt/robot/mdfusion-m02
sudo cp /opt/robot/mdzero69-q12/{constants.bin,deployment-contract.json,*.mdskill,walk.mdwalk} /opt/robot/mdfusion-m02/
sudo install -m700 ~/robotd-m02.stage /opt/robot/mdfusion-m02/robotd-zero
sudo sh -c 'sed s/mdzero69-q12/mdfusion-m02/g /opt/robot/mdzero69-q12/candidate.toml > /opt/robot/mdfusion-m02/candidate.toml'
sudo env ORT_DYLIB_PATH=/nonexistent/mdzero-disabled.so \
  /opt/robot/mdfusion-m02/robotd-zero --params /opt/robot/mdfusion-m02/candidate.toml \
  check-walk /opt/robot/mdfusion-m02/walk.mdwalk /opt/robot/mdfusion-m02/constants.bin
```

核验通过后，从 Q12 的现场 robotd.service 覆盖配置复制独立临时配置，并保持保护参数。下面假定本次设备上文件名与 2027-01-02 部署一致。

```bash
sudo mkdir -p /run/systemd/system/robotd.service.d
sudo sh -c 'sed s/mdzero69-q12/mdfusion-m02/g /etc/systemd/system/robotd.service.d/zzzzzz-mdzero69-q12.conf > /run/systemd/system/robotd.service.d/zzzzzzzzz-fusion-m02.conf'
```

若保留当前 m01 已开启的自动起身设置，在 m02 临时覆盖末尾追加以下内容。第一行清除叠加的旧环境移除名单，第二行恢复除 MD_SUPERVISED 外经核对的原名单。

```ini
[Service]
UnsetEnvironment=
UnsetEnvironment=ALSA_CONFIG_PATH MD_RISE LD_PRELOAD
Environment=MD_SUPERVISED=q12-field
```

确认没有额外的现场环境移除项，再执行 sudo systemctl daemon-reload 和 systemctl show robotd -p ExecStart -p Environment -p UnsetEnvironment。复查卸力后重启 robotd，读取 robotctl health --json、robotctl policy list 和 robot.zeroStatus。确认 revision=mdfusion-m02、qualified=true、confirmed_off=true、rise.supervised=true。手柄连上后按原操作测试。临时配置位于 /run，重启整机恢复 Q12。撤销本次 m02 临时覆盖可回到此前的 m01（若仍有其临时覆盖）或 Q12。回退也需先卸力并检查 safeToRestart。

## 实机采集

使用同级 microduck_deploy/sysid/capture.py 订阅原有 robotd 的 50 Hz 遥测与健康状态。现场两段记录包含指令、目标、实测关节位置和速度、IMU、总线、控制周期、动作与起身状态。机器人重启时订阅终止，保留中断记录并重新开一段采集。

```powershell
python ../microduck_deploy/sysid/capture.py --seconds 300 --label wood
```

手柄试验结果见 [现场记录](FIELD.md)，之前的板端回放和编译器核验见 [BOARD.md](BOARD.md)。完整三方带载对照仍缺原版 ONNX 和 Q12 的同条件真机试验。模拟总线测试只证明服务交接、权限和拒写行为，不证明实际起身成功。

## m03 起身末段制动

用 `uv run python real/fusion_overlay.py --base <q12-base> --out <out-dir> --variant m03`（历史归档脚本见 `archive/research-20270102` 的 `fusion_manual/service.py --m03`）生成独立的 fusion-m03 目录。按前述命令构建和运行九项 fixture，路径从 m02 改成 m03。ARM64 robotd 的 SHA-256 为 5d8ad92714d8c9a3c8ae5ce05927f04ef7df48c29cb4aa99739bd5666856a064，九项结果见 [记录](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/fusion_manual/m03_checks.jsonl)。[对照报告](BRAKE.md) 包括 m02 现场记录和仿真退步情况。

板端使用独立目录 /opt/robot/mdfusion-m03，从 m02 复制动作和参数，candidate.toml 与现用 m02 临时配置中只替换版本路径和 MD_ZERO，保留自动起身。离线校验 2975 步、16 次交接。切换前再次读取 confirmed_off 和 safeToRestart，确认卸力后才安装 /run/systemd/system/robotd.service.d/zzzzzzzzzz-fusion-m03.conf 并重载重启 robotd。回退时同样先卸力，移除此临时覆盖后重载、重启即可回到仍在 /run 的 m02。整机重启仍回到持久配置 Q12。
