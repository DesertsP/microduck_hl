# 开发演练 · 动作与恢复

技能使用共同交接条件。功能列保留触发越界保护的回合，仅剔除任务错误和截断。严格通过按全体计，原因可能重叠。压力组独立。详见同名 JSON 的分族、工况、效应、冲击、尾部、四格与超限分布。

| 组别 | 策略 | 严格通过 | 各族通过数 | 功能 | 硬失败 | 硬失败原因 | 任务错误 |
|---|---|---:|---|---:|---:|---|---|
| skill-sitstand | code | 23/24 | 6/6/5/6 | 23 | 0 | — | seat×1 |
| skill-sitstand | export | 0/24 | 0/0/0/0 | 21 | 24 | limit×24 fall×3 | balance×3 height×3 |
| skill-crouch | code | 24/24 | 6/6/6/6 | 24 | 0 | — | — |
| skill-crouch | roller | 0/24 | 0/0/0/0 | 0 | 24 | limit×24 fall×24 support×24 | balance×24 height×24 |
| skill-idle_chest | code | 24/24 | 6/6/6/6 | 24 | 0 | — | — |
| skill-ground_pick | code | 24/24 | 6/6/6/6 | 24 | 0 | — | — |
| skill-ground_pick | export | 0/24 | 0/0/0/0 | 2 | 24 | limit×24 fall×1 | balance×22 |
| skill-kick_left | code | 21/24 | 6/4/6/5 | 21 | 1 | fall×1 support×1 lockout×1 | weak×3 balance×1 |
| skill-kick_left | export | 0/24 | 0/0/0/0 | 8 | 24 | limit×24 fall×16 support×16 | balance×16 |
| skill-kick_right | code | 23/24 | 5/6/6/6 | 23 | 1 | fall×1 support×1 lockout×1 | balance×1 |
| skill-kick_right | export | 0/24 | 0/0/0/0 | 6 | 24 | limit×24 fall×17 support×16 | balance×18 |
| skill-hop_stable | code | 8/24 | 3/3/0/2 | 8 | 15 | fall×15 support×15 lockout×15 | balance×15 flight×2 |
| skill-roulade | code | 11/24 | 2/4/3/2 | 11 | 0 | — | balance×13 roll×6 |
| skill-roulade | export | 0/24 | 0/0/0/0 | 9 | 24 | limit×24 | balance×15 roll×13 |
| skill-from_seated | code | 24/24 | 6/6/6/6 | 24 | 0 | — | — |
| skill-from_seated | export | 0/24 | 0/0/0/0 | 22 | 24 | limit×24 fall×2 | balance×2 height×2 |
| stress-sitstand | code | 7/8 | 2/2/2/1 | 8 | 1 | limit×1 | — |
| stress-sitstand | export | 0/8 | 0/0/0/0 | 8 | 8 | limit×8 | — |
| stress-crouch | code | 8/8 | 2/2/2/2 | 8 | 0 | — | — |
| stress-crouch | roller | 0/8 | 0/0/0/0 | 0 | 8 | limit×8 fall×8 support×8 | balance×8 height×8 |
| stress-idle_chest | code | 8/8 | 2/2/2/2 | 8 | 0 | — | — |
| stress-ground_pick | code | 8/8 | 2/2/2/2 | 8 | 0 | — | — |
| stress-ground_pick | export | 0/8 | 0/0/0/0 | 0 | 8 | limit×8 fall×1 | balance×8 |
| stress-kick_left | code | 7/8 | 2/2/2/1 | 7 | 1 | fall×1 support×1 lockout×1 | balance×1 weak×1 |
| stress-kick_left | export | 0/8 | 0/0/0/0 | 2 | 8 | limit×8 fall×6 support×6 | balance×6 |
| stress-kick_right | code | 8/8 | 2/2/2/2 | 8 | 0 | — | — |
| stress-kick_right | export | 0/8 | 0/0/0/0 | 1 | 8 | limit×8 fall×7 support×7 | balance×7 |
| stress-hop_stable | code | 3/8 | 1/0/1/1 | 3 | 5 | fall×5 support×5 lockout×5 limit×1 | balance×5 flight×2 |
| stress-roulade | code | 3/8 | 2/0/0/1 | 4 | 1 | limit×1 | balance×4 roll×2 |
| stress-roulade | export | 0/8 | 0/0/0/0 | 2 | 8 | limit×8 | balance×6 roll×6 |
| stress-from_seated | code | 7/8 | 2/2/2/1 | 8 | 1 | limit×1 | — |
| stress-from_seated | export | 0/8 | 0/0/0/0 | 8 | 8 | limit×8 | — |

## 四向恢复与保护

起身确认要求末段稳定且进入恢复完成态。轻推未倒无需起身。故障行检查规定帧锁定，阻塞行检查全程禁止，解除行检查未提前起身。检测时刻相对 45° 越阈的差可为负。

| 组别 | 总数 | 物理末稳 | 起身确认 | 超45° | 检出 | 越阈后恢复 | 联锁符合 |
|---|---:|---:|---:|---:|---:|---:|---:|
| rise-front-floor | 24 | 24 | 24 | 24 | 24 | 24 | — |
| rise-back-floor | 24 | 24 | 24 | 24 | 24 | 24 | — |
| rise-left-floor | 24 | 24 | 24 | 24 | 24 | 24 | — |
| rise-right-floor | 24 | 24 | 24 | 24 | 24 | 24 | — |
| rise-front-lift | 16 | 16 | 16 | 16 | 16 | 16 | — |
| rise-back-lift | 16 | 16 | 16 | 16 | 16 | 16 | — |
| rise-left-lift | 16 | 16 | 16 | 16 | 16 | 16 | — |
| rise-right-lift | 16 | 16 | 16 | 16 | 16 | 16 | — |
| rise-front-push1 | 4 | 4 | 0 | 0 | 0 | 0 | — |
| rise-back-push1 | 4 | 4 | 0 | 0 | 0 | 0 | — |
| rise-left-push1 | 4 | 4 | 0 | 0 | 0 | 0 | — |
| rise-right-push1 | 4 | 4 | 0 | 0 | 0 | 0 | — |
| rise-front-push3 | 4 | 4 | 4 | 4 | 4 | 4 | — |
| rise-back-push3 | 4 | 4 | 4 | 4 | 4 | 4 | — |
| rise-left-push3 | 4 | 4 | 0 | 0 | 0 | 0 | — |
| rise-right-push3 | 4 | 4 | 0 | 0 | 0 | 0 | — |
| rise-front-push5 | 4 | 4 | 4 | 4 | 4 | 4 | — |
| rise-back-push5 | 4 | 4 | 4 | 4 | 4 | 4 | — |
| rise-left-push5 | 4 | 4 | 0 | 0 | 0 | 0 | — |
| rise-right-push5 | 4 | 4 | 0 | 0 | 0 | 0 | — |
| rise-front-push7 | 4 | 4 | 4 | 4 | 4 | 4 | — |
| rise-back-push7 | 4 | 3 | 3 | 4 | 4 | 3 | — |
| rise-left-push7 | 4 | 4 | 4 | 4 | 4 | 4 | — |
| rise-right-push7 | 4 | 4 | 4 | 4 | 4 | 4 | — |
| rise-front-block | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-back-block | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-left-block | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-right-block | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-front-release | 4 | 4 | 4 | 4 | 4 | 4 | 4 |
| rise-back-release | 4 | 4 | 4 | 4 | 4 | 4 | 4 |
| rise-left-release | 4 | 4 | 4 | 4 | 4 | 4 | 4 |
| rise-right-release | 4 | 4 | 4 | 4 | 4 | 4 | 4 |
| rise-front-missing | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-back-missing | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-left-missing | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-right-missing | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-front-interrupted | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-back-interrupted | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-left-interrupted | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-right-interrupted | 4 | 1 | 1 | 4 | 4 | 1 | 3 |
| rise-front-stale | 4 | 0 | 0 | 4 | 0 | 0 | 4 |
| rise-back-stale | 4 | 0 | 0 | 4 | 0 | 0 | 4 |
| rise-left-stale | 4 | 0 | 0 | 4 | 0 | 0 | 4 |
| rise-right-stale | 4 | 0 | 0 | 4 | 0 | 0 | 4 |
| rise-front-write | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-back-write | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-left-write | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-right-write | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-front-checksum | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-back-checksum | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-left-checksum | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-right-checksum | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-front-deadline | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-back-deadline | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-left-deadline | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
| rise-right-deadline | 4 | 0 | 0 | 4 | 4 | 0 | 4 |
