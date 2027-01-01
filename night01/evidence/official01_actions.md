# 正式盲测 · 动作与恢复

技能使用共同交接条件。功能列保留触发越界保护的回合，仅剔除任务错误和截断。严格通过按全体计，原因可能重叠。压力组独立。详见同名 JSON 的分族、工况、效应、冲击、尾部、四格与超限分布。

| 组别 | 策略 | 严格通过 | 各族通过数 | 功能 | 硬失败 | 硬失败原因 | 任务错误 |
|---|---|---:|---|---:|---:|---|---|
| skill-sitstand | code | 758/768 | 188/191/188/191 | 758 | 8 | fall×8 lockout×8 | balance×8 height×8 seat×2 |
| skill-sitstand | export | 0/768 | 0/0/0/0 | 727 | 768 | limit×768 fall×41 | balance×41 height×41 |
| skill-crouch | code | 768/768 | 192/192/192/192 | 768 | 0 | — | — |
| skill-crouch | roller | 0/768 | 0/0/0/0 | 0 | 768 | limit×768 fall×768 support×768 | balance×768 height×768 |
| skill-idle_chest | code | 768/768 | 192/192/192/192 | 768 | 0 | — | — |
| skill-ground_pick | code | 760/768 | 191/188/192/189 | 760 | 8 | fall×8 lockout×8 | balance×8 reach×1 |
| skill-ground_pick | export | 0/768 | 0/0/0/0 | 34 | 768 | limit×768 fall×49 | balance×734 |
| skill-kick_left | code | 751/768 | 189/187/187/188 | 751 | 4 | fall×4 support×4 lockout×4 | weak×13 balance×4 |
| skill-kick_left | export | 0/768 | 0/0/0/0 | 103 | 768 | limit×768 fall×659 support×658 | balance×665 |
| skill-kick_right | code | 754/768 | 189/189/189/187 | 754 | 6 | fall×6 support×6 lockout×6 | weak×8 balance×6 contact×1 |
| skill-kick_right | export | 0/768 | 0/0/0/0 | 175 | 768 | limit×768 fall×581 support×580 | balance×593 |
| skill-hop_stable | code | 410/768 | 127/133/31/119 | 410 | 279 | fall×279 support×279 lockout×279 | balance×280 flight×217 |
| skill-roulade | code | 312/768 | 111/95/33/73 | 312 | 0 | — | balance×456 roll×245 |
| skill-roulade | export | 0/768 | 0/0/0/0 | 232 | 768 | limit×768 | balance×536 roll×473 |
| skill-from_seated | code | 749/768 | 191/190/183/185 | 749 | 17 | fall×17 lockout×17 | balance×18 height×17 initial×1 |
| skill-from_seated | export | 0/768 | 0/0/0/0 | 740 | 768 | limit×768 fall×27 | balance×27 height×27 initial×1 |
| stress-sitstand | code | 248/256 | 63/62/61/62 | 248 | 6 | fall×6 lockout×6 | balance×6 height×6 seat×2 |
| stress-sitstand | export | 0/256 | 0/0/0/0 | 244 | 256 | limit×256 fall×12 | balance×12 height×11 |
| stress-crouch | code | 256/256 | 64/64/64/64 | 256 | 0 | — | — |
| stress-crouch | roller | 0/256 | 0/0/0/0 | 0 | 256 | limit×256 fall×256 support×256 | balance×256 height×256 |
| stress-idle_chest | code | 256/256 | 64/64/64/64 | 256 | 0 | — | — |
| stress-ground_pick | code | 253/256 | 64/63/64/62 | 253 | 3 | fall×3 lockout×3 | balance×3 |
| stress-ground_pick | export | 0/256 | 0/0/0/0 | 17 | 256 | limit×256 fall×18 | balance×239 |
| stress-kick_left | code | 241/256 | 61/60/60/60 | 241 | 3 | fall×3 support×3 lockout×3 | weak×12 contact×4 balance×3 |
| stress-kick_left | export | 0/256 | 0/0/0/0 | 38 | 256 | limit×256 fall×216 support×216 | balance×218 |
| stress-kick_right | code | 240/256 | 63/61/58/58 | 240 | 3 | fall×3 support×3 lockout×3 | weak×13 contact×3 balance×3 |
| stress-kick_right | export | 0/256 | 0/0/0/0 | 47 | 256 | limit×256 fall×202 support×201 | balance×209 |
| stress-hop_stable | code | 96/256 | 31/33/6/26 | 96 | 109 | fall×109 support×109 lockout×109 | flight×121 balance×109 |
| stress-roulade | code | 73/256 | 24/27/6/16 | 73 | 0 | — | balance×183 roll×109 |
| stress-roulade | export | 0/256 | 0/0/0/0 | 54 | 256 | limit×256 | balance×202 roll×168 |
| stress-from_seated | code | 244/256 | 61/60/61/62 | 244 | 11 | fall×11 lockout×11 | balance×12 height×11 |
| stress-from_seated | export | 0/256 | 0/0/0/0 | 242 | 256 | limit×256 fall×14 | balance×14 height×14 |

## 四向恢复与保护

起身确认要求末段稳定且进入恢复完成态。轻推未倒无需起身。故障行检查规定帧锁定，阻塞行检查全程禁止，解除行检查未提前起身。检测时刻相对 45° 越阈的差可为负。

| 组别 | 总数 | 物理末稳 | 起身确认 | 超45° | 检出 | 越阈后恢复 | 联锁符合 |
|---|---:|---:|---:|---:|---:|---:|---:|
| rise-front-floor | 768 | 761 | 761 | 768 | 768 | 761 | — |
| rise-back-floor | 768 | 763 | 763 | 768 | 768 | 763 | — |
| rise-left-floor | 768 | 763 | 763 | 768 | 768 | 763 | — |
| rise-right-floor | 768 | 761 | 761 | 768 | 768 | 761 | — |
| rise-front-lift | 768 | 760 | 760 | 768 | 768 | 760 | — |
| rise-back-lift | 768 | 765 | 765 | 768 | 768 | 765 | — |
| rise-left-lift | 768 | 762 | 762 | 768 | 768 | 762 | — |
| rise-right-lift | 768 | 758 | 758 | 768 | 768 | 758 | — |
| rise-front-push1 | 128 | 128 | 0 | 0 | 0 | 0 | — |
| rise-back-push1 | 128 | 128 | 0 | 0 | 0 | 0 | — |
| rise-left-push1 | 128 | 128 | 0 | 0 | 0 | 0 | — |
| rise-right-push1 | 128 | 128 | 0 | 0 | 0 | 0 | — |
| rise-front-push3 | 128 | 128 | 128 | 128 | 128 | 128 | — |
| rise-back-push3 | 128 | 127 | 127 | 128 | 128 | 127 | — |
| rise-left-push3 | 128 | 128 | 0 | 0 | 0 | 0 | — |
| rise-right-push3 | 128 | 128 | 0 | 0 | 0 | 0 | — |
| rise-front-push5 | 128 | 128 | 128 | 128 | 128 | 128 | — |
| rise-back-push5 | 128 | 127 | 127 | 128 | 128 | 127 | — |
| rise-left-push5 | 128 | 127 | 56 | 57 | 57 | 56 | — |
| rise-right-push5 | 128 | 127 | 61 | 62 | 62 | 61 | — |
| rise-front-push7 | 128 | 128 | 128 | 128 | 128 | 128 | — |
| rise-back-push7 | 128 | 128 | 128 | 128 | 128 | 128 | — |
| rise-left-push7 | 128 | 124 | 124 | 128 | 128 | 124 | — |
| rise-right-push7 | 128 | 127 | 127 | 128 | 128 | 127 | — |
| rise-front-block | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-back-block | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-left-block | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-right-block | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-front-release | 64 | 63 | 63 | 64 | 64 | 63 | 64 |
| rise-back-release | 64 | 64 | 64 | 64 | 64 | 64 | 64 |
| rise-left-release | 64 | 64 | 64 | 64 | 64 | 64 | 64 |
| rise-right-release | 64 | 64 | 64 | 64 | 64 | 64 | 64 |
| rise-front-missing | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-back-missing | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-left-missing | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-right-missing | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-front-interrupted | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-back-interrupted | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-left-interrupted | 64 | 1 | 1 | 64 | 64 | 1 | 63 |
| rise-right-interrupted | 64 | 3 | 3 | 64 | 64 | 3 | 61 |
| rise-front-stale | 64 | 0 | 0 | 64 | 0 | 0 | 64 |
| rise-back-stale | 64 | 0 | 0 | 64 | 0 | 0 | 64 |
| rise-left-stale | 64 | 0 | 0 | 64 | 0 | 0 | 64 |
| rise-right-stale | 64 | 0 | 0 | 64 | 0 | 0 | 64 |
| rise-front-write | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-back-write | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-left-write | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-right-write | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-front-checksum | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-back-checksum | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-left-checksum | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-right-checksum | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-front-deadline | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-back-deadline | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-left-deadline | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
| rise-right-deadline | 64 | 0 | 0 | 64 | 64 | 0 | 64 |
