# 正式盲测 · walk 分组记录

批次 official01。每行按同一个体配对，百分比区间为双侧 95% 精确二项区间。硬失败以回合去重，原因可重叠。功能列仅检查任务错误，包含触发保护的回合。四族顺序按原登记编号 0–3。

| 任务 | 策略 | 通过/总数 | % [95%] | 各族通过数 | 硬失败 | 硬失败原因 | 任务错误 | 功能 |
|---|---|---:|---:|---|---:|---|---|---:|
| short16 | code | 1024/1024 | 100.00 [99.64, 100.00] | 256/256/256/256 | 0 | — | — | 1024 |
| short16 | export | 118/1024 | 11.52 [9.63, 13.64] | 25/24/56/13 | 717 | limit×717 | heading×573 lateral×306 distance×16 start×4 steps×2 brake×1 | 428 |
| short16 | execution | 454/1024 | 44.34 [41.26, 47.44] | 118/113/127/96 | 12 | limit×12 | heading×545 lateral×298 distance×9 brake×3 | 458 |
| short16 | ft_direct | 269/1024 | 26.27 [23.60, 29.08] | 63/74/68/64 | 0 | — | distance×572 heading×336 start×227 steps×158 lateral×85 | 269 |
| short16 | ft_filtered | 278/1024 | 27.15 [24.44, 29.98] | 79/65/58/76 | 0 | — | distance×514 heading×405 start×160 lateral×112 steps×110 | 278 |
| short16 | fixed | 0/1024 | 0.00 [0.00, 0.36] | 0/0/0/0 | 0 | — | distance×1024 start×1024 steps×1024 | 0 |
| short20 | code | 1024/1024 | 100.00 [99.64, 100.00] | 256/256/256/256 | 0 | — | — | 1024 |
| short20 | export | 36/1024 | 3.52 [2.47, 4.83] | 5/6/21/4 | 873 | limit×873 | heading×778 lateral×681 distance×2 | 193 |
| short20 | execution | 274/1024 | 26.76 [24.07, 29.58] | 61/69/82/62 | 51 | limit×51 | heading×687 lateral×535 distance×3 brake×2 settle×2 | 285 |
| short20 | ft_direct | 272/1024 | 26.56 [23.88, 29.38] | 64/59/74/75 | 0 | — | distance×597 heading×435 lateral×273 start×1 | 272 |
| short20 | ft_filtered | 185/1024 | 18.07 [15.76, 20.56] | 46/38/63/38 | 1 | fall×1 limit×1 | distance×669 heading×597 lateral×441 both_feet×1 brake×1 settle×1 truncated×1 | 185 |
| short20 | fixed | 0/1024 | 0.00 [0.00, 0.36] | 0/0/0/0 | 0 | — | distance×1024 start×1024 steps×1024 | 0 |
| short12 | code | 1024/1024 | 100.00 [99.64, 100.00] | 256/256/256/256 | 0 | — | — | 1024 |
| short12 | export | 217/1024 | 21.19 [18.73, 23.82] | 59/58/53/47 | 238 | limit×238 | distance×490 start×489 steps×415 heading×200 lateral×12 | 355 |
| short12 | execution | 327/1024 | 31.93 [29.08, 34.89] | 97/85/74/71 | 29 | limit×29 | start×447 distance×442 steps×363 heading×260 lateral×29 settle×4 both_feet×1 | 333 |
| short12 | ft_direct | 11/1024 | 1.07 [0.54, 1.91] | 2/3/5/1 | 0 | — | distance×992 start×977 steps×952 heading×43 lateral×7 | 11 |
| short12 | ft_filtered | 12/1024 | 1.17 [0.61, 2.04] | 1/3/4/4 | 1 | limit×1 | distance×983 start×969 steps×945 heading×46 lateral×7 brake×6 both_feet×4 settle×4 | 12 |
| short12 | fixed | 0/1024 | 0.00 [0.00, 0.36] | 0/0/0/0 | 0 | — | distance×1024 start×1024 steps×1024 | 0 |
| stand | code | 819/1024 | 79.98 [77.40, 82.39] | 227/202/183/207 | 203 | slide×203 | recovery×8 drift×2 | 1015 |
| stand | export | 24/1024 | 2.34 [1.51, 3.47] | 3/4/6/11 | 1000 | slide×1000 limit×1 | drift×39 | 985 |
| stand | execution | 35/1024 | 3.42 [2.39, 4.72] | 4/10/8/13 | 989 | slide×989 limit×3 | drift×91 | 933 |
| long16 | code | 848/1024 | 82.81 [80.36, 85.08] | 216/210/202/220 | 2 | fall×2 | lateral×168 heading×51 distance×2 | 848 |
| long16 | export | 0/1024 | 0.00 [0.00, 0.36] | 0/0/0/0 | 953 | limit×953 | lateral×1023 heading×1021 distance×984 | 0 |
| long16 | execution | 0/1024 | 0.00 [0.00, 0.36] | 0/0/0/0 | 27 | limit×27 | heading×1024 lateral×1023 distance×992 | 0 |
| long20 | code | 891/1024 | 87.01 [84.80, 89.01] | 218/223/219/231 | 2 | fall×2 | lateral×128 heading×25 distance×2 | 891 |
| long20 | export | 0/1024 | 0.00 [0.00, 0.36] | 0/0/0/0 | 976 | limit×976 | heading×1024 lateral×1024 distance×1007 | 0 |
| long20 | execution | 0/1024 | 0.00 [0.00, 0.36] | 0/0/0/0 | 88 | limit×88 | heading×1024 lateral×1023 distance×993 | 0 |
| cycle | code | 304/1024 | 29.69 [26.90, 32.59] | 80/103/104/17 | 5 | fall×5 | p95×719 brake×7 truncated×5 settle×3 both_feet×2 | 304 |
| cycle | export | 0/1024 | 0.00 [0.00, 0.36] | 0/0/0/0 | 1023 | limit×1023 | p95×1004 start×7 brake×7 steps×5 settle×1 | 18 |
| cycle | execution | 2/1024 | 0.20 [0.02, 0.70] | 1/1/0/0 | 242 | limit×242 | p95×1022 brake×43 settle×16 both_feet×4 | 2 |
| omni-forward | code | 768/768 | 100.00 [99.52, 100.00] | 192/192/192/192 | 0 | — | — | 768 |
| omni-forward | export | 88/768 | 11.46 [9.29, 13.93] | 29/16/34/9 | 539 | limit×539 | w_drift×407 vx×2 steps×1 settle×1 | 358 |
| omni-forward | execution | 342/768 | 44.53 [40.98, 48.13] | 81/83/93/85 | 8 | limit×8 | w_drift×425 | 343 |
| omni-back | code | 767/768 | 99.87 [99.28, 100.00] | 191/192/192/192 | 0 | — | brake×1 | 767 |
| omni-back | export | 1/768 | 0.13 [0.00, 0.72] | 0/1/0/0 | 426 | limit×426 | w_drift×642 vx×455 steps×119 | 2 |
| omni-back | execution | 2/768 | 0.26 [0.03, 0.94] | 2/0/0/0 | 8 | limit×8 | vx×697 w_drift×665 steps×89 brake×1 settle×1 | 2 |
| omni-left | code | 760/768 | 98.96 [97.96, 99.55] | 191/191/189/189 | 1 | fall×1 | brake×7 truncated×1 | 760 |
| omni-left | export | 0/768 | 0.00 [0.00, 0.48] | 0/0/0/0 | 627 | limit×627 | vy×768 w_drift×490 | 0 |
| omni-left | execution | 0/768 | 0.00 [0.00, 0.48] | 0/0/0/0 | 134 | limit×134 | vy×768 w_drift×486 | 0 |
| omni-right | code | 763/768 | 99.35 [98.49, 99.79] | 192/190/190/191 | 0 | — | brake×5 | 763 |
| omni-right | export | 0/768 | 0.00 [0.00, 0.48] | 0/0/0/0 | 283 | limit×283 | vy×767 w_drift×326 steps×148 vx_drift×2 | 0 |
| omni-right | execution | 0/768 | 0.00 [0.00, 0.48] | 0/0/0/0 | 27 | limit×27 | vy×768 w_drift×397 steps×112 vx_drift×5 | 0 |
| omni-ccw | code | 768/768 | 100.00 [99.52, 100.00] | 192/192/192/192 | 0 | — | — | 768 |
| omni-ccw | export | 317/768 | 41.28 [37.77, 44.85] | 84/85/84/64 | 450 | limit×450 | vx_drift×3 | 765 |
| omni-ccw | execution | 755/768 | 98.31 [97.12, 99.10] | 190/189/189/187 | 11 | limit×11 | vx_drift×2 | 766 |
| omni-cw | code | 766/768 | 99.74 [99.06, 99.97] | 191/191/192/192 | 0 | — | settle×1 vx_drift×1 | 766 |
| omni-cw | export | 139/768 | 18.10 [15.44, 21.01] | 36/45/44/14 | 629 | limit×629 | — | 768 |
| omni-cw | execution | 713/768 | 92.84 [90.78, 94.56] | 179/182/181/171 | 52 | limit×52 | w×3 brake×1 vx_drift×1 | 763 |
| omni-arcL | code | 768/768 | 100.00 [99.52, 100.00] | 192/192/192/192 | 0 | — | — | 768 |
| omni-arcL | export | 268/768 | 34.90 [31.52, 38.38] | 69/54/96/49 | 500 | limit×500 | — | 768 |
| omni-arcL | execution | 752/768 | 97.92 [96.64, 98.80] | 190/192/181/189 | 6 | limit×6 | w×11 both_feet×1 brake×1 settle×1 | 756 |
| omni-arcR | code | 766/768 | 99.74 [99.06, 99.97] | 192/192/190/192 | 0 | — | brake×2 | 766 |
| omni-arcR | export | 21/768 | 2.73 [1.70, 4.15] | 3/7/10/1 | 747 | limit×747 | w×1 both_feet×1 brake×1 settle×1 | 766 |
| omni-arcR | execution | 733/768 | 95.44 [93.72, 96.81] | 187/182/184/180 | 30 | limit×30 | w×3 settle×2 both_feet×1 | 762 |
| omni-mixL | code | 752/768 | 97.92 [96.64, 98.80] | 191/190/182/189 | 1 | fall×1 | brake×14 truncated×1 settle×1 | 752 |
| omni-mixL | export | 0/768 | 0.00 [0.00, 0.48] | 0/0/0/0 | 438 | limit×438 | vy×768 w×13 | 0 |
| omni-mixL | execution | 1/768 | 0.13 [0.00, 0.72] | 0/0/1/0 | 29 | limit×29 | vy×767 w×67 settle×1 | 1 |
| omni-mixR | code | 750/768 | 97.66 [96.32, 98.61] | 188/188/188/186 | 0 | — | brake×16 vx×2 | 750 |
| omni-mixR | export | 2/768 | 0.26 [0.03, 0.94] | 2/0/0/0 | 620 | limit×620 | vy×744 vx×517 | 4 |
| omni-mixR | execution | 0/768 | 0.00 [0.00, 0.48] | 0/0/0/0 | 8 | limit×8 | vy×762 vx×735 w×5 settle×1 | 0 |
| omni-reverse | code | 764/768 | 99.48 [98.67, 99.86] | 192/192/188/192 | 0 | — | vx×4 | 764 |
| omni-reverse | export | 3/768 | 0.39 [0.08, 1.14] | 2/1/0/0 | 624 | limit×624 | w_drift×695 vx×361 steps×2 | 25 |
| omni-reverse | execution | 9/768 | 1.17 [0.54, 2.21] | 7/2/0/0 | 40 | limit×40 | w_drift×681 vx×665 settle×3 | 9 |
| omni-lateral | code | 726/768 | 94.53 [92.68, 96.03] | 186/176/184/180 | 0 | — | brake×27 w_drift×10 vy×5 both_feet×1 settle×1 | 726 |
| omni-lateral | export | 0/768 | 0.00 [0.00, 0.48] | 0/0/0/0 | 650 | limit×650 | vy×768 w_drift×391 steps×4 | 0 |
| omni-lateral | execution | 0/768 | 0.00 [0.00, 0.48] | 0/0/0/0 | 149 | limit×149 | vy×768 w_drift×471 settle×1 | 0 |
| omni-pivot | code | 768/768 | 100.00 [99.52, 100.00] | 192/192/192/192 | 0 | — | — | 768 |
| omni-pivot | export | 150/768 | 19.53 [16.78, 22.51] | 41/40/54/15 | 618 | limit×618 | — | 768 |
| omni-pivot | execution | 702/768 | 91.41 [89.20, 93.29] | 179/174/176/173 | 51 | limit×51 | w×17 settle×3 | 749 |
| omni-blend | code | 723/768 | 94.14 [92.24, 95.69] | 189/188/161/185 | 2 | fall×2 | vx×33 w_drift×12 truncated×2 | 723 |
| omni-blend | export | 0/768 | 0.00 [0.00, 0.48] | 0/0/0/0 | 676 | limit×676 | vy×749 vx×540 w_drift×353 brake×1 w×1 | 2 |
| omni-blend | execution | 0/768 | 0.00 [0.00, 0.48] | 0/0/0/0 | 131 | limit×131 | vy×768 vx×737 w_drift×428 w×34 settle×2 brake×2 both_feet×1 | 0 |

## 配对结果

成功率差取候选减对照，单位为百分点。下界沿用登记的单侧 95% 保守算法。完整连续指标、族别、进阶口径与重采样区间查同名 JSON。

| 任务 | 对照 | 仅代码 | 仅对照 | 均过 | 均失败 | 差 | 下界 |
|---|---|---:|---:|---:|---:|---:|---:|
| short16 | export | 906 | 0 | 118 | 0 | 88.477 | 86.001 |
| short16 | execution | 570 | 0 | 454 | 0 | 55.664 | 52.200 |
| short20 | export | 988 | 0 | 36 | 0 | 96.484 | 94.806 |
| short20 | execution | 750 | 0 | 274 | 0 | 73.242 | 70.058 |
| short12 | export | 807 | 0 | 217 | 0 | 78.809 | 75.816 |
| short12 | execution | 697 | 0 | 327 | 0 | 68.066 | 64.754 |
| stand | export | 798 | 3 | 21 | 202 | 77.637 | 74.409 |
| stand | execution | 788 | 4 | 31 | 201 | 76.562 | 73.252 |
| long16 | export | 848 | 0 | 0 | 176 | 82.812 | 80.000 |
| long16 | execution | 848 | 0 | 0 | 176 | 82.812 | 80.000 |
| long20 | export | 891 | 0 | 0 | 133 | 87.012 | 84.438 |
| long20 | execution | 891 | 0 | 0 | 133 | 87.012 | 84.438 |
| cycle | export | 304 | 0 | 0 | 720 | 29.688 | 26.542 |
| cycle | execution | 302 | 0 | 2 | 720 | 29.492 | 26.353 |
| omni-forward | export | 680 | 0 | 88 | 0 | 88.542 | 85.595 |
| omni-forward | execution | 426 | 0 | 342 | 0 | 55.469 | 51.394 |
| omni-back | export | 766 | 0 | 1 | 1 | 99.740 | 98.583 |
| omni-back | execution | 765 | 0 | 2 | 1 | 99.609 | 98.384 |
| omni-left | export | 760 | 0 | 0 | 8 | 98.958 | 97.479 |
| omni-left | execution | 760 | 0 | 0 | 8 | 98.958 | 97.479 |
| omni-right | export | 763 | 0 | 0 | 5 | 99.349 | 98.008 |
| omni-right | execution | 763 | 0 | 0 | 5 | 99.349 | 98.008 |
| omni-ccw | export | 451 | 0 | 317 | 0 | 58.724 | 54.670 |
| omni-ccw | execution | 13 | 0 | 755 | 0 | 1.693 | 0.425 |
| omni-cw | export | 627 | 0 | 139 | 2 | 81.641 | 78.239 |
| omni-cw | execution | 55 | 2 | 711 | 0 | 6.901 | 4.503 |
| omni-arcL | export | 500 | 0 | 268 | 0 | 65.104 | 61.136 |
| omni-arcL | execution | 16 | 0 | 752 | 0 | 2.083 | 0.716 |
| omni-arcR | export | 745 | 0 | 21 | 2 | 97.005 | 95.061 |
| omni-arcR | execution | 34 | 1 | 732 | 1 | 4.297 | 2.362 |
| omni-mixL | export | 752 | 0 | 0 | 16 | 97.917 | 96.160 |
| omni-mixL | execution | 751 | 0 | 1 | 16 | 97.786 | 96.000 |
| omni-mixR | export | 748 | 0 | 2 | 18 | 97.396 | 95.527 |
| omni-mixR | execution | 750 | 0 | 0 | 18 | 97.656 | 95.842 |
| omni-reverse | export | 761 | 0 | 3 | 4 | 99.089 | 97.652 |
| omni-reverse | execution | 755 | 0 | 9 | 4 | 98.307 | 96.644 |
| omni-lateral | export | 726 | 0 | 0 | 42 | 94.531 | 92.200 |
| omni-lateral | execution | 726 | 0 | 0 | 42 | 94.531 | 92.200 |
| omni-pivot | export | 618 | 0 | 150 | 0 | 80.469 | 77.006 |
| omni-pivot | execution | 66 | 0 | 702 | 0 | 8.594 | 6.229 |
| omni-blend | export | 723 | 0 | 0 | 45 | 94.141 | 91.759 |
| omni-blend | execution | 723 | 0 | 0 | 45 | 94.141 | 91.759 |
