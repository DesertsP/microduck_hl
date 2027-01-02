# 开发演练 · walk 分组记录

批次 rehearsal01。每行按同一个体配对，百分比区间为双侧 95% 精确二项区间。硬失败以回合去重，原因可重叠。功能列仅检查任务错误，包含触发保护的回合。四族顺序按原登记编号 0–3。

| 任务 | 策略 | 通过/总数 | % [95%] | 各族通过数 | 硬失败 | 硬失败原因 | 任务错误 | 功能 |
|---|---|---:|---:|---|---:|---|---|---:|
| short16 | code | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| short16 | export | 4/32 | 12.50 [3.51, 28.99] | 0/2/1/1 | 23 | limit×23 | heading×15 lateral×7 | 17 |
| short16 | execution | 16/32 | 50.00 [31.89, 68.11] | 5/5/3/3 | 0 | — | heading×16 lateral×7 | 16 |
| short16 | ft_direct | 5/32 | 15.62 [5.28, 32.79] | 0/2/1/2 | 0 | — | distance×17 heading×14 start×7 steps×5 lateral×3 | 5 |
| short16 | ft_filtered | 10/32 | 31.25 [16.12, 50.01] | 3/3/3/1 | 0 | — | distance×13 heading×11 start×6 steps×5 lateral×3 | 10 |
| short16 | fixed | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 0 | — | distance×32 start×32 steps×32 | 0 |
| short20 | code | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| short20 | export | 1/32 | 3.12 [0.08, 16.22] | 0/0/0/1 | 27 | limit×27 | heading×28 lateral×23 | 4 |
| short20 | execution | 9/32 | 28.12 [13.75, 46.75] | 3/2/2/2 | 1 | limit×1 | heading×22 lateral×16 | 9 |
| short20 | ft_direct | 8/32 | 25.00 [11.46, 43.40] | 2/2/0/4 | 0 | — | distance×17 heading×14 lateral×10 | 8 |
| short20 | ft_filtered | 5/32 | 15.62 [5.28, 32.79] | 2/1/0/2 | 0 | — | distance×22 heading×21 lateral×15 | 5 |
| short20 | fixed | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 0 | — | distance×32 start×32 steps×32 | 0 |
| short12 | code | 16/16 | 100.00 [79.41, 100.00] | 4/4/4/4 | 0 | — | — | 16 |
| short12 | export | 6/16 | 37.50 [15.20, 64.57] | 1/2/1/2 | 2 | limit×2 | start×7 distance×6 steps×6 heading×2 | 7 |
| short12 | execution | 4/16 | 25.00 [7.27, 52.38] | 0/1/1/2 | 0 | — | distance×7 start×7 steps×6 heading×5 | 4 |
| short12 | ft_direct | 1/16 | 6.25 [0.16, 30.23] | 0/1/0/0 | 0 | — | distance×15 start×15 steps×15 | 1 |
| short12 | ft_filtered | 0/16 | 0.00 [0.00, 20.59] | 0/0/0/0 | 0 | — | distance×16 start×16 steps×15 | 0 |
| short12 | fixed | 0/16 | 0.00 [0.00, 20.59] | 0/0/0/0 | 0 | — | distance×16 start×16 steps×16 | 0 |
| stand | code | 14/16 | 87.50 [61.65, 98.45] | 4/3/3/4 | 2 | slide×2 | — | 16 |
| stand | export | 0/16 | 0.00 [0.00, 20.59] | 0/0/0/0 | 16 | slide×16 | — | 16 |
| stand | execution | 0/16 | 0.00 [0.00, 20.59] | 0/0/0/0 | 16 | slide×16 | drift×1 | 15 |
| long16 | code | 13/16 | 81.25 [54.35, 95.95] | 3/3/4/3 | 0 | — | lateral×3 heading×1 | 13 |
| long16 | export | 0/16 | 0.00 [0.00, 20.59] | 0/0/0/0 | 14 | limit×14 | heading×16 lateral×16 distance×15 | 0 |
| long16 | execution | 0/16 | 0.00 [0.00, 20.59] | 0/0/0/0 | 0 | — | distance×16 heading×16 lateral×16 | 0 |
| long20 | code | 11/16 | 68.75 [41.34, 88.98] | 4/2/3/2 | 0 | — | lateral×5 heading×1 | 11 |
| long20 | export | 0/16 | 0.00 [0.00, 20.59] | 0/0/0/0 | 16 | limit×16 | distance×16 heading×16 lateral×16 | 0 |
| long20 | execution | 0/16 | 0.00 [0.00, 20.59] | 0/0/0/0 | 2 | limit×2 | distance×16 heading×16 lateral×16 | 0 |
| cycle | code | 5/16 | 31.25 [11.02, 58.66] | 1/2/2/0 | 0 | — | p95×11 | 5 |
| cycle | export | 0/16 | 0.00 [0.00, 20.59] | 0/0/0/0 | 16 | limit×16 | p95×16 start×1 | 0 |
| cycle | execution | 0/16 | 0.00 [0.00, 20.59] | 0/0/0/0 | 3 | limit×3 | p95×16 brake×1 | 0 |
| omni-forward | code | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| omni-forward | export | 2/32 | 6.25 [0.77, 20.81] | 0/0/2/0 | 27 | limit×27 | w_drift×20 | 12 |
| omni-forward | execution | 14/32 | 43.75 [26.36, 62.34] | 2/3/7/2 | 3 | limit×3 | w_drift×18 | 14 |
| omni-back | code | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| omni-back | export | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 17 | limit×17 | w_drift×26 vx×21 steps×6 | 0 |
| omni-back | execution | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 2 | limit×2 | vx×30 w_drift×28 steps×4 | 0 |
| omni-left | code | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| omni-left | export | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 25 | limit×25 | vy×32 w_drift×18 | 0 |
| omni-left | execution | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 5 | limit×5 | vy×32 w_drift×20 | 0 |
| omni-right | code | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| omni-right | export | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 15 | limit×15 | vy×32 w_drift×15 steps×6 | 0 |
| omni-right | execution | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 2 | limit×2 | vy×32 w_drift×17 steps×4 | 0 |
| omni-ccw | code | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| omni-ccw | export | 16/32 | 50.00 [31.89, 68.11] | 3/4/5/4 | 16 | limit×16 | — | 32 |
| omni-ccw | execution | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| omni-cw | code | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| omni-cw | export | 6/32 | 18.75 [7.21, 36.44] | 1/3/2/0 | 26 | limit×26 | — | 32 |
| omni-cw | execution | 31/32 | 96.88 [83.78, 99.92] | 7/8/8/8 | 1 | limit×1 | — | 32 |
| omni-arcL | code | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| omni-arcL | export | 12/32 | 37.50 [21.10, 56.31] | 3/2/3/4 | 20 | limit×20 | — | 32 |
| omni-arcL | execution | 29/32 | 90.62 [74.98, 98.02] | 8/8/7/6 | 2 | limit×2 | w×1 | 31 |
| omni-arcR | code | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| omni-arcR | export | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 32 | limit×32 | — | 32 |
| omni-arcR | execution | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| omni-mixL | code | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| omni-mixL | export | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 21 | limit×21 | vy×32 w×1 | 0 |
| omni-mixL | execution | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 0 | — | vy×32 w×2 | 0 |
| omni-mixR | code | 30/32 | 93.75 [79.19, 99.23] | 7/8/7/8 | 0 | — | brake×1 vx×1 | 30 |
| omni-mixR | export | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 28 | limit×28 | vy×31 vx×23 | 1 |
| omni-mixR | execution | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 0 | — | vy×32 vx×29 | 0 |
| omni-reverse | code | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| omni-reverse | export | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 27 | limit×27 | w_drift×30 vx×14 | 1 |
| omni-reverse | execution | 1/32 | 3.12 [0.08, 16.22] | 0/1/0/0 | 1 | limit×1 | w_drift×28 vx×25 | 1 |
| omni-lateral | code | 31/32 | 96.88 [83.78, 99.92] | 8/8/8/7 | 0 | — | w_drift×1 | 31 |
| omni-lateral | export | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 30 | limit×30 | vy×32 w_drift×15 | 0 |
| omni-lateral | execution | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 9 | limit×9 | vy×32 w_drift×15 | 0 |
| omni-pivot | code | 32/32 | 100.00 [89.11, 100.00] | 8/8/8/8 | 0 | — | — | 32 |
| omni-pivot | export | 5/32 | 15.62 [5.28, 32.79] | 3/1/1/0 | 27 | limit×27 | — | 32 |
| omni-pivot | execution | 31/32 | 96.88 [83.78, 99.92] | 8/7/8/8 | 1 | limit×1 | — | 32 |
| omni-blend | code | 31/32 | 96.88 [83.78, 99.92] | 8/8/7/8 | 0 | — | vy×1 | 31 |
| omni-blend | export | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 26 | limit×26 | vy×30 vx×23 w_drift×12 | 0 |
| omni-blend | execution | 0/32 | 0.00 [0.00, 10.89] | 0/0/0/0 | 4 | limit×4 | vx×32 vy×32 w_drift×20 w×1 | 0 |

## 配对结果

成功率差取候选减对照，单位为百分点。下界沿用登记的单侧 95% 保守算法。完整连续指标、族别、进阶口径与重采样区间查同名 JSON。

| 任务 | 对照 | 仅代码 | 仅对照 | 均过 | 均失败 | 差 | 下界 |
|---|---|---:|---:|---:|---:|---:|---:|
| short16 | export | 28 | 0 | 4 | 0 | 87.500 | 60.117 |
| short16 | execution | 16 | 0 | 16 | 0 | 50.000 | 20.999 |
| short20 | export | 31 | 0 | 1 | 0 | 96.875 | 72.895 |
| short20 | execution | 23 | 0 | 9 | 0 | 71.875 | 42.365 |
| short12 | export | 10 | 0 | 6 | 0 | 62.500 | 14.844 |
| short12 | execution | 12 | 0 | 4 | 0 | 75.000 | 27.032 |
| stand | export | 14 | 0 | 0 | 2 | 87.500 | 41.062 |
| stand | execution | 14 | 0 | 0 | 2 | 87.500 | 41.062 |
| long16 | export | 13 | 0 | 0 | 3 | 81.250 | 33.764 |
| long16 | execution | 13 | 0 | 0 | 3 | 81.250 | 33.764 |
| long20 | export | 11 | 0 | 0 | 5 | 68.750 | 20.747 |
| long20 | execution | 11 | 0 | 0 | 5 | 68.750 | 20.747 |
| cycle | export | 5 | 0 | 0 | 11 | 31.250 | -9.574 |
| cycle | execution | 5 | 0 | 0 | 11 | 31.250 | -9.574 |
| omni-forward | export | 30 | 0 | 2 | 0 | 93.750 | 68.305 |
| omni-forward | execution | 18 | 0 | 14 | 0 | 56.250 | 26.774 |
| omni-back | export | 32 | 0 | 0 | 0 | 100.000 | 78.224 |
| omni-back | execution | 32 | 0 | 0 | 0 | 100.000 | 78.224 |
| omni-left | export | 32 | 0 | 0 | 0 | 100.000 | 78.224 |
| omni-left | execution | 32 | 0 | 0 | 0 | 100.000 | 78.224 |
| omni-right | export | 32 | 0 | 0 | 0 | 100.000 | 78.224 |
| omni-right | execution | 32 | 0 | 0 | 0 | 100.000 | 78.224 |
| omni-ccw | export | 16 | 0 | 16 | 0 | 50.000 | 20.999 |
| omni-ccw | execution | 0 | 0 | 32 | 0 | 0.000 | -10.888 |
| omni-cw | export | 26 | 0 | 6 | 0 | 81.250 | 52.673 |
| omni-cw | execution | 1 | 0 | 31 | 0 | 3.125 | -10.809 |
| omni-arcL | export | 20 | 0 | 12 | 0 | 62.500 | 32.804 |
| omni-arcL | execution | 3 | 0 | 29 | 0 | 9.375 | -8.911 |
| omni-arcR | export | 32 | 0 | 0 | 0 | 100.000 | 78.224 |
| omni-arcR | execution | 0 | 0 | 32 | 0 | 0.000 | -10.888 |
| omni-mixL | export | 32 | 0 | 0 | 0 | 100.000 | 78.224 |
| omni-mixL | execution | 32 | 0 | 0 | 0 | 100.000 | 78.224 |
| omni-mixR | export | 30 | 0 | 0 | 2 | 93.750 | 68.305 |
| omni-mixR | execution | 30 | 0 | 0 | 2 | 93.750 | 68.305 |
| omni-reverse | export | 32 | 0 | 0 | 0 | 100.000 | 78.224 |
| omni-reverse | execution | 31 | 0 | 1 | 0 | 96.875 | 72.895 |
| omni-lateral | export | 31 | 0 | 0 | 1 | 96.875 | 72.895 |
| omni-lateral | execution | 31 | 0 | 0 | 1 | 96.875 | 72.895 |
| omni-pivot | export | 27 | 0 | 5 | 0 | 84.375 | 56.324 |
| omni-pivot | execution | 1 | 0 | 31 | 0 | 3.125 | -10.809 |
| omni-blend | export | 31 | 0 | 0 | 1 | 96.875 | 72.895 |
| omni-blend | execution | 31 | 0 | 0 | 1 | 96.875 | 72.895 |
