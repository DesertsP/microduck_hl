"""Research log of historical invocations. Commands are relative to python -m experiment01.
New batches with recorded receipts take precedence. No material from the sealed split.
"""

CATALOG = """
impulse|calibrate|冲量和吞吐校准，四档 × 八方向
ref01|development|原版和固定姿态，四执行配置
teach-30000|examples 30000 ?|早期采集残留，原命令与完整性未知
teach-40000|examples 40000 8192 ; dither ; fit runs/teach-40000 ; fit2 ; fit3|直行采样、邻域扰动与 GPU 局部线性辨识
local01|trylocal|最近点与混合插值
rob01|matrix rob|扰动反馈模型
endure01|matrix endure|rob512 耐久四项
sen01|matrix sen|感知缩放与反馈矩阵
stand01|evolve stand01 --jobs 11 --gens 110|独立对称姿态反馈
quiet01|quietsearch quiet01 ?|静止降噪，编译器算式异常，作废
quiet02|quietsearch quiet02 0 5 108|修正静态表达式后重新搜索
nav01|observer_data nav01 8192 11 ; observe_fit nav01 ; navcheck|因果航向估计与重算
fullstand01|panel fullstand01 balance 112000 80 11|10 分钟站立比较
weights_ref|payload_test weights_ref onnx 120000 32 5|820 g 等总重，原版站立与两档长测
ntest01|panel ntest01 position 124000 144 11|长测航向估计与偏航校正
brake01|brakesearch brake01 6 118|支撑相位制动
hold01|holdsearch hold01 0 5 112|静止低带宽和受扰高带宽
horizons|windowfit horizons nav01|窗口长度
impact01|windowfit impact01 nav01 3 4 5 6 7 8 9 10 11 12 13 14 15 16|冲击特征校准
cases01|failure cases01 6 ; counterreport|124021、124094、124125 反事实
speed01|pace speed01 speed long 173000 128 6|起步加速与长测回归
still01|pace still01 hold stand 175000 80 5|多增益长站
halt01|pace halt01 brake cycle 174000 48 6|50 次随机启停
guard01|steady guard01 guard 180000 1920 6 ordinary motor ; risk guard01|随机起停与驱动压力
load01|bearing load01 176000 48 5 hold01-52,hold01-90,stand01-96,quiet02-86,onnx nominal warm20 lowSagFloor LLegWeak|足心位移和驱动力，截断时切片错误
load01b|bearing load01b 176036 12 5 hold01-52,hold01-90,stand01-96,quiet02-86,onnx nominal warm20 lowSagFloor LLegWeak|截断修复后补齐 12 台，独立目录
relief01|reliefsearch relief01 0 6 92|承重姿态慢调
drive_ref|drive_test drive_ref onnx 171000 32 5|舵机电热、零位及通信原版对照
guard02|steady guard02 landing 183000 2304 5 ordinary motor|制动与动作变化率
mass_first|special mass_first weights_ref weights_ref|参考组自身校验，无新物理回合
launch01|launch launch01 205000 864 6|180 帧起步时序交叉
still02|standcheck still02 relief 252000 96 6 nominal|静止姿态消融，双脚足心审计
phase01|landings phase01 230000 12288 6|同前缀四档制动
omni01|omni_data omni01 10240 6 ; omni_fit omni01|全向开发采样及反馈估计
omni_ref|omni omni_ref reference 330000 128 6|全向原版导出与现场配置
omni_screen01|omni omni_screen01 first 330000 96 6|全向第一轮，发现七例
omni_screen02|omni_variants omni_screen02 lateral 331000 128 6|对称化及侧移增益
front01|rise_search front01 front 11 3 96 110|直接前倒起身
back01|rise_search back01 back 11 2 96 150|直接仰卧起身
front02|rise_search front02 front 7 3 91 820|缩短前倒起身
back02|rise_search back02 back 11 2 91 930 back01/95|继承后倒姿态
rollfront01|roll_search rollfront01 front 12 5 3 80 511|前倒转仰卧
omni02|omni_wide omni02 16384 6 ; omni_fit omni02|扩大后退与变向
rollside01|roll_search rollside01 left 12 4 3 80 519|左右倒转仰卧
panelback01|rise_panel panelback01 back01,back02 380000 512 2|仰卧方案初筛
omni_brake01|direction omni_brake01 braking 389000 224 6|全向制动长度
recover01|recover_dev recover01 rollfront01_75/rollside01_75/back02_43,rollfront01_65/rollside01_65/back02_60,onnx 398000 160 3 0|四向串联，walk 负对照
panelroll01|rise_panel panelroll01 rollfront01,rollside01 382000 256 3|翻转到背部
recover02|recover_dev recover02 rollfront01_75/rollside01_75/back02_84 400000 96 3 1|四向起身压力
land01|balance_rise land01 back02_84 5 fb 928 3 86|8bd3093 钳位错误，作废
land02|balance_rise land02 back02_84 4 keys 3669 2 73|8bd3093 钳位错误，作废
omni_launch01|direction omni_launch01 launch 389500 192 6|原地转向和横移入口
land03|balance_rise land03 land01_85 5 combo 925 3 86|修复后从 back02_84 搜索五姿态
land04|balance_rise land04 land02_72 4 robust 4519 2 83|修复后从 back02_84 搜索四姿态
omni_combined01|direction omni_combined01 combined 415000 224 6|组合速度和制动
landCompare3|landing_panel landCompare3 land03 417000 1152 3|五姿态后倒比较
landCompare4|landing_panel landCompare4 land04 417000 1152 2|四姿态后倒比较
seven01|seven seven01|七例原轨迹、相同历史早晚接管
rescue01|rescue_data rescue01 450000 20480 3 ; rescue_fit rescue01|纠错观测采集，所有样本实际均有抖动
dyn01|getup_grid dyn01 land03_76,land04_64 dynamic 490000 192 2|四方向动态推倒
seven02|risk_grid seven02 local 0 0 6|反例镜像、相位和延迟
correct01|risk_grid correct01 correct 485000 224 3 free|制动纠错增益
delays01|risk_grid delays01 grid 470500 224 6|时延、噪声与抖动
barrier01|getup_grid barrier01 land03_76 fault 492000 64 2|净空和时序联锁
skills_ref|skill_panel skills_ref reference 510000 512 2|动作原版参考，轮足下蹲跨模式
rising01|getup_grid rising01 land03_76,land03_76-open,land03_85,land04_64,land04_64-open,back02_84 floor 493000 384 5|反馈消融，四向两初态
rising02|getup_grid rising02 land03_76,land03_85,land04_64 stress 494000 96 5|起身驱动压力
varied01|risk_grid varied01 free 471000 512 6|不同机器与不同停令相位
kicks01|skill_panel kicks01 kickL01,kickR01 510000 320 3|左右踢球首筛
table01|skill_table table01 tables 522000 128 6|各动作反馈分区，速度与交接
flight01|skill_panel flight01 jump01,roll01 510000 256 2|离地及翻转判据
land05|balance_rise land05 land03_85 5 heated 86212 6 100|热衰减与低压恢复
jump02|jump jump02 2 80 5274|闭链蹬伸
jump03|jump jump03 2 74 14671 jump02_79|落地姿态精调
intA|risk_grid intA integrate 530000 224 3 grid|融合及延迟网格
intB|risk_grid intB integrate 530400 256 3 free|融合异机
landCompare5|landing_panel landCompare5 land05 538500 1536 6|后倒电热压力和常规
kicks02|skill_panel kicks02 kickL02,kickR02 511000 384 2|左右单独精调后复核
poses03|skill_select poses03 basic,low02,idle02,seat02 510000 512 3|静态动作、触达、翻转对照
sides03|skill_select sides03 kicks 511000 320 3|双脚交叉镜像
pad01|joystick pad01 start 567000 224 2 nominal|连续手柄变向和中途停令
pad02|joystick pad02 start 568000 48 2 jitter LLegWeak ankleMount+1 mixedFault|连续操纵压力
beak02|reach beak02 2 75 6154|有界俯身反馈
quiet03|still_tail quiet03 6 76 47444|双冲量与静止分段
allaxis01|transient_fit allaxis01|GPU 过渡反馈辨识，复用 omni02 和 rescue01
somer01|tumble somer01 1 3 88 848754|滚转后半段俯仰反馈
jump04|takeoff jump04 2 84 58352|起跳收腿和卸载
floor05|getup_grid floor05 land03_85,land05_44,land05_90,land05_44-open floor 594000 640 6|四向两初态反馈消融
rising05|getup_grid rising05 land03_85,land05_44,land05_90 stress 595000 160 6|四向压力复核
seat03|extra_panels seat03 sitting 596000 448 3|坐姿非足支撑核验
rotation03|extra_panels rotation03 somer01,beak02 596600 512 3|触达与翻转后回正
place01|place place01 2 83 664514|镜像踢球和落地
trans01|risk_grid trans01 transition 599000 208 6 free|过渡反馈异机
trans02|risk_grid trans02 transition 599400 160 6 grid|过渡反馈时延
still03|standcheck still03 quiet03 606000 128 6 nominal|完整 10 分钟静止复核
"""
for row in [
    "sit01 sitstand 2 68 4912",
    "low01 crouch 2 65 6832",
    "idle01 idle_chest 2 64 2656",
    "beak01 ground_pick 2 70 3307",
    "kickL01 kick_left 3 83 12782",
    "kickR01 kick_right 3 83 14433",
    "jump01 hop_stable 2 74 5239",
    "roll01 roulade 2 91 6227",
    "kickR02 kick_right 2 82 35672 kickL01_70",
    "kickL02 kick_left 2 82 36533 kickL01_70",
    "low02 crouch 3 57 2319",
    "idle02 idle_chest 3 47 2335",
    "seat02 sitstand 3 49 2321",
]:
    d, skill, *_ = row.split()
    mod = "pose_refine" if d in ("low02", "idle02", "seat02") else "move_search"
    CATALOG += f"{d}|{mod} {row}|{skill} 姿态搜索\n"
for skill in ("sitstand", "ground_pick", "roulade", "kick_left", "kick_right"):
    CATALOG += f"gains01{skill}|skill_identify gains01 520000 1536 6 {skill}|{skill} 动作反馈辨识\n"
for d in ["dev-001", "dev-002", "sweep-001", "sweep-002"]:
    CATALOG += f"{d}|lab 见 config.json|挑战前接口扫描\n"


def records():
    return {
        k: (cmd, purpose)
        for k, cmd, purpose in (l.split("|") for l in CATALOG.strip().splitlines() if l)
    }
