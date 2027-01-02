"""Extend the inventory for engineering diagnostics only. No scoring changes."""
import csv
from .. import registry

PURPOSES = {
    "rescueFit": "揭盲后新开发轨迹的六段局部反馈辨识",
    "rescueScan": "18组髋膝、全轴和风险反馈消融及零增益复现",
    "rescueDelay": "独立新机器30/20 ms连续50次起停预测反馈消融",
    "rescuePanel": "拟选救险律独立压力筛选，连续手柄和相位",
    "rescueCheck": "揭盲后研究版本完整配对验证，未参与选择的开发个体",
    "poseFinal": "205帧静止后实测仿真关节物理角，对照机械零位和读数偏置",
    "gyroFinal": "历史静止角速度代理、加速斜行、复合时序电热干扰与连续变向",
    "phaseFinal": "冻结后时延与停令相位交叉诊断，3秒观察窗，非盲测",
    "pitchFinal": "补测±2、4、5°和205帧静止入场的IMU俯仰敏感性",
    "resolutionFinal": "同机三组物理步长和执行模型，站立、双档直行、连续变速",
    "routeFinal": "冻结包和原版前后切换、混接、联锁与末稳",
    "stickExposure": "120 秒连续手柄，12 次变向与停步，8 类工况",
    "imuExposure": "独立 IMU 单轴安装角，低速与两类变向",
}


def run():
    registry.PURPOSES.update(PURPOSES)
    registry.run(set())
    path = registry.TARGET
    with path.open(encoding="utf-8-sig",newline="") as f:
        rows=list(csv.reader(f))
    for r in rows[1:]:
        key=r[0]
        if key in PURPOSES:
            r[2]="揭盲后专项"
            if key.endswith("Exposure"):
                r[13]="night01_main / export / execution"
                r[20]="experiment01/review/exposure.py experiment01/OPTIMIZATION_LOG.md"
        if key in ("rescueFit","rescueScan","rescueDelay","rescuePanel","rescueCheck"):
            r[2]="揭盲后研发"
            r[20]+=" experiment01/RESCUE.md"
            if key=="rescueFit":
                r[13:19]=["night01_main / velstand 导出离线查询","720000…720255","256","2048","仿真回合，含同机不同参数","220672 个查询帧，6组×52×14 系数"]
            elif key=="rescueCheck":
                r[18]="按单项看跌倒、越界和跟踪，详见 experiment01/RESCUE.md"
        if key=="local01":
            r[20]+=" experiment01/evidence/local01.jsonl.gz"
            r[23]="local01.jsonl"
            r[25]=""
        if key=="phaseFinal":
            r[13]="night01_main / export / execution"
            r[18]="同机相位重复，按延迟及支撑分层，见 experiment01/PHASE.md"
        if key=="official01":
            r[14]="锁定的95个任务组、四族，见 runs/official01/design.json"
            r[13]="night01_main / 配对对照见设计"
            r[18]="逐组独立判定，见 experiment01/REPORT.md。无跨任务总分"
        if key in ["mass_pair","drive_pair"]:
            r[20]="experiment01/evidence/"+key+"ed.csv experiment01/OPTIMIZATION_LOG.md"
        if key in ("weights_code","weights_ref","drive_code","drive_ref"):
            r[13]="night01_main" if key.endswith("code") else "velstand 导出"
            r[18]="原始记录保留30 cm口径，50 cm正式及30 cm进阶见 " + (
                "mass_pair" if key.startswith("weights") else "drive_pair")
    tmp=path.with_suffix(".post")
    with tmp.open("w",encoding="utf-8-sig",newline="") as f:
        csv.writer(f,lineterminator="\n").writerows(rows)
    tmp.replace(path)


if __name__=="__main__":
    run()
