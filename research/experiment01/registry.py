"""Build a conservative inventory from an explicit allow-list, receipts and sealed evidence.
No blind key handling. No calls to simulation. Run as python -m experiment01.registry [active names].
"""

import csv
import datetime
import hashlib
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

from .catalog import records

ROOT = Path("experiment01")
TARGET = ROOT / "EXPERIMENT_REGISTRY.csv"
UNKNOWN = "未记录"
HEAD = [
    "批次",
    "状态",
    "阶段",
    "开始UTC+8",
    "结束或最近写入UTC+8",
    "时间依据",
    "目的与条件",
    "脚本",
    "复现入口与参数",
    "命令依据",
    "启动分支",
    "启动提交",
    "版本依据",
    "候选或参数",
    "种子范围或划分",
    "不同种子数",
    "回合数",
    "统计单位",
    "结果与异常",
    "记录路径",
    "摘要或关联文档",
    "封存节点",
    "非启动快照提交",
    "可恢复归档",
    "仅哈希",
    "本地未封存",
    "主记录SHA256",
]
EXCEPTIONS = {
    "quiet01": "作废，TCC 静态表达式",
    "land01": "作废，零增益不恒等",
    "land02": "作废，零增益不恒等",
    "load01": "中断，缺口另见 load01b",
    "teach-30000": "残留，未确认完成",
    "rescue01": "完成，实际全部抖动",
}
PURPOSES = {
    "longpress04": "18 与 longpress03 同机同八组环境复核",
    "ankle02": "补充17、18 在 ankle01 同个体踝安装与读数的成对对照",
    "qualify05": "18 在 qualify03 同个体整包回归及操纵",
    "qualify06": "18 在 qualify04 同个体历史回归及操纵",
    "longpress03": "14、16、17 新机器重复运行跨八种干扰压力，时间步长复核",
    **{f"chain{j}": f"整包 {j} 与 chain03 同机同物理序列纯代码对照" for j in [14,17,18,19,20]},
    "slew01": "手柄阶跃、8帧和18帧线性变化，停令不缓变，全幅命令评分",
    "ankle01": "50 次连续起停，双踝镜像机械安装与读数分离、两种 velstand 对照",
    "qualify04": "七例及相邻工况、历史长测和新个体持续操作回归",
    "longpress01": "11/14/15 三套在八类条件下每台50次连续变速起停",
    "longpress02": "16/17/18 三套同台对照 longpress01",
    "stick01": "既有手柄指令幅度和合成变向序列的同机配对，含镜像及复合压力",
    "qualify03": "五个整包的常规、连续与复合操纵及分项压力",
    "chain03": "16整包的行走、坐起、踢球与恢复连续交接对照",
    "preflight02": "14整包公开开发复核、保留原始轨迹与回放抽查",
    "drive_pair": "冻结候选与驱动专项基线的事后配对分析",
    "mass_pair": "冻结候选与配重专项基线的事后配对分析",
    "pulse05": "相同个体六种扰动两档起停对照",
    "pulse06": "四个权重在新个体50次连续变速复核",
    "project01": "仅按重力外推触发的连续变速起停",
    "project02": "仅按重力外推触发的六类复合起停",
    "startupFinal": "冻结后单列的组合装配与短程启动检查",
    "nativecheck02": "独立 C 逐帧检查，增加坐稳后直接起立的第九个槽位",
    "skillabi01": "预演同批动作、恢复的完整轨迹哈希对照",
    "pulse04": "整包修正后连续50次随机起停",
    "qualify02": "修正后四个整包的常规及持续操纵留出对比",
    "abi01": "修正浮点实参后完整基线及脉冲分支回归",
    "damping01": "姿态扰动激活阈值、释放时间及噪声死区，保持几何不变",
    "damping02": "完整600秒验证安静窗口参数",
    "reversal01": "复合反向时暂时控制三个方向幅度与角加速度",
    "corner02": "修正后的反向分支在未用机器与连续遥控上验证",
    "pulse02": "旧编译路径的50次连续起停，不能据此比较标称脉冲参数",
    "pulse03": "表达式修正后按 pulse01 相同条件检验短时反馈",
    "durable01b": "校正整包路径后按原样本进行站立、起停与跨地面复核",
    "preflight01": "公开开发划分，整包演练及全量目标重建",
    "chain02": "五组完整行走、停止、坐起、踢球、再行走交接对比",
    "route03": "原版和开发包逐技能交接，含完整准备和恢复窗口",
    "warmcheck01": "同一踢球控制器的三种前序状态和有球无球试验",
    "regress01": "整包七例、镜像、相邻相位、扰动与三台长测反例复核",
    "regress02": "双整包与两种原版配置的连续操纵和异常世界",
    "qualify01": "四个整包的独立全向、常规起停和复合操纵",
    "durable01": "四个整包的十分钟站立、两档跨地面与五十次起停",
    "pulse01": "短时惯性干预，首帧至120毫秒与持续反馈对比",
    "official01": "唯一候选封存后按注册方案配对，按组见正式验收报告",
    "nativecheckFinal": "交付包独立运行、目标精度与状态一致性",
    "weights_code": "冻结包配重专项，与原版同条件配对",
    "drive_code": "冻结包驱动专项，与原版同条件配对",
    "change04": "高速斜行组合入围者的第二轮独立压力",
    "exit01": "有球、空脚及三种进入方式的收腿消融",
    "warmkick01": "带坐起前序的落脚自稳联合搜索",
    "stops01": "按候选真实观测和前帧动作采集离线纠错参考",
    "localstop01": "分任务与联合反馈的 GPU 局部最小二乘",
    "gate01": "收步相位、角速率与预估倾倒风险门控",
    "gate02": "新纠错局部增益收步回归",
    "change02": "突变横移、高速斜向组合压力",
    "change03": "突变组合时延分层",
    "route02": "剩余416台原技能前后均用velstand",
    "chain01": "行走、停止、坐立、踢球、再行走连续交接",
    "align01": "启动静止偏差补偿与真实初始倾斜的冲突",
    "floor06": "四向触地及抬高恢复对比",
    "rising06": "四向恢复负载、供电及时序压力",
    "dynamic06": "受推翻倒与恢复",
    "settle01": "惯性收步和已知失败世界回归",
    "settle02": "50 次连续变速起停",
    "stance04": "长站接触风险，足向、支撑宽度及蹲深因子试验",
    "still04": "站姿入围组合十分钟完整对照",
    "nativecheck01": "独立 C 调用，重置与故障锁定",
    "rehearsal01": "公开开发种子评测流程演练，非盲测",
    "reserve01": "机械零位裕量与动作损失",
    "jump06": "从 jump05_94 缩小步长复核腾空",
    "flight07": "两次离地精调及旧版召回",
    "reweight01": "后退起步移重消融",
    "feet03": "左右踢球及小跳交叉验证",
    "seat04": "坐起末段接管相位",
    "land06": "热启动及低压困难例起身",
    "pad03": "组合命令缓冲，spawn 初始化失败",
    "pad03b": "修正初始化后组合指令限幅",
    "pad04": "长指令组合压力",
    "catch01": "腿部击球及翻滚结束前的平衡反馈消融",
    "landCompare6": "比较两批起身末段困难例",
    "jump05": "双脚同步离地与着地窗口精调",
    "ball01": "双向踢球交接与球速共同搜索",
    "risingseat01": "固定承重坐姿下独立起立及七项压力",
    "mixed01": "全向运动的不对称和复合偏载对照",
    "mixed02": "全向运动的时间步、延迟与电热对照",
    "change01": "短时横向反转与高速组合过渡",
    "flight06": "共同抽样复验踢球及真实腾空",
    "route01": "原技能前后切回 velstand，含电压倍率和坐姿时长对照",
}
FACTS = {
    "chain01": "常规连续组合 code 115/256；跌138，其中踢球及收尾128",
    "exit01": "650帧前序后，7号收腿有球51→21跌、无球49→18跌，有球仅1/96有效",
    "floor06": "四向两种初态 land06_54 确认5086/5120，原版5049",
    "flight07": "jump06_109 272/480，158硬失败",
    "align01": "11-1:5@14 消除偏差组69跌，但实际倾斜6度反增19跌",
    "change02": "11-1:3+0 为1597/2080、17硬失败，+4 为1655、18硬失败",
    "stance04": "86种姿态的69秒短窗推测，未按十分钟验收",
    "still04": "每版192台，quiet03_75 通过163，hold01_35 通过156，均无跌倒",
    "change01": "11-1:3+3 为1122/1280，无硬失败；无补偿1087，1硬失败",
    "flight06": "ball01_61 左通过612/640，ball01_84 右629/640；jump05_87 通过292、跌341",
    "rehearsal01": "2880 条开发评测，2464 份前后目标逐值重建及校验，50次起停仅5/16",
    "route01": "共同衔接480条旧字段全等，velstand返回左右踢平衡升至90、92/96，仍越界",
    "route02": "与route01合计512台，详见HANDOFF.md",
    "pad04": "11-1:3 606/768，2硬失败",
    "landCompare6": "land06_54 满足1019/1024，压力506/512",
    "mixed01": "8-0:5 满足4446/4608，12硬失败",
    "mixed02": "11-1:5 满足4795/4992，60次跌倒，其中56次在±6°安装组",
    "reserve01": "20 mrad 后坐立418→488/512，限位65→0，跌倒28→20",
    "still03": "quiet03_75 111/128，原 hold01_35 107/128，均只有滑移失败",
    "pad03b": "11-1:5 为914/1088、零硬失败，11-1:4 为927但2硬失败",
    "intB": "8-2 与 8-4 均通过 2263/2304 且无硬失败",
    "catch01": "左右踢球硬跌 26→5 和 21→8，翻滚接入同一反馈退化",
    "risingseat01": "step0_3_1 通过629/640，tab2-2 仅178，后者跌倒461",
    "pad03": "零条有效数据，回执异常",
    "pad01": "同 896 个序列 prev 跌 68、8_1 跌 9，制动失败 38→67",
    "land01": "作废，不能按 wins 选优",
    "land02": "作废，不能按 wins 选优",
    "omni_combined01": "8-7 通过 3062/3136，7 次硬失败",
    "front02": "直接前倒起身仍无成功",
    "rescue01": "20480 条采集轨迹全部有通信抖动",
    "ref01": "导出短测两档通过 19/256、12/256",
    "teach-40000": "3276800 个开发帧",
    "local01": "局部反馈扫描，详见 evidence/local.json",
    "endure01": "原 30 cm 长测 15、21/128；站立 5/128、起停 0/128",
    "sen01": "sen6 和 sen11 各 1022/1024，均有 51190 失败",
    "nav01": "8178 有效样本，航向 RMS 0.00226→0.00139 rad/s",
    "fullstand01": "quiet02-86 为 57/80，有跌倒",
    "ntest01": "1-0.001-1 原 77、84/144，修订 104、113/144",
    "cases01": "8 条逐值一致；124021 早跌，124094 收步跌，124125 距离不足",
    "speed01": "m0-v0-s1 为 207/256，零硬失败",
    "still01": "hold01-35 为 66/80",
    "halt01": "第117代 75% 修正 43/48，零硬失败",
    "guard01": "guard1-0 常规 1915/1920，压力 1910/1920",
    "guard02": "sen6-0.39-0.65 两组各4次硬失败",
    "weights_ref": "820 g 总重最大误差 2.28e-13 g，未配对前仅原版",
    "launch01": "1-0.245-27 无硬失败、一次软失败，限起步",
    "still02": "hold01-35 为 77/96，19 次承重路径硬失败",
    "omni_screen01": "1-1 满足 974/1344，7 次跌倒",
    "omni_ref": "导出 175、现场滤波 664/1792",
    "seven01": "旧版 7 跌，初始统一版 7/7",
    "seven02": "邻域 294 条，旧版、统一、外推跌倒 102、19、1",
    "landCompare3": "land03_76 为 1132/1152，压力 551/576",
    "landCompare5": "land05_44 为 1512/1536，压力 751/768",
    "rising01": "land03_85 确认 2994/3072",
    "rising02": "land03_85 确认 5869/6144",
    "correct01": "8_1_0 满足 1981/2016，零硬失败，20 次制动失败",
    "varied01": "姿态 15 ms 通过 4466/4608，跌倒 27",
    "floor05": "land05_44 确认 5035/5120，关反馈 4154",
    "poses03": "seat02_34 高度达标 512/512，标称大腿未承重",
    "kicks02": "左右初筛 345、335/384，仍有硬失败",
    "sides03": "kickL01_60 交叉镜像 286、284/320",
    "jump02": "未通过腾空与落地",
    "jump03": "未通过腾空与落地",
    "allaxis01": "8 套反馈增益，CUDA 峰值 8.91 GB",
}


def read(p):
    return json.loads(p.read_bytes())


def stamp(v):
    return datetime.datetime.fromtimestamp(
        v, datetime.timezone(datetime.timedelta(hours=8))
    ).isoformat(timespec="seconds")


def digest(p):
    with p.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def entries():
    items = records()
    for f in (ROOT / "receipts").glob("*.start.json"):
        key = f.name.split(".")[0]
        assert key != "vault"
        items.setdefault(
            key, (read(f)["command"], PURPOSES.get(key, "见 OPTIMIZATION_LOG"))
        )
    return items


def manifests():
    res = defaultdict(dict)
    for f in sorted((ROOT / "checkpoints").glob("*/manifest.json")):
        z = read(f)
        for name, meta in z.get("runs", {}).items():
            res[name][f.parent.name] = (z["commit"][:9], meta, {})
        for key, sha in z["files"].items():
            name, sub = key.split("/", 1)
            res[name].setdefault(f.parent.name, (z["commit"][:9], {}, {}))[2][sub] = sha
    return res


def stats(key, main):
    n = 0
    wins = 0
    seeds = set()
    candidates = set()
    reasons = Counter()
    outcomes = Counter()
    count = 0
    with main.open("rb") as f:
        for line in f:
            r = json.loads(line)
            n += 1
            if isinstance(r, list):
                candidates.add(r[0])
                seeds.add(r[1])
                wins += int(r[4])
                count += 1
            else:
                if "seed" in r:
                    seeds.add(int(r["seed"]))
                who = next(
                    (
                        str(r[k])
                        for k in [
                            "label",
                            "policy",
                            "candidate",
                            "key",
                            "model",
                            "name",
                            "profile",
                        ]
                        if k in r
                    ),
                    "",
                )
                if who:
                    candidates.add(who)
                if key == "phase01":
                    n += max(0, len(r.get("results", [])) - 1)
                if "confirmed" in r or "success" in r:
                    flag = int(r.get("confirmed", r.get("success")))
                    wins += flag
                    count += 1
                    outcomes["确认" if "confirmed" in r else "通过"] += 1
                for k in ["hard", "errors"]:
                    if isinstance(r.get(k), list):
                        reasons.update(r[k])
    result = (
        f"混合记录{next(iter(outcomes), '有效')} {wins}/{count}"
        if count
        else "详见批次记录"
    )
    if reasons:
        result += "，常见标记 " + " ".join(
            f"{k}×{v}" for k, v in reasons.most_common(3)
        )
    label = "、".join(sorted(candidates)[:4])
    if len(candidates) > 4:
        label += f" 等{len(candidates)}项"
    return n, seeds, label, result


def summary(key, p, main):
    units = "仿真回合，含同机不同参数"
    n = UNKNOWN
    ids = set()
    cand = key
    result = "见原始记录"
    split = "开发，具体取样见脚本"
    if main.name == "history.jsonl":
        rows = [json.loads(line) for line in main.open("rb")]
        n = rows[-1].get("evals", UNKNOWN)
        for r in rows:
            if isinstance(r.get("seeds"), list):
                ids.update(i for i in r["seeds"] if isinstance(i, int))
            if "cases" in r:
                ids.update(int(q[0]) for q in r["cases"])
        if key in ["hold01", "brake01", "relief01"]:
            import numpy as np

            for param in p.glob("g*.npz"):
                with np.load(param) as z:
                    ids.update(map(int, z["seeds"]))
        if key.startswith("quiet0") and key != "quiet03":
            ids = {
                80000 + i * 20 + j
                for i in range(len(rows))
                for j in range(8 if i < 40 else 12 if i < 80 else 16)
            }
            n = 40 * len(ids)
        cand = f"第0–{rows[-1]['gen']}代 best"
        result = f"{len(rows)} 代"
        if "wins" in rows[-1]:
            result += f"，搜索内累计满足 {sum(int(r['wins']) for r in rows)}（含重复）"
        if "loss" in rows[-1] and isinstance(rows[-1]["loss"], (float, int)):
            result += f"，末代损失 {rows[-1]['loss']:.4g}"
    elif main.suffix == ".jsonl":
        n, ids, cand, result = stats(key, main)
    elif key == "stops01":
        rows = read(main)
        n = len(rows)
        ids = {r[0] for r in rows}
        result = f"候选历史对应教师查询 {sum(r[5] for r in rows)} 帧"
        cand = "assembly03 / 11-1:5 / 8-0:5"
    elif key == "localstop01":
        n = 0
        units = "复用 stops01 及离线扰动"
        result = f"{len(read(main))} 组局部反馈"
    elif key.startswith("nativecheck"):
        data = read(p / "summary.json")
        cand = data["key"]
        result = f"最大差 {data['max_rad']:.4g} rad，墙钟 >20ms 共 {data['wall']['over20ms']} 次"
        n = len(data["cases"])
        ids = set(range(data["first"], data["first"] + 8))
        units = "输入序列，独立进程每段回放两次"
    elif main.name == "episodes.csv":
        a = list(csv.DictReader(main.open()))
        n = len(a)
        ids = {int(r["seed"]) for r in a}
        result = str(dict(Counter(r["status"] for r in a)))
        cand = "ONNX / fixed"
    elif key == "impulse":
        z = [r for x in p.glob("w*.json") for r in read(x)["rows"]]
        ids = {r[1] for r in z}
        n = len(z)
        result = "选 0.09 N·s；含重复标称机"
        cand = "ONNX / fixed"
    elif key in [
        "nav01",
        "omni01",
        "omni02",
        "rescue01",
        "teach-40000",
    ] or key.startswith("gains01"):
        if key.startswith("gains01"):
            q = read(main)
            start, n = q["first"], q["count"]
        else:
            start, n = {
                "nav01": (100000, 8192),
                "omni01": (311000, 10240),
                "omni02": (421000, 16384),
                "rescue01": (450000, 20480),
                "teach-40000": (40000, 8192),
            }[key]
        ids = set(range(start, start + n))
        units = "采样场景，额外离线查询不计回合"
        result = f"采集 {n} 场景"
    elif key in ("drive_pair", "mass_pair"):
        n = 0
        units = "复用同名专项原始记录，无新仿真"
        split = "沿用专项，seed=0 单独汇总"
        cand = "冻结包和 velstand 导出"
        with (p / "effects.csv").open(encoding="utf-8-sig", newline="") as f:
            result = f"{sum(1 for _ in csv.DictReader(f))} 组与本策略标称配对，另存 zero.json"
    elif key in ("impact01", "horizons", "mass_first", "allaxis01"):
        n = 0
        units = "复用记录，无新仿真"
        result = f"{len(list(p.glob('*.npz')))} 组系数或见分析表"
    if ids:
        split = f"{min(ids)}…{max(ids)}（可不连续）"
    return n, units, split, len(ids) if ids else UNKNOWN, cand, FACTS.get(key, result)


def run(active):
    sealed = manifests()
    prev = {}
    if TARGET.is_file():
        with TARGET.open(encoding="utf-8-sig", newline="") as f:
            for row in list(csv.reader(f))[1:]:
                prev[row[0]] = row
    items = entries()
    names = {
        p.name
        for p in Path("runs").iterdir()
        if p.name not in {"vault", "build", "gpudeps"} and p.is_dir()
    }
    if names - items.keys():
        raise ValueError(sorted(names - items.keys()))
    rows = []
    for key, (cmd, title) in items.items():
        if (
            not key.isascii()
            or not key.replace("-", "").replace("_", "").isalnum()
            or key == "vault"
        ):
            raise ValueError(key)
        p = Path("runs") / key
        isfile = key == "local01"
        logs = sealed[key]
        nodes = " ".join(logs)
        archived = {}
        only = {}
        for _, meta, files in logs.values():
            archived.update(files)
            only.update({k: v["sha256"] for k, v in meta.items()})
        for k in archived:
            only.pop(k, None)
        old = prev.get(key)
        status = (
            "排队"
            if not (isfile or p.is_dir())
            else "运行中"
            if key in active
            else EXCEPTIONS.get(key, "完成")
        )
        pre = cmd.startswith("lab ")
        stage = (
            "挑战前"
            if pre
            else "正式盲测" if key == "official01"
            else "独立专项"
            if key.startswith(("weights_", "drive_", "mass_")) or key in ("startupFinal", "nativecheckFinal")
            else "开发/验证"
        )
        start = end = ""
        timing = "目录创建及最近文件写入，非精确进程边界"
        branch = commit = UNKNOWN
        why = "无同时记录，不从快照倒推"
        origin = "据记录或入口重建，并行数可能不同"
        if not pre:
            cmd = "python -m experiment01." + cmd.replace(" ; ", " → python -m experiment01.")
        receipt = ROOT / "receipts" / (key + ".start.json")
        if receipt.exists():
            q = read(receipt)
            branch, commit, start = q["branch"], q["commit"], q["time"]
            cmd = "python -m experiment01." + q["command"]
            origin = "启动回执"
            why = str(receipt.as_posix()) + (
                " 有未提交源码" if q["uncommitted"] else ""
            )
            timing = "启动回执，结束见 end 回执"
            closed = receipt.with_name(key + ".end.json")
            if closed.exists():
                q = read(closed)
                end = q["time"]
                if q["status"] != "complete":
                    status = "异常结束"
            else:
                status = "运行中"
        if pre:
            commit = read(p / "config.json")["git"]["commit"]
            why = "config.json"
        if (
            old
            and old[1] == status
            and old[15] != UNKNOWN
            and old[18] == FACTS.get(key, old[18])
            and old[21] == nodes
            and old[8] == cmd
            and old[6] == title
            and status not in ("运行中", "排队")
        ):
            rows.append(old)
            continue
        if isfile:
            files = [Path("runs/local01.jsonl")]
        else:
            files = [x for x in p.iterdir() if x.is_file()] if p.is_dir() else []
        if files:
            if not start:
                start = stamp((files[0] if isfile else p).stat().st_ctime)
            if not end:
                end = stamp(max(x.stat().st_mtime for x in files))
        raw = next(
            (
                p / k
                for k in (
                    "stats.jsonl",
                    "rows.jsonl",
                    "results.jsonl",
                    "history.jsonl",
                    "episodes.csv",
                    "collect.json",
                    "fit.json",
                    "lengths.json",
                    "zero.json",
                    "summary.json",
                )
                if (p / k).is_file()
            ),
            files[0] if files else p,
        )
        assoc = [
            q.as_posix()
            for q in [
                p / "summary.json",
                p / "advanced.json",
                ROOT / "evidence" / (key + ".json"),
            ]
            if q.is_file()
        ]
        assoc.append("experiment01/OPTIMIZATION_LOG.md")
        n = units = split = count = metric = sha = ""
        cand = "见命令"
        if status not in ("运行中", "排队") and files:
            n, units, split, count, cand, metric = summary(key, p, raw)
            sha = archived.get(raw.name, only.get(raw.name)) or digest(raw)
        if status == "运行中":
            metric = "不统计未封口行"
        others = [x for x in files if x.name not in archived and x.name not in only]
        remainder = f"{len(others)} 个" if others else ""
        if others:
            remainder += "，含 " + " ".join(sorted(x.name for x in others)[:3])
        rows.append(
            [
                key,
                status,
                stage,
                start,
                end,
                timing,
                title,
                cmd.split(" ")[2] if not pre else "lab",
                cmd,
                origin,
                branch,
                commit,
                why,
                cand,
                split,
                count,
                n,
                units,
                metric,
                raw.as_posix(),
                " ".join(assoc),
                nodes,
                " ".join(f"{k}:{v[0]}" for k, v in logs.items()),
                " ".join(sorted(archived)),
                " ".join(sorted(only)),
                remainder,
                sha,
            ]
        )
    rows.sort(key=lambda r: (r[3] or "z", r[0]))
    tmp = TARGET.with_suffix(".tmp")
    with tmp.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(HEAD)
        w.writerows(rows)
    assert all(len(r) == len(HEAD) for r in rows)
    tmp.replace(TARGET)
    print(len(rows), Counter(r[1] for r in rows), len(sealed), len(names))


if __name__ == "__main__":
    run(set(sys.argv[1:]))
