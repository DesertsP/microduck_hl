"""Self-contained Chinese comparison board from checked, paired records."""
from .study import *
from .lifecycle import lifecycle
PAGE="""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MicroDuck · 运动抗扰动实测</title>
<style>
:root{--ink:#182e36;--muted:#526771;--base:#8795a3;--test:#007561;--rl:#395dc7;--edge:#dce4e5;--bad:#b33415}
*{box-sizing:border-box}
body{margin:0;background:#f3f6f5;color:var(--ink);font:15px/1.6 system-ui,"Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
main{max-width:1180px;padding:30px 24px 56px;margin:auto}
header{border-top:4px solid var(--test);padding:20px 0 8px}
h1{font-size:clamp(24px,3vw,36px);line-height:1.25;letter-spacing:-.02em;margin:7px 0 12px}
h2{font-size:19px;margin:0 0 8px}
p{margin:4px 0 10px}small,.note{font-size:13px;color:var(--muted)}
a{color:var(--rl)}label{font-weight:600}
select{font-size:15px;background:white;padding:7px 12px;border:1px solid #9daeb6;border-radius:7px;color:inherit}
nav{display:flex;flex-wrap:wrap;gap:12px;align-items:center;margin:18px 0}
section,.stat{background:white;border:1px solid var(--edge);border-radius:12px;padding:20px;margin-bottom:16px}
#kpi{display:grid;grid-template-columns:repeat(4,1fr);gap:12px}
strong{font-size:28px;display:block;line-height:1.55}
.scroll{overflow-x:auto}
table{border-collapse:collapse;width:100%;white-space:nowrap;text-align:right;font-size:14px}
th,td{padding:9px 12px;border-bottom:1px solid #e5ebec}
th{background:#f4f7f8;font-weight:600}
td:first-child,th:first-child{text-align:left}
tr:last-child td{border:0}tr:hover td{background:#f4faf9}
td b{font-weight:650}.test,.gain{color:var(--test)}.rl{color:var(--rl)}.loss{color:var(--bad)}
.bar{min-width:150px;width:25%}.bar i{height:5px;display:block;margin:2px 0;border-radius:0 2px 2px 0}
small i{display:inline-block;width:12px;height:8px;border-radius:2px;margin:0 4px 0 9px}
small i:first-child{margin-left:0}.muted{color:var(--muted)}#desc{margin:8px 0 16px}
@media(max-width:800px){main{padding:12px}section,.stat{padding:13px}#kpi{grid-template-columns:1fr 1fr;gap:6px}.stat{margin-bottom:5px}th,td{padding:7px}strong{font-size:22px}#kpi{margin-bottom:12px}}
@media print{section{break-inside:avoid}.scroll{overflow:visible}nav{display:none}main{padding:0}*{print-color-adjust:exact}}
</style></head><body><main>
<header>
<small>MICRODUCK　/　离线仿真　/　__LABEL__</small>
<h1 id="title">运动抗扰动 · 三方配对对照</h1>
<p id="fixed"></p>
</header>
<nav><label for="mode">观察轨道</label>
<select id="mode"><option value="full">全身 · 正式判定</option><option value="walk">常规 · 早停诊断</option></select>
<label for="scope">样本范围</label><select id="scope"></select><a href="replay.html">7 秒与服务回放</a><a href="#long">跌后起身对比 ↓</a><a href="journey.html">24 秒三方回放 →</a><a href="results/light-failures.csv">轻推失败明细</a></nav>
<div id="kpi"></div>
<section><h2>每档跌倒率</h2>
<small><i style="background:var(--base)"></i>原主线 G37 + RR01<i style="background:var(--test)"></i>纯 C 候选<i style="background:var(--rl)"></i>固定 RL execution　·　同一行的三个横条共用 0–100% 刻度</small>
<div id="desc"></div><div class="scroll" id="levels"></div>
<p class="note">差值为候选减 RL，负值表示候选少跌。区间按整机聚类，用配对差的正态近似估计 95% 范围，仅供描述。无样本差异时不估计区间。分组结果仅作诊断。</p>
</section>
<section><h2>跌倒、完整通过和限位</h2><div class="scroll" id="totals"></div>
<p class="note">完整通过要求没有硬失败、达到运动指标并完成制动。触限回合按全程至少一次计算。裁剪帧占比仅统计首次跌倒或拒写前。以上指标会重叠。</p>
<div class="scroll" id="exchange"></div>
<p class="note">救回表示对照跌、候选没跌。新增表示候选跌、对照没跌。通过丢失独立计算。</p></section>
<section><h2>真实运动与站稳</h2><div class="scroll" id="resumption"></div>
<p class="note">续走要求施力 600 ms 后出现连续 800 ms 的有效进展与至少两次支撑切换，并满足倾角和滑移检查。时延从施力到首次验证完成，最早为 1,400 ms。换脚数反映运动持续性，不能单独证明某一步救回。</p>
<h2>无推时的运动能力</h2><p class="note">下表固定为全身轨无推组，每台计一次。取 4 秒内沿指令方向的实际位移或转角中位数。移动距离以米计，转向以弧度计。</p><div class="scroll" id="clean"></div>
</section>
<section><h2>跌倒保护</h2><p class="note">固定为全身轨七项运动、三方均跌倒的交集。头先触地含同时触地。短冲量从该部位首次接触起累积 100 ms。</p><div class="scroll" id="impact"></div></section>
<section id="long">
<h2>跌倒后谁能站起，谁能继续运动？</h2>
<p>独立 24 秒仿真，启发式接入起身服务，RL 执行原生闭环。此处单独筛选，保留上方九档结果。</p>
<nav><label for="life">持续指令</label><select id="life">
<option value="live/common">三方共同跌倒</option><option value="live/all">全部运动</option>
<option value="live/deep">三方均深度倒地</option><option value="live/paired">候选与 RL 均跌倒</option>
<option value="manual/all">手动新指令</option><option value="auto/all">自主重规划</option>
<option value="0.44/all">0.44 N·s</option><option value="0.84/all">0.84 N·s</option><option value="1.2/all">1.20 N·s</option>
</select><a href="journey.html">查看全程回放 →</a> <a href="LONG.md">判据和分母</a></nav>
<div class="scroll" id="lifetable"></div>
<p class="note">物理站起要求连续 0.5 秒姿态、承重和角速度合格。深度倒地要求首次恢复前高度低于 60 mm 或倾角超过 60°。实际续行还需验证连续 1 秒有效运动。计时均从跌倒开始，只统计达到事件者。原主线缺少同等续行服务。累计冲量含持续压地。</p>
<h2>第 5 秒停止对起身的影响</h2>
<div class="scroll" id="halttable"></div>
<p class="note">每版 336 组。直接停止会撤回当前起身许可，候选在起身途中的 148 例全部阻断。取消速度任务时保留既有起身许可，候选有 6 次复跌。RL 两组均收到相同零速。两种操作均未重新执行旧速度。</p>
</section>
<section id="svc"><h2>跌倒后起身与任务续行</h2><div id="service"></div></section>
<footer class="note">同机、同指令、同地面、同一施力时序，各自闭环运行。控制器冻结后不再按各档切换版本。仅代表离线样本。<a href="REPORT.md">详细报告</a> · <a href="results/full-discordant.csv">逐例反例</a> · <a href="results/totals.json">统计数据</a></footer>
</main><script>
const D=__DATA__, labels={motion:'全部运动',walk:'前进',fast:'快走',back:'后退',sideL:'左移',sideR:'右移',turnL:'左转',turnR:'右转',left:'左单脚',right:'右单脚',both:'双脚',transfer:'换脚期',early:'提前结束',hit:'短推',press:'持续推',train:'连续三推',wood:'木地面',mat:'垫面',patch:'局部变化',enter:'进入垫面',exit:'离开垫面',split:'左右分界'};
const keys=['base','test','execution'],names=['原主线','纯 C 候选','RL'],get=id=>document.getElementById(id),n=x=>x.toLocaleString('zh-CN'),pct=(a,b)=>b?(a*100/b).toFixed(2)+'%':'—',signed=x=>(x>0?'+':'')+x.toFixed(2),tone=x=>x<0?'gain':x>0?'loss':'muted';
function table(id,cols,rows){get(id).innerHTML='<table><thead><tr>'+cols.map(v=>'<th>'+v+'</th>').join('')+'</tr></thead><tbody>'+rows.map(row=>'<tr>'+row.map(v=>'<td>'+v+'</td>').join('')+'</tr>').join('')+'</tbody></table>'}
function levels(d,sel){return D.levels.map(x=>[x,d[(sel==='motion'?'level':sel)+'/'+x]]).filter(x=>x[1])}
function refresh(){
 const m=get('mode').value,q=get('scope').value,d=D[m],o=d[q],t=o.test,r=o.execution,b=o.base,F=levels(d,q),pass=F.filter(([x,y])=>y.rl.delta<=0).length;
 get('desc').textContent=n(o.n)+' 组配对，涉及 '+n(o.machines)+' 台模拟个体。'+(m==='walk'?'常规轨可能提前终止，不用于正式判定。':'全身轨保留拒写后轨迹和施力前失败。')+(q.startsWith('phase/')?'本组按候选施力前支撑分类。':'');
 get('kpi').innerHTML=[['候选跌倒率',pct(t.falls,o.n),n(t.falls)+' / '+n(o.n)],['相对 RL',signed(o.rl.delta)+' 个百分点',(t.falls<=r.falls?'净少跌 ':'净多跌 ')+n(Math.abs(r.falls-t.falls))+' 次'],['追平或超越 RL',pass+' / '+F.length+' 档','逐档判定，互不抵消'],['完整通过率',pct(t.passes,o.n),'原主线 '+pct(b.passes,o.n)]].map(a=>'<div class="stat"><small>'+a[0]+'</small><strong>'+a[1]+'</strong><small>'+a[2]+'</small></div>').join('');
 table('levels',['冲量 N·s','配对数','跌倒率','原主线','候选','RL','差值 · 百分点','95% 区间'],F.map(([x,y])=>[Number(x).toFixed(2),n(y.n),'<div class="bar">'+keys.map((k,i)=>'<i style="width:'+pct(y[k].falls,y.n)+';background:var(--'+['base','test','rl'][i]+')"></i>').join('')+'</div>',...keys.map((k,i)=>'<span class="'+k+'" title="'+n(y[k].falls)+' 次跌倒">'+pct(y[k].falls,y.n)+'</span>'),'<b class="'+tone(y.rl.delta)+'">'+signed(y.rl.delta)+'</b>',y.rl.low===null?'—':signed(y.rl.low)+' 至 '+signed(y.rl.high)]));
 table('totals',['策略','跌倒','完整通过','硬失败','拒写','提前结束','触限回合','裁剪帧占比','滑移中位 mm'],keys.map((k,i)=>{const a=o[k];return [names[i],n(a.falls),n(a.passes),n(a.hard),n(a.refused),n(a.truncated),n(a.limit),pct(a.sat,a.span),a.slip.toFixed(1)]}));
 table('exchange',['候选相对','救回','新增','净救回','新增通过','通过丢失'],[o.parent,o.rl].map((a,i)=>[i?'RL':'原主线',n(a.saved),n(a.extra),n(a.saved-a.extra),n(a.gain),n(a.lost)]));
 if(m==='full')table('resumption',['策略','未跌倒','确认续走','确认时延中位 ms','未跌且至少三次换脚'],keys.map((k,i)=>{let a=o[k];return [names[i],n(o.n-a.falls),n(a.resume),a.ms===null?'—':n(a.ms),n(a.switched)]}));
 else get('resumption').textContent='续走仅在全身轨统计。';
}
function start(){
 const F=levels(D.full,'motion'),p=F.filter(([x,y])=>y.rl.delta<=0).length,q=get('scope');
 get('title').textContent='运动抗扰动　'+p+' / '+F.length+' 档追平或超越 RL'+(p<F.length?'，未通过':'');
 get('fixed').textContent='全身轨七项运动共 '+n(D.full.motion.n)+' 组配对，候选相对原主线净少跌 '+n(D.full.motion.base.falls-D.full.motion.test.falls)+' 次，相对 RL 净少跌 '+n(D.full.motion.execution.falls-D.full.motion.test.falls)+' 次。';
 if(p<F.length)get('fixed').textContent+=' 落后的档位为 '+F.filter(([x,y])=>y.rl.delta>0).map(([x,y])=>x+' N·s（多跌 '+(y.test.falls-y.execution.falls)+' 次）').join('、')+'。';
 q.add(new Option(labels.motion,'motion'));
 for(let [prefix,name] of Object.entries({task:'动作',wave:'推力',floor:'地面',phase:'候选支撑'})){
 for(let k of Object.keys(D.full)){let x=k.split('/');if(x.length===2&&x[0]===prefix&&D.walk[k])q.add(new Option(name+' · '+labels[x[1]],k))}
 }
 q.onchange=get('mode').onchange=refresh;refresh();
 let clean=D.progression.filter(r=>!r.pushed&&r.group==='all');
 table('clean',['动作','机器数','原主线','候选','RL','候选换脚中位数','候选通过数'],clean.filter(r=>r.actor==='test').map(r=>[labels[r.task],r.n,...keys.map(k=>clean.find(x=>x.task===r.task&&x.actor===k).actual.toFixed(3)),r.steps,r.passed]));
 let a=D.impact.filter(r=>r.group==='triple');
 if(a.length)table('impact',['策略','共同跌倒','头先触地','头峰 P95 N','头短冲量 P95 N·s','躯干峰 P95 N','躯干最坏 N'],keys.map((k,i)=>{let x=(f,g)=>a.find(z=>z.actor===k&&z.field===f&&z.axis===g),h=x('peaks','head'),t=x('peaks','trunk');return [names[i],n(h.n),n(h.first),h.p95.toFixed(1),x('short','head').p95.toFixed(3),t.p95.toFixed(1),t.worst.toFixed(1)]}));
 if(D.long){
   const frac=(x,y)=>y?n(x)+' / '+n(y):'—';
   function life(){
     let k=get('life').value,h=D.long.filter(x=>x.group+'/'+x.subset===k);
     const row=(name,f)=>[name,...h.map((x,i)=>'<span class="'+keys[i]+'">'+f(x,i)+'</span>')];
     table('lifetable',['指标',...names],[
       row('首次跌倒 / 全部条件',x=>frac(x.fallen,x.n)),
       row('物理站起 / 跌倒',x=>frac(x.stable,x.fallen)),
       row('站起中位时间 · 秒',x=>x.up_s),
       row('内部确认 / 检测',x=>x.detected?frac(x.ready,x.detected):'无接口'),
       row('实际续行 / 跌倒',(x,i)=>i?frac(x.served,x.fallen):'缺少服务'),
       row('确认续行中位时间 · 秒',(x,i)=>i?x.served_s:'—'),
       row('复跌 / 已站起',x=>frac(x.relapse,x.stable)),
       row('站起时航向变化中位数 · rad',x=>x.yaw_rad.toFixed(2)),
       row('累计非足冲量中位数 · N·s',x=>x.total_ns.toFixed(2)),
       row('累计头部冲量 P95 · N·s',x=>x.head95.toFixed(2))
     ]);
   }
   get('life').onchange=life;get('life').value='live/common';life();
   let values=k=>D.halt.filter(x=>x.group===k&&x.subset==='all');
   table('halttable',['策略','跌倒','直接停止后曾站起','取消任务后曾站起','取消任务后复跌'],values('stop').map((x,i)=>[names[i],x.fallen,x.stable,values('cancel')[i].stable,values('cancel')[i].relapse]));
 }else get('long').hidden=true;
 if(!D.service){get('svc').hidden=true;return}
 let t=D.service.test;
 get('service').innerHTML='<p>独立测试 '+n(t.n)+' 例，候选跌倒 '+n(t.falls)+' 次，其中起身 '+n(t.up)+' 次。起身后再次跌倒 '+n(t.relapse)+' 次。RL 没有同等服务，未参与此项。</p><div class="scroll" id="routes"></div><p class="note">只对运动任务统计续行。手动需要新指令，自主需要定位、重规划和可通行许可，续行需实测运动。仿真显式提供空旷场地信号。</p>';
 table('routes',['任务','跌倒','起身','获准续行','实际续行'],[t.manual,t.auto].map((a,i)=>[i?'自主':'手动',a.falls,a.up,a.granted,a.served]));
}
start();
</script></body></html>"""
def render(data,output,label):
    text=PAGE.replace('__LABEL__',label).replace('__DATA__',dump(dict(data,levels=list(map(str,LEVELS)))).replace('</','<\\/'))
    output.write_text(text,encoding='utf-8')
if __name__=='__main__':
    dry=sys.argv[1]=='dry'
    target=STORE/'preview' if dry else DIR/'results'
    data=json.loads((target/'totals.json').read_bytes())
    if not dry:data['service']=lifecycle(DIR/'evidence/service')
    if not dry and (DIR/'journey/summary.csv').exists() and (DIR/'journey/halt.csv').exists():
        import csv
        for key,file in [('long','summary'),('halt','halt')]:
            with (DIR/'journey'/(file+'.csv')).open(encoding='utf-8-sig') as f:
                data[key]=[{k:(v if k in ('group','actor','subset') else None if not v else float(v))
                           for k,v in row.items()} for row in csv.DictReader(f)
                           if row['group'] in ('stop','cancel','live','manual','auto','.44','0.44','0.84','1.2')
                           and (row['subset']=='all' or row['group']=='live')]
    render(data,target.parent/'dashboard.html','流程预演' if dry else '独立留出')
