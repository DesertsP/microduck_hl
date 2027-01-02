"""Generate a standalone Chinese pairing dashboard from aggregate tables."""
from pathlib import Path
import json
DIR=Path(__file__).resolve().parent
panels={'final_push':{'front':'前推','rear':'后推'},'final_original':{'reg':'常规','stress':'压力'},'final_fir':{'reg':'差分常规','stress':'差分压力'}}
def data():
    out={}
    for tag,groups in panels.items():
        src=json.loads((DIR/(tag+'.json')).read_bytes())
        for g,label in groups.items():
            p=src[g]
            out[label]={key:p[key] for key in ['n','machines','actors','pairs','groups']}
    return out
page="""<!doctype html><html lang=zh-CN><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>Microduck · 起立制动独立验证</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f5f4ef;color:#152d38;font:16px/1.6 system-ui,sans-serif}
main{max-width:1060px;margin:auto;padding:4vw 3vw}h1{font-size:clamp(26px,4vw,48px);line-height:1.2;margin:8px 0}
header,footer{color:#45616a;font-size:14px}button,select{font:inherit;border:1px solid #c2cfcf;background:white;color:inherit;border-radius:6px;padding:6px 14px;margin:3px;cursor:pointer}
button.active{background:#173c49;color:white}section{margin-top:20px;padding:3%;background:white;border-radius:12px}
table{border-collapse:collapse;width:100%;text-align:right;font-variant-numeric:tabular-nums;white-space:nowrap}td,th{padding:10px 8px;border-bottom:1px solid #dde6e5}th:first-child,td:first-child{text-align:left}
tr:last-child{font-weight:700;background:#e3f3eb}i{height:8px;background:#d76442;display:block;margin-top:5px;border-radius:2px}i.good{background:#158068}
h2{font-size:22px;margin:0 0 10px}small{color:#526974}footer{margin-top:20px}article{overflow:auto}
</style><main><header>MICRODUCK &nbsp; / &nbsp; 503056db &nbsp; / &nbsp; 50 Hz</header>
<h1>坐起时受推，能否稳住？</h1>
<p>冻结后独立仿真 · 1,920 台虚拟个体 · 23,040 个配对条件 · 6 套控制配置</p>
<nav id=tabs></nav><section><h2 id=title></h2><article><table><thead><tr>
<th>配置</th><th>跌倒 ↓</th><th>跌倒率</th><th>完成 ↑</th><th>完成率</th><th>拒写</th><th>请求越界</th></tr></thead><tbody id=body></tbody></table></article>
<small>条形长度统一为 0–100%。完成按动作效果判断，请求越界按回合另列。教师仅用于离线对照。</small></section>
<section><h2>新纯代码相对 <select id=ref></select></h2><p id=compare></p>
<small>差值为新版减对照，单位为百分点。95% 区间按虚拟个体整组重采样 4,000 次。新增跌倒指对照未跌且新版跌倒。</small></section>
<section><h2>按地面和时序查看</h2><article><table><thead><tr><th>分组</th><th>条件</th><th>旧版跌倒</th><th>新版跌倒</th><th>救回</th><th>新增</th><th>新版完成</th></tr></thead><tbody id=slice></tbody></table></article>
<small>同一回合可属于多个分组，不可相加。分组内比较固定对照旧纯代码。木地仅为仿真代理。</small></section>
<footer>原交接与同交接教师均为 sitstand ONNX。原交接回到 q12 步行，同交接回到联合抗扰步行。受推面板与常规、压力面板分别报告。未部署真机。</footer>
<script>
const data=__DATA__, names={q12:'q12',joint:'联合版 V6',onnx:'ONNX · 原交接',teacher_joint:'ONNX · 同交接',student:'旧纯代码',locked:'新纯代码'};
const el=id=>document.getElementById(id), buttons=Object.keys(data);
let current=buttons[0];
for(const k in names)if(k!='locked')el('ref').add(new Option(names[k],k));
el('ref').value='student';el('ref').onchange=render;
function show(key){current=key;render()}
function render(){
 const p=data[current],n=p.n, bar=(v,ok)=>'<td>'+ (100*v/n).toFixed(2)+'%<i class="'+(ok?'good':'')+'" style="width:'+100*v/n+'%"></i></td>';
 el('tabs').innerHTML=buttons.map((k,i)=>'<button onclick="show(buttons['+i+'])" class="'+(k==current?'active':'')+'">'+k+'</button>').join('');
 el('title').textContent=current+' · '+p.machines+' 台 × '+(p.n/p.machines)+' 条';
 el('body').innerHTML=Object.entries(p.actors).map(([k,a])=>'<tr><td>'+names[k]+'</td><td>'+a.fall+'</td>'+bar(a.fall,false)+'<td>'+a.done+'</td>'+bar(a.done,true)+'<td>'+a.refuse+'</td><td>'+a.lim+'</td></tr>').join('');
 const z=p.pairs[el('ref').value], diff=x=>x[0].toFixed(2)+' ['+x[1].toFixed(2)+', '+x[2].toFixed(2)+']';
 el('compare').textContent='救回 '+z.saved+' 条，新增跌倒 '+z.new+' 条。跌倒率变化 '+diff(z.fall)+'，完成率变化 '+diff(z.done)+'。';
 const surfaces={wood:'木地',mat:'软垫',patch:'局部软垫'};
 el('slice').innerHTML=Object.entries(p.groups).filter(([k])=>k in surfaces||k.startsWith('lag')).map(([k,a])=>'<tr><td>'+(surfaces[k]||k.replace('lag','执行 ').replace('_imu',' / IMU ')+' ms')+'</td><td>'+[a.n,a.student[0],a.locked[0],a.saved,a.new,a.locked[1]].join('</td><td>')+'</td></tr>').join('');
}
render()
</script></main></html>"""
if __name__=='__main__':
    text=page.replace('__DATA__',json.dumps(data(),ensure_ascii=False,separators=(',',':')))
    with (DIR/'COMPARISON.html').open('x',encoding='utf8',newline='\n')as f:f.write(text)
