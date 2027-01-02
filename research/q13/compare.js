// Offline human-readable companion to final01.json. No simulation dependencies.
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert');
const data=JSON.parse(fs.readFileSync(path.join(__dirname,'final01.json'),'utf8'));
const groups={original_routine:'常规 · 原速度反馈',original_stress:'压力 · 原速度反馈',fir_routine:'常规 · 差分反馈',fir_stress:'压力 · 差分反馈',push_rear:'向后受推',push_front:'向前受推',push_all:'受推合计'};
const names={student:'冻结候选',joint:'联合 V6',q12:'实走 q12 代码',onnx:'ONNX 原交接',teacher_joint:'ONNX 同交接'};
const labels={fall:'跌倒',done:'完成',refuse:'拒写',limit:'请求超限'};
function display(key,base){
 const d=data[key],np=x=>x.toLocaleString('en-US'),pct=x=>(100*x/d.n).toFixed(2)+'%',pair=d.pairs[base];
 const table=Object.keys(names).map(n=>{
  const a=d.actors[n];
  return '<tr class="'+(n==='student'?'focus':n===base?'base':'')+'"><th scope="row">'+names[n]+'</th>'+
   Object.keys(labels).map(m=>{
    const u=m==='limit'?a.hard.limit||0:a[m];
    return '<td><b>'+pct(u)+'</b><small>'+np(u)+' 次</small><div class="track"><div class="'+m+'" style="width:'+pct(u)+'"></div></div></td>';
   }).join('')+'</tr>';
 }).join('');
 const pm=x=>(x>0?'+':'')+x.toFixed(2),interval=m=>pair[m].map(pm);
 const [f,fl,fh]=interval('fall'),[c,cl,ch]=interval('done');
 return '<h2>'+groups[key]+'</h2><p>'+np(d.machines)+' 台虚拟个体 · 每版 '+np(d.n)+' 个条件 · 每个条件均测全部五版</p><div class="scroll"><table><thead><tr><th>控制器</th><th>跌倒 ↓</th><th>完成 ↑</th><th>拒写</th><th>请求超限</th></tr></thead><tbody>'+table+'</tbody></table></div>'+
 '<h3>冻结候选相对 '+names[base]+'</h3><section><div>跌倒率差 <strong>'+f+' <span>个百分点</span></strong><small>95% 区间 ['+fl+', '+fh+']</small><p>救回 '+np(pair.saved)+' 次，新增 '+np(pair.new)+' 次跌倒。</p></div>'+
 '<div>完成率差 <strong>'+c+' <span>个百分点</span></strong><small>95% 区间 ['+cl+', '+ch+']</small><p>新增 '+np(pair.gain)+' 次完成，原完成丢失 '+np(pair.lost)+' 次。</p></div></section>'+
 '<aside>'+(key==='push_front'?'前推是明显短板。比较拒写和完成后，仍应保留更多跌倒这一结论。':key==='push_rear'?'后推中冻结版的补偿步获益较大。切换到前推可见方向差异。':key==='push_all'?'前推与后推表现方向相反。请分方向查看。':'常规与压力使用不同测试条件。两种速度反馈的主测个体不同，不能把差异全部归因于滤波。')+'</aside>';
}
function options(z){return Object.keys(z).map(k=>'<option value="'+k+'">'+z[k]+'</option>').join('')}
const html=`<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Microduck · 坐起对照</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f5f6f2;color:#142d37;font:16px/1.6 system-ui,"Microsoft YaHei",sans-serif}main{max-width:1040px;margin:auto;padding:36px 24px}header{color:#17675e;font-weight:750;letter-spacing:.1em}h1{font-size:clamp(25px,4vw,40px);margin:4px 0}p,h2{margin:6px 0 16px}h2{font-size:21px;margin-bottom:0}nav{display:flex;flex-wrap:wrap;gap:16px;background:#103846;padding:15px 20px;color:white;border-radius:10px;margin:24px 0}select{font:inherit;border:none;border-radius:5px;padding:7px 12px;color:#143743;margin-left:7px;max-width:100%}table{width:100%;border-collapse:collapse;white-space:nowrap;text-align:left;background:white}td,th{padding:11px 14px;border-bottom:1px solid #dae2e0}td{width:19%;font-variant-numeric:tabular-nums}thead{color:#526872;font-size:14px}.focus{background:#e1f4ec}.base{background:#e8eef7}small{display:block;color:#536a71;font-size:13px}.track{background:#d6dfde;height:4px;margin-top:5px}.track div{height:4px;background:#697f90}.track .done{background:#147665}.track .fall{background:#c4542a}.scroll{overflow-x:auto}section{display:grid;grid-template-columns:1fr 1fr;gap:15px}section div{background:white;padding:15px 18px;border-left:4px solid #197c72}strong{display:block;font-size:28px}strong span{font-size:14px}section p{margin:10px 0 0}aside{padding:13px 18px;background:#f9eedc;margin:18px 0}footer{font-size:14px;color:#47606a}a{color:#075e64}label{display:flex;align-items:center}@media(max-width:650px){main{padding:16px}td,th{padding:9px}section{grid-template-columns:1fr}nav{padding:12px;gap:10px}label{font-size:14px}}
</style><main>
<header>MICRODUCK · SITSTAND / 50 Hz</header><h1>从坐姿到站稳，哪一版更可靠？</h1>
<p>独立仿真 · 19,200 组配对 · 96,000 回合 · 冻结源码 b67bc4e0</p>
<nav><label>工况<select id="group">${options(groups)}</select></label><label>比较基线<select id="ref">${options({onnx:names.onnx,teacher_joint:names.teacher_joint,joint:names.joint,q12:names.q12})}</select></label></nav>
<article id="out" aria-live="polite"></article>
<footer>跌倒优先，完成次之。拒写、跌倒和请求超限可重叠，裁剪后动作效果另计。ONNX 原交接使用 q12 步行前后导，同交接使用联合版步行。两者都只模拟技能接口。置信区间按虚拟个体重采样，不能解释为真机概率。<p><a href="REPORT.md">实验报告</a> · <a href="DYNAMICS.html">查看后仰 100 ms 逐帧图</a></p></footer></main>
<script>const data=${JSON.stringify(data)},names=${JSON.stringify(names)},labels=${JSON.stringify(labels)},groups=${JSON.stringify(groups)};
${display.toString()}
const g=document.getElementById('group'),b=document.getElementById('ref'),out=document.getElementById('out');
function draw(){out.innerHTML=display(g.value,b.value)}g.onchange=draw;b.onchange=draw;draw();</script></html>`;
for(const key of Object.keys(groups))for(const ref of Object.keys(data[key].pairs)){
 const body=display(key,ref);
 assert(!/undefined|NaN|Infinity/.test(body));
 assert.equal(body.split('<td>').length,21);
}
assert(display('original_routine','joint').includes('0.65%'));
assert(display('original_routine','joint').includes('98.54%'));
assert(display('push_front','teacher_joint').includes('+10.78'));
const dest=path.join(__dirname,'COMPARISON.html');
if(process.argv.includes('--verify'))assert.equal(fs.readFileSync(dest,'utf8').replace(/\r\n/g,'\n'),html.replace(/\r\n/g,'\n'));
else fs.writeFileSync(dest,html);
console.log('28 comparisons OK')
