const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm'),assert=require('node:assert');
const file=x=>path.join(__dirname,x);
const records=JSON.parse(require('node:zlib').gunzipSync(fs.readFileSync(file('balance/course01/summary.gz'))));
const head=fs.readFileSync(file('graphs.html.in'),'utf8').split('<main>')[0].replace('100 ms 动态平衡','坐起全程');
const html=head+`<main>
<small>MICRODUCK / MATCHED MOTION · 50 Hz</small>
<h1>下蹲、起立与回稳</h1>
<p>每个工况 40 台虚拟个体。线为逐帧中位数，包含失败样本。坐起槽开始为零秒。第 1 秒开始主动下蹲，绿色区域表示坐稳等待，黄色区域表示起立动作，末段为回到步行后的零指令。</p>
<div class="controls"><label>工况 <select id="kind">
<option value="wood16">木地 · 等待 0.32 秒</option><option value="wood39">木地 · 等待 0.78 秒 · q12 拟合</option>
<option value="mat16">软垫 · 等待 0.32 秒</option><option value="mat39">软垫 · 等待 0.78 秒 · 先走 · q12 拟合</option>
</select></label><label><input type="checkbox" id="band" checked>显示冻结版 P10–P90</label>
<label><input type="checkbox" id="old">显示 q12</label><label><input type="checkbox" id="base" checked>显示联合版</label>
</div><div class="bar"><div class="row">
<button id="play">慢放</button><button id="down">下蹲</button><button id="stand">起立</button><button id="walk">交接</button>
<input type="range" id="tick" min="0" value="186" aria-label="时刻"><output id="clock"></output></div>
<div id="legend" class="legend"></div></div>
<div id="msg"></div><div id="grid"></div>
<footer>独立主测前 40 个个体的四种已存在工况。共 800 次仿真，逐条核对原轨迹。关节值为传感角相对 home，位置以主动下蹲前一帧为原点。机身俯仰取物理姿态，角速度取机载读数。不同工况可能同时改变动作历史、动力学与等待，不能由此推断单因素效应。<br>线条重叠时可隐藏联合版或 q12。<a href="DYNAMICS.html">受推 100 ms</a> · <a href="COMPARISON.html">完成与跌倒</a></footer></main>
<script>const data=${JSON.stringify(records)};
const $=id=>document.getElementById(id);
const labels={student:'冻结候选',teacher_joint:'同交接 ONNX',joint:'联合 V6',q12:'实走 q12 代码'},color={student:'#274d9e',teacher_joint:'#087864',joint:'#be572c',q12:'#935886'};
const fields=['机身高度变化 (mm)','俯仰角 (°)','左髋俯仰 (°)','左膝 (°)','左踝 (°)','颈俯仰 (°)','头俯仰 (°)','右膝 (°)','左足载荷 (N)','右足载荷 (N)','质心前后位置变化 (mm)','俯仰角速度 (rad/s)'];
let arms,cur,limit,rise,timer;
const X=i=>55+428*i/limit;
function build(){
 cur=data[$('kind').value];limit=cur.student[1].length-1;rise=limit-299;$('tick').max=limit;
 arms=['student','teacher_joint'];if($('base').checked)arms.push('joint');if($('old').checked)arms.push('q12');
 $('legend').innerHTML=arms.map(n=>'<span style="color:'+color[n]+'">'+labels[n]+'</span>').join('');
 $('grid').innerHTML=fields.map((f,j)=>{
  const band=$('band').checked,seq=arms.map(n=>cur[n][1]).concat(band?[cur.student[0],cur.student[2]]:[]);
  let vals=seq.flatMap(v=>v.map(z=>z[j])),lo=Math.min(0,...vals),hi=Math.max(0,...vals),pad=Math.max(.1,(hi-lo)*.075);lo-=pad;hi+=pad;
  const Y=v=>14+124*(hi-v)/(hi-lo);
  const pts=rows=>rows.map((v,i)=>X(i).toFixed(2)+','+Y(v[j]).toFixed(2));
  let out='<article><h2>'+f+'</h2><div class="values" id="v'+j+'"></div><svg viewBox="0 0 500 164">';
  for(const [a,b,c] of [[150,rise,'#e5f6f2'],[rise,rise+200,'#fff2d1']])out+='<rect x="'+X(a)+'" width="'+(X(b)-X(a))+'" y="14" height="124" fill="'+c+'"/>';
  if(band)out+='<polygon fill="#284da922" points="'+pts(cur.student[0]).concat(pts(cur.student[2]).reverse()).join(' ')+'"/>';
  for(let t=0;t<limit;t+=50)out+='<text x="'+X(t)+'" y="156" text-anchor="middle" font-size="11">'+(t/50)+'s</text>';
  for(const y of [lo,hi,0])out+='<path stroke="#d6e3e1" d="M55 '+Y(y)+' H483"/><text x="50" y="'+(Y(y)+4)+'" font-size="11" text-anchor="end">'+y.toFixed(1)+'</text>';
  for(const n of [...arms].reverse())out+='<polyline fill="none" stroke-width="1.9" stroke="'+color[n]+'" points="'+pts(cur[n][1]).join(' ')+'"/>';
  return out+'<path class="mark" d="M0 10V140" stroke="#172f37" stroke-dasharray="4 3"/></svg></article>'
 }).join('');
 document.querySelectorAll('svg').forEach(el=>el.onclick=e=>{const b=el.getBoundingClientRect();seek(((e.clientX-b.left)/b.width*500-55)*limit/428)});
 seek(+$('tick').value)
}
function seek(t){
 t=Math.max(0,Math.min(limit,Math.round(t)));$('tick').value=t;
 $('clock').textContent=(t/50).toFixed(2)+' s · '+(t<50?'前导':t<150?'坐下':t<rise?'等待':t<rise+200?'起立':'站稳观察');
 $('msg').textContent='距起立指令 '+((t-rise)/50).toFixed(2)+' 秒。点击任意图表可同步定位。';
 document.querySelectorAll('.mark').forEach(el=>el.setAttribute('transform','translate('+X(t)+' 0)'));
 fields.forEach((f,j)=>$('v'+j).innerHTML=arms.map(n=>'<span style="color:'+color[n]+'">'+cur[n][1][t][j].toFixed(2)+'</span>').join(''))
}
for(const id of ['band','base','old','kind'])$(id).onchange=build;
$('down').onclick=()=>seek(50);$('stand').onclick=()=>seek(rise);$('walk').onclick=()=>seek(rise+200);
$('tick').oninput=()=>seek(+$('tick').value);
$('play').onclick=()=>{if(timer){clearInterval(timer);timer=null;$('play').textContent='慢放';return}
 if(+$('tick').value>=limit)seek(0);$('play').textContent='暂停';
 timer=setInterval(()=>{seek(+$('tick').value+1);if(+$('tick').value===limit)$('play').onclick()},65)};
build();
</script></html>`;
const store={kind:{value:'wood16'},tick:{value:186}},node=id=>store[id]??={};
const ctx=vm.createContext({document:{getElementById:node,querySelectorAll:()=>[]}});
vm.runInContext(html.split('<script>')[1].split('</script>')[0],ctx);
for(const key of Object.keys(records))for(const band of [false,true]){
 node('kind').value=key;node('old').checked=node('base').checked=true;node('band').checked=band;ctx.build();
 assert.equal(node('grid').innerHTML.split('<polyline').length,49);
 assert(!/NaN|undefined|Infinity/.test(node('grid').innerHTML));
 for(const btn of ['down','stand','walk'])node(btn).onclick();
 for(let i=0;i<records[key].student[1].length;i++)ctx.seek(i);
}
if(process.argv.includes('--verify'))assert.equal(fs.readFileSync(file('COURSE.html'),'utf8').replace(/\r\n/g,'\n'),html.replace(/\r\n/g,'\n'));
else fs.writeFileSync(file('COURSE.html'),html);
console.log('course playback checked')
