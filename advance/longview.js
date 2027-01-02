const variants={old:'原 7 秒 · 步行入口'};
for(let k of [1,2])for(let [tag,title] of Object.entries({
 live:'持续指令',stop:'5 秒停止',again:'16 秒再推',cancel:'5 秒撤销',fault:'5 秒发令故障',
 blocked:'5 秒撤回通行许可',denied:'未给起身许可'})){
 variants[tag+k]='24 秒 · '+(k===1?'手动':'自主')+' · '+title;
}
const atTime=i=>(i/50).toFixed(2)+' s';
const after=i=>i>=0&&frame>=i;
function statusAt(a,v){
 let r=a.r,k=a.actor;
 if(v[6]===5)return '已阻断 · '+r.reason;
 if(after(r.relapse))return v[0]>45?'复跌 · 大倾角':'已发生复跌';
 if(k!=='execution'&&v[6]===1)return ['倒地','等待许可','回中','翻身','检查姿态','起身','站起','阻断'][v[7]]||'恢复中';
 if(scene.cut&&frame>=250)return v[0]>=45?'停令后 · 倒地':'任务已停';
 if(after(r.served))return '已确认续行';
 if(after(r.stable))return v[8]?'站起 · 运动中':'站起 · 等待发令';
 if(after(r.fall))return v[0]>=45?'倒地':'等待稳定确认';
 return v[8]?'运动中':'起步准备';
}
function reason(a){
 if(!scene.long)return '步行入口，未接入启发式起身服务。';
 let r=a.r,rl=a.actor==='execution',base=a.actor==='base';
 if(r.fall<0)return '未跌倒，未触发起身。';
 if(r.stable<0){
   if(rl)return '原生闭环，窗内未达到站起判据。';
   if(r.detected<0)return '跨越物理跌倒阈值，内部未报倒地。';
   if(r.grant<0)return '未授权起身。';
   if(r.blocked>=0)return '起身未完成，阻断码 '+r.reason+'。';
   return r.attempt<0?'窗内未开始起身。':'24 秒内未确认站起。';
 }
 if(r.relapse>=0)return (r.served>=0?'已续行，随后复跌。':'站起后复跌。')+(r.blocked>=0?' 阻断码 '+r.reason+'。':'');
 if(scene.cut&&r.served<0)return '任务已停或失效，无续行要求。';
 if(r.served>=0)return '验证到沿任务方向的实际进展。';
 if(base&&r.detected>=0)return '原主线缺少起身后的续行服务。';
 if(r.start<0)return r.blocked>=0?'阻断码 '+r.reason+'，未重新发令。':'站起后未获有效运动指令。';
 return r.complete_window?'已发令，进度或换脚未达标。':'剩余时长不足 1 秒。';
}
function events(a){
 let r=a.r,rl=a.actor==='execution',mark=(name,i)=>i<0?'':'<button data-frame="'+i+'">'+name+' <b>'+atTime(i)+'</b></button>';
 let s='<div class="item"><b style="color:'+rgb[a.actor]+'">'+names[a.actor]+'</b><p>'+reason(a)+'</p>';
 if(!r)return s+mark('跌倒',a.fall)+'</div>';
 s+=mark('跌倒',r.fall);
 if(!rl)s+=mark('检测',r.detected)+mark('开始起身',r.attempt);
 s+=mark('物理站起',r.stable);
 if(!rl)s+=mark('服务确认',r.ready)+mark('授权续行',r.authorized);
 s+=mark('续行达标',r.served)+mark('复跌',r.relapse)+mark('阻断',r.blocked);
 if(rl)s+='<p>原生 RL，无独立起身权限接口。</p>';
 if(!rl&&r.fall>=0&&r.detected<0)s+='<p>物理判据曾越界，未触发起身服务。</p>';
 if(r.stable>=0&&!r.deep_before)s+='<p>恢复前未达到深度倒地判据。</p>';
 if(r.heading!=null)s+='<p>站起时航向变化 '+(r.heading*180/Math.PI).toFixed(1)+'°</p>';
 return s+'<p>全程有效进度 '+r.effective.toFixed(2)+' '+r.axis+'<br>累计非足冲量 '+r.sum_ns.toFixed(2)+' N·s</p></div>';
}
function label(a){
 if(!scene.long)return a.fall>=0?'跌倒 '+atTime(a.fall):a.passed?'完整通过':'未跌倒';
 let r=a.r;
 if(r.fall<0)return '未跌倒';
 if(r.relapse>=0)return '站起后复跌';
 if(r.stable<0)return '窗内未站起';
 if(r.served>=0)return '已实际续行';
 return scene.cut?'站起 · 已停令':'站起 · 未确认续行';
}
let ticket=0;
async function change(e){
 stop();
 const item=bank.items[el('scene').selectedIndex],sel=el('variant'),id=++ticket;
 if(!e||e.target!==sel){
   let last=sel.value||location.hash.split('/')[1];sel.replaceChildren();
   for(let k of Object.keys(item.choices))sel.add(new Option(variants[k],k));
   sel.value=last in item.choices?last:'live1' in item.choices?'live1':'live2';
 }
 el('meta').textContent='正在解压本地轨迹…';
 try{
   const stream=new Blob([bytes(item.choices[sel.value])]).stream().pipeThrough(new DecompressionStream('gzip'));
   const s=await new Response(stream).json();
   if(id!==ticket)return;
   for(let a of s.actors){
     let raw=a.buffer=new Int16Array(bytes(a.rigid));
     if(s.long)for(let i=105;i<raw.length;i++)raw[i]+=raw[i-105];
   }
   scene=s;
 }catch(error){el('meta').textContent='无法读取本地轨迹，请使用支持 gzip 流解压的新版 Edge 或 Chrome。'+error;return}
 const c=scene.c;
 el('range').max=scene.actors[0].curves.length-1;
 el('meta').textContent='编号 '+c[0]+'　'+jobs[c[1]]+'　'+terrain[c[2]]+'　'+c[6].toFixed(2)+' N·s · '+(c[6]?wave[c[5]]:'无推')+'　世界水平角 '+(c[4]%8)*45+'°　'+(c[6]?'施力 ':'参考 ')+atTime(c[3]);
 el('meta').textContent+=scene.long?(scene.tag==='denied'?'　未给起身许可':'　起身许可 '+atTime(c[3]+70)):'　5 秒结束运动，未接入起身服务';
 el('push').textContent=c[6]?'首次施力':'参考时刻';
 if(scene.second)el('meta').innerHTML+='　<button id="again">16 秒再推 · 0.24 N·s</button>';
 if(el('again'))el('again').onclick=()=>go(scene.second);
 el('head').innerHTML=scene.actors.map(a=>'<div class="item"><span class="key" style="color:'+rgb[a.actor]+'">'+names[a.actor]+'</span><span>'+label(a)+'</span></div>').join('');
 el('metrics').innerHTML=scene.actors.map(a=>'<div class="item" id="m'+a.actor+'"></div>').join('');
 el('legend').innerHTML=scene.actors.map(a=>'<i class="line" style="background:'+rgb[a.actor]+'"></i>'+names[a.actor]).join('　');
 el('events').innerHTML=scene.actors.map(events).join('');
 for(let b of el('events').querySelectorAll('button'))b.onclick=()=>go(+b.dataset.frame);
 go(c[3]);
}
for(let [i,item] of bank.items.entries())el('scene').add(new Option(item.title,i));
const ix=Number(location.hash.slice(1).split('/')[0])-1;el('scene').selectedIndex=ix>=0&&ix<bank.items.length?ix:bank.selected;
el('variant').onchange=change;
