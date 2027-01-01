const sequences=__TIMELINES__;
const titleByKey={jump:'起身目标跳变',lost:'丢失起身成功',incomplete:'续行未达标',manual:'手柄续行',auto:'自主重规划',stopped:'停止后保持'};
const phases=['正常','倒地','回中','翻转','核对仰卧','起身','站稳','锁止'],modes=['原任务','等待恢复','保持','续行','停止','阻断'];
const actors=['base','test'],ticks=$('seek');
for(const key in sequences)$('which').add(new Option(titleByKey[key],key));
const at=i=>65+890*i/1074;
function seek(){
  const p=sequences[$('which').value],i=Number(ticks.value);
  $('clock').textContent='第 '+i+' 帧　'+(i/50).toFixed(2)+' 秒　距施力 '+((i-p.case[3])/50).toFixed(2)+' 秒';
  $('state').innerHTML=table(['策略','姿态阶段','任务阶段','倾角 °','单帧变化 rad','总线','位置 x / y (m)'],actors.map((a,j)=>{
    const [tilt,jump,g,m,hold,x,y]=p[a].values[i];
    return [names[j],phases[g],modes[m],tilt,jump,hold?'停写':'写入',x+' / '+y];
  }));
  $('cursor').setAttribute('transform','translate('+at(i)+' 0)');
}
function drawSequence(){
  const p=sequences[$('which').value],c=p.case;
  $('detail').textContent=[c[0],labels[c[1]],labels[c[2]],labels[c[5]],c[6]+' N·s',p.kind===1?'手柄':'自主'].join('　');
  const axis=(y,t)=>'<path d="M65 '+y+'H955" stroke="#dbe4e1"/><text x="55" y="'+(y+5)+'" text-anchor="end">'+t+'</text>';
  let svg='<svg viewBox="0 0 980 350"><text x="5" y="17">倾角 °</text><text x="5" y="182">单帧目标变化 rad</text>';
  for(const h of [0,90,180])svg+=axis(150-h*2/3,h);
  for(const h of [0,.39,.78])svg+=axis(315-h*150,h);
  for(let j=0;j<2;j++){
    const a=actors[j],points=p[a].values;
    for(const k of [0,1])svg+='<polyline points="'+points.map((v,i)=>at(i)+','+(k?315-v[1]*150:150-v[0]*2/3)).join(' ')+'" stroke="'+colors[j]+'" stroke-width="1.8" fill="none"/>';
  }
  for(let i=0;i<=1050;i+=150)svg+='<text x="'+at(i)+'" y="340" text-anchor="middle">'+(i/50)+'s</text>';
  svg+='<path stroke="#c58834" stroke-dasharray="4 3" d="M'+at(c[3])+' 25V315"/><path id="cursor" d="M0 25V315" stroke="#183637" stroke-width="1.4"/></svg>';
  $('track').innerHTML=svg;
  const marks={down:'检测倒地',grant:'许可',begin:'尝试起身',up:'站稳',walk:'续行',halt:'停止',failure:'锁止'};
  $('outcome').innerHTML=actors.map((a,j)=>'<b style="color:'+colors[j]+'">'+names[j]+'</b>　'+Object.entries(marks).filter(([k])=>p[a].info[k]>=0).sort(([k],[h])=>p[a].info[k]-p[a].info[h]).map(([k,v])=>v+' '+(p[a].info[k]/50).toFixed(2)+' s').join('　')).join('<br>');
  ticks.value=p.frame;seek();
}
if(Object.keys(sequences).length){$('which').onchange=drawSequence;ticks.oninput=seek;drawSequence()}
