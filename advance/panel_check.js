// Offline render smoke test for all dashboard filters. Run with Node from the project root.
const fs=require('node:fs'),vm=require('node:vm'),dom={};
const grab=id=>dom[id]??=({value:id==='mode'?'full':'',options:[],add(o){this.options.push(o);this.value||=o.value}});
const page=fs.readFileSync('advance/dashboard.html','utf8');
const ctx={document:{getElementById:grab},Option:function(label,value){Object.assign(this,{label,value})}};
vm.runInNewContext(page.split('<script>')[1].split('</script>')[0],ctx);
for(let mode of ['full','walk'])for(let {label,value} of dom.scope.options){
 dom.mode.value=mode;
 dom.scope.value=value;
 ctx.refresh();
 if((dom.levels.innerHTML.match(/<tr>/g)||[]).length!==10||JSON.stringify(dom).match(/undefined|NaN/))throw Error(mode+' '+value);
}
const options=[...page.split('id="life">')[1].split('</select>')[0].matchAll(/value="([^"]+)"/g)];
for(let [,v] of options){
 dom.life.value=v;
 dom.life.onchange();
 if((dom.lifetable.innerHTML.match(/<td>/g)||[]).length!==40||JSON.stringify(dom).match(/undefined|NaN/))throw Error(v);
 if(v==='live/common'&&!dom.lifetable.innerHTML.includes('352 / 365'))throw Error(v);
}
console.log(dom.title.textContent,dom.scope.options.length*2,options.length);
