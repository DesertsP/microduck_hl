// Exercise all panel selectors from the self-contained generated HTML.
const fs=require('fs'),assert=require('assert');
const html=fs.readFileSync(process.argv[2],'utf8');
const t=html.split('<script>')[1].split('</script>')[0],a={};
global.document={getElementById:k=>a[k]??={value:null,options:[],add(o){this.options.push(o.v);if(this.value===null)this.value=o.v},setAttribute(k,v){this[k]=v}}};
global.Option=class{constructor(l,v){this.v=v}};
new Function(t)();
function clean(k){
 const s=a[k].innerHTML;assert(s.length>0 && !/NaN|undefined/.test(s),k)
}
for(const key of ['subset','sample','which']){
 const q=a[key];assert(q.options.length>0);
 for(const k of q.options){
  q.value=k;q.onchange();
  if(key==='subset'){clean('metrics');clean('touch')}
  if(key==='sample')clean('plot');
  if(key==='which'){
    clean('track');clean('state');clean('outcome');
    for(let i=0;i<1075;i++){a.seek.value=i;a.seek.oninput();clean('state')}
  }
 }
 console.log(key,q.options.length)
}
console.log(a.flag.textContent);
