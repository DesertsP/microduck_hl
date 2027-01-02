// Exercise the self-contained page against the expected frozen report in Node.
// A minimal simulated document checks the displayed counts, independent of CSS.
import assert from "node:assert/strict";
import fs from "node:fs";
import vm from "node:vm";
const page=fs.readFileSync(new URL("./index.html",import.meta.url),"utf8");
const elements=new Map([...page.matchAll(/\bid="([^"]+)"/g)].map(m=>[m[1],{
  value:"", innerHTML:"", textContent:"", querySelectorAll:()=>[]
}]));
const at=id=>elements.get(id);
const ctx=vm.createContext({document:{getElementById:at}});
const evalIn=source=>vm.runInContext(source,ctx);
evalIn(page.match(/<script>([\s\S]*?)<\/script>/)[1]);
const html=id=>at(id).innerHTML;
assert.match(at("baseline").textContent,/47 → 36.*23.4%/);
assert.match(at("count").textContent,/4,480 对.*128 台/);
assert.match(html("cards"),/181 → 148/);
assert.match(html("actors"),/3,107/);
assert.match(html("actors"),/4,054/);
assert.match(at("diffcount").textContent,/^62 对差异/);
assert.equal(evalIn("details.length"),62);
const select=(id,v)=>{at(id).value=String(v);at(id).onchange()};
select("kind",1);
assert.match(html("cards"),/47 → 36/);
assert.match(at("count").textContent,/^640 对/);
select("task",2);
assert.match(html("cards"),/21 → 11/);
assert.match(at("count").textContent,/^128 对/);
select("family",2);
assert.match(at("count").textContent,/^32 对/);
at("reset").onclick();
select("kind",0);
assert.match(html("cards"),/2 → 2/);
assert.match(html("changes"),/一致/);
at("reset").onclick();
for(const id of ["kind","task","family","imu","lag"]){
  const i=["","kind","task","family","imu","lag"].indexOf(id);
  let total=0;
  for(const v of evalIn("uniq(rows,"+i+")")){
    select(id,v);
    total+=Number(at("count").textContent.split(" ")[0].replaceAll(",",""));
  }
  assert.equal(total,4480);
  at("reset").onclick();
}
console.log("Offline dashboard: all filters, totals, resets and drill-down counts verified.");
