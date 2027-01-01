// Smoke test all offline chart profiles without dependencies or networking.
const fs = require('fs'), vm=require('vm'),assert=require('assert');
const src=fs.readFileSync(__dirname+'/DYNAMICS.html','utf8').split('<script>')[1].split('</script>')[0];
const nodes={},node=id=>nodes[id]??={};
const context={document:{getElementById:node,querySelectorAll:()=>[]}};
node('tick').value=75;node('zoom').value=90;
node('force').value='-0.24';node('model').value='new';
vm.createContext(context);vm.runInContext(src,context);
assert(node('v0').innerHTML.includes('-8.41'));
node('tick').value=80;context.draw();
assert(node('v0').innerHTML.includes('-0.44')&&node('v5').innerHTML.includes('-75.'));
for(const model of ['new','stock'])for(const force of ['-0.24','0.24'])for(const zoom of [90,145]){
    Object.entries({model,force,zoom}).forEach(([id,v])=>node(id).value=v);
    node('field').checked=true;context.build();
    assert.strictEqual((node('grid').innerHTML.match(/polyline/g)||[]).length,48);
    assert(node('legend').innerHTML.includes('冻结候选'));
    assert(!/NaN|undefined|Infinity/.test(node('grid').innerHTML));
    for(let t=55;t<=zoom;t++){node('tick').value=t;context.draw();}
}
console.log('eight offline plot settings passed');
