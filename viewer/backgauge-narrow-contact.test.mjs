import {unprotect} from './protected-json.mjs';
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {planBackgauge} from './backgauge.mjs';
import {buildFingerBodies} from './finger-geometry.mjs';
import {meshBounds} from './tool-geometry.mjs';

const catalog=unprotect(readFileSync(new URL('./fingers.json.bct',import.meta.url)));
function box(x0,x1,y0,y1,z0,z1){
  const p=[];for(const x of[x0,x1])for(const y of[y0,y1])for(const z of[z0,z1])p.push(x,y,z);
  return{id:'panel:0',kind:'panel',positions:Float64Array.from(p),
    triangles:[0,1,3,0,3,2,4,6,7,4,7,5,0,4,5,0,5,1,2,3,7,2,7,6,0,2,6,0,6,4,1,5,7,1,7,3]};
}
function clip(poly,a,b,g){const o=[];for(let i=0;i<poly.length;i++){const p=poly[i],q=poly[(i+1)%poly.length],dp=(p[a]-b)*(g?1:-1),dq=(q[a]-b)*(g?1:-1);
  if(dp>=0)o.push(p);if((dp>=0)!==(dq>=0)){const s=dp/(dp-dq);o.push(p.map((v,j)=>v+s*(q[j]-v)));}}return o;}
// Real X gap: finger collision mesh clipped to the part's Y/Z band vs part rear face.
function realGap(finger,pb){
  let m=Infinity;const p=finger.positions,t=finger.triangles;
  for(let i=0;i<t.length;i+=3){let poly=[0,1,2].map(k=>[p[3*t[i+k]],p[3*t[i+k]+1],p[3*t[i+k]+2]]);
    for(const [ax,lo,hi]of[[1,pb.min[1],pb.max[1]],[2,pb.min[2],pb.max[2]]]){poly=clip(poly,ax,lo,true);poly=clip(poly,ax,hi,false);}
    for(const q of poly)m=Math.min(m,q[0]);}
  return m-pb.max[0];
}

for(const definition of catalog.definitions)for(const width of [10,50])
  test(`${definition.id}: ${width} mm sheet real finger gap is 0.30 mm`,()=>{
    const part=box(-100,100,-width/2,width/2,-1,1);
    const plan=planBackgauge({scene:{bodies:[part],placement:{neutralHeight:0}},definition});
    assert.equal(plan.status,'SAMPLE_CLEAR');assert.ok(plan.contactCount>=1);
    const pb=meshBounds(part.positions);
    const gaps=buildFingerBodies({definition,...plan.contact,stationY:plan.stationY}).map(f=>realGap(f,pb));
    assert.ok(Math.abs(Math.min(...gaps)-.3)<.02,`real gap ${gaps}`);
    for(const c of plan.contacts.filter(c=>c.used))assert.ok(Math.abs(c.nominalGapMm-.3)<.02);
  });
