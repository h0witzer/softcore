// The browser build of the solver in node: time a frame, and a pull on each soft part.
import fs from "fs";
const {instance}=await WebAssembly.instantiate(fs.readFileSync("target/wasm32-unknown-unknown/release/softcore_demo.wasm"),{});
const k=instance.exports;
for(const [name,i,v] of [["hose",0,[620,1,0,1]],["gripper",1,[9,0,.8,.8]],["wings",2,[2,3,35,0]]]){
 k.start(i,...v);for(let f=0;f<60;f++)k.frame();const t=performance.now();for(let f=0;f<300;f++)k.frame();const ms=(performance.now()-t)/300;
 let g=k.count(0)-1;while(g>0&&!k.grab(g))g-=7;const at=()=>[...new Float32Array(k.memory.buffer,k.data(0)+g*12,3)];const a=at();k.drag(a[0],a[1]-0.08,a[2]+0.05);for(let f=0;f<40;f++)k.frame();const b=at();k.release();for(let f=0;f<120;f++)k.frame();const all=new Float32Array(k.memory.buffer,k.data(0),k.count(0)*3);
 console.log(name,ms.toFixed(2),"ms a frame; pulled point moved",(Math.hypot(...a.map((x,j)=>x-b[j]))*1e3).toFixed(0),"mm; all finite after:",all.every(Number.isFinite));}
