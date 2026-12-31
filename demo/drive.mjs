// Opens the page in Chrome, pulls a soft part with the mouse, turns "down", and takes pictures.
import {spawn} from "child_process";import fs from "fs";
const out=process.env.OUT||process.cwd()+"/target",port=9377;
const c=spawn("C:/Program Files/Google/Chrome/Application/chrome.exe",["--headless=new","--remote-debugging-port="+port,"--user-data-dir="+out+"/chrome-drive","--use-angle=swiftshader","--enable-unsafe-swiftshader","--window-size=1280,760","about:blank"],{stdio:"ignore"});
const wait=ms=>new Promise(r=>setTimeout(r,ms));let t;for(let i=0;i<40&&!t;i++){await wait(250);try{t=(await(await fetch(`http://127.0.0.1:${port}/json`)).json()).find(x=>x.type==="page")}catch{}}
const ws=new WebSocket(t.webSocketDebuggerUrl);await new Promise(r=>ws.onopen=r);let id=0;const p={},errs=[];ws.onmessage=e=>{const m=JSON.parse(e.data);if(m.id)p[m.id]?.(m.result);if(m.method==="Runtime.exceptionThrown")errs.push(m.params.exceptionDetails.exception?.description||m.params.exceptionDetails.text)};
const go=(method,params={})=>new Promise(r=>{p[++id]=r;ws.send(JSON.stringify({id,method,params}))}),ev=async x=>(await go("Runtime.evaluate",{expression:x,returnByValue:true})).result?.value;
const shot=async n=>fs.writeFileSync(`${out}/${n}.png`,Buffer.from((await go("Page.captureScreenshot",{format:"png"})).data,"base64"));
const mouse=(type,x,y)=>go("Input.dispatchMouseEvent",{type,x,y,button:"left",buttons:type==="mouseReleased"?0:1,clickCount:1});
await go("Runtime.enable");await go("Page.enable");const url="file:///"+process.cwd()+"/target/softcore-demo.html";
const open=async h=>{await go("Page.navigate",{url:"about:blank"});await go("Page.navigate",{url:url+h});await wait(1500)};
await open("#0,4.2,760,1,0,0");await ev("paused=false");
// where the hose's middle is on the screen
const spot=await ev("(()=>{const M=camera().M,q=new Float32Array(mem.buffer,k.data(0),k.count(0)*3),i=(k.count(0)-3400)*3,w=M[3]*q[i]+M[7]*q[i+1]+M[11]*q[i+2]+M[15];return[((M[0]*q[i]+M[4]*q[i+1]+M[8]*q[i+2]+M[12])/w+1)/2*innerWidth,(1-(M[1]*q[i]+M[5]*q[i+1]+M[9]*q[i+2]+M[13])/w)/2*innerHeight]})()");
await mouse("mousePressed",...spot);console.log("mouse on the hose at",spot.map(Math.round),"holds it:",await ev("!!(held&&held.pull)"));
for(let i=1;i<=12;i++){await mouse("mouseMoved",spot[0]+i*14,spot[1]+i*9);await wait(40)}await wait(700);
const end=await ev("(()=>{const h=pick("+(spot[0]+168)+","+(spot[1]+108)+");return h?h.at.map(v=>+v.toFixed(3)):null})()");console.log("hose under the pointer after the pull:",end);await shot("d_pull");
await mouse("mouseReleased",spot[0]+168,spot[1]+108);await wait(2500);
console.log("2.5 s after letting go: hose length off by",(await ev("k.stat(1)")).toFixed(2),"%, tightest bend R"+(await ev("k.stat(0)")).toFixed(0));await shot("d_after");
await ev("document.getElementById('down').click();view.eye[1]=1.45;0");await wait(1800);await shot("d_down");
// the rough handling of the bench, then a look at what it left
await open("#0,2");await ev(`(()=>{for(let f=120;f<1100;f++){const t=f/60;if(f%90===0&&f<1000){const n=k.count(0);let v=n-1-(f*37)%3000;k.grab(v)}if(f===1000)k.release();if(f<1000)k.drag(.35*Math.sin(t*5),.35*Math.cos(t*7),.25+.3*Math.sin(t*3));k.frame()}return 0})()`);await ev("view.eye=[-0.95,0.9,1.4];0");await wait(500);console.log("after rough handling: length off by",(await ev("k.stat(1)")).toFixed(1),"%");await shot("d_rough");
for(const [h,n] of [["#0","Hose"],["#1","Gripper"],["#2","Wings"]]){await open(h);await wait(2500);console.log(n,"in the page:",(await ev("cost")).toFixed(1),"ms a frame")}
console.log("page errors:",errs.length?errs:"none");ws.close();c.kill();process.exit(0);
