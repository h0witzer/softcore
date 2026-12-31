// Works the board in Chrome on the real graphics card with a real mouse: board.mjs <out folder> <file of steps>. Each line of the file is a step:
//   sample 1 | wait 3 | shot name | click x y | double x y | drag x0 y0 x1 y1 | key Delete | tool batten | eval <what> ; places are mm on the board
// With "view" after drag they are pixels of the window.
import {spawn} from "child_process";import fs from "fs";
const [,,out,file]=process.argv,port=+(process.env.PORT||9402),wait=ms=>new Promise(r=>setTimeout(r,ms)),size=process.env.SIZE||"1600,1000";
const c=spawn("C:/Program Files/Google/Chrome/Application/chrome.exe",["--headless=new","--remote-debugging-port="+port,"--user-data-dir="+out+"/chrome-"+port,"--enable-gpu","--ignore-gpu-blocklist","--use-angle=d3d11","--window-size="+size,"--no-first-run","about:blank"],{stdio:"ignore"});
let t;for(let i=0;i<60&&!t;i++){await wait(250);try{t=(await(await fetch(`http://127.0.0.1:${port}/json`)).json()).find(x=>x.type==="page")}catch{}}
const ws=new WebSocket(t.webSocketDebuggerUrl);await new Promise(r=>ws.onopen=r);let id=0;const p={};let bad=0;
ws.onmessage=e=>{const m=JSON.parse(e.data);if(m.id)p[m.id]?.(m.result);if(m.method==="Runtime.exceptionThrown"){bad++;console.log("EXCEPTION",m.params.exceptionDetails.text,m.params.exceptionDetails.exception?.description?.slice(0,600))}if(m.method==="Runtime.consoleAPICalled")console.log(m.params.type,m.params.args.map(a=>a.value??a.description).join(" ").slice(0,600))};
const go=(method,params={})=>new Promise(r=>{p[++id]=r;ws.send(JSON.stringify({id,method,params}))}),ev=async x=>{const r=await go("Runtime.evaluate",{expression:x,returnByValue:true,awaitPromise:true});return r.exceptionDetails?"FAILED "+r.exceptionDetails.exception?.description:r.result?.value};
const mouse=(type,x,y,n=1)=>go("Input.dispatchMouseEvent",{type,x,y,button:"left",buttons:type==="mouseReleased"?0:1,clickCount:n}),hover=(x,y)=>go("Input.dispatchMouseEvent",{type:"mouseMoved",x,y,button:"none",buttons:0});
const place=async(x,y)=>ev(`(()=>{const r=svg.getBoundingClientRect(),q=px([${x},${y}]);return[r.left+q[0],r.top+q[1]]})()`);
await go("Runtime.enable");await go("Page.enable");await go("Page.navigate",{url:"file:///"+(process.env.PAGE||process.cwd()+"/target/softcore-demo.html")});for(let i=0;i<80;i++){await wait(150);if(await ev("tick>0"))break}
if(!await ev("tick>0")){console.log("THE PAGE DID NOT START:",await ev(`$("about").textContent`));ws.close();c.kill();process.exit(1)}
for(const line of fs.readFileSync(file,"utf8").split("\n").map(l=>l.trim()).filter(l=>l&&!l.startsWith("//"))){
 const [what,...a]=line.split(" "),rest=line.slice(what.length+1);
 if(what==="wait")await wait(a[0]*1000);if(what==="sample"){await ev(`take(sample(${a[0]}))`);await wait(250)}
 if(what==="shot"){fs.writeFileSync(`${out}/${a[0]}.png`,Buffer.from((await go("Page.captureScreenshot",{format:"png"})).data,"base64"));console.log(a[0]+":",await ev(`[...document.querySelectorAll('dl > *')].map(e=>e.textContent).join(' ')+' | '+$('fields').textContent.slice(0,80)+' | '+$('tip').textContent.slice(0,90)`))}
 if(what==="tool")await ev(`choose("${a[0]}")`);if(what==="eval")console.log(rest.slice(0,60),"->",await ev(rest));
 if(what==="key"){for(const type of ["keyDown","keyUp"])await go("Input.dispatchKeyEvent",{type,key:a[0],code:a[0],windowsVirtualKeyCode:{Delete:46,Escape:27,Enter:13,z:90}[a[0]]||0,modifiers:a[1]==="ctrl"?2:0});await wait(80)}
 if(what==="click"||what==="double"){const q=await place(a[0],a[1]);await hover(...q);for(let n=1;n<=(what==="double"?2:1);n++){await mouse("mousePressed",...q,n);await mouse("mouseReleased",...q,n)}await wait(80)}
 if(what==="drag"){const u=a[4]==="view"?[+a[0],+a[1]]:await place(a[0],a[1]),v=a[4]==="view"?[+a[2],+a[3]]:await place(a[2],a[3]);await hover(...u);await mouse("mousePressed",...u);for(let i=1;i<=12;i++){await mouse("mouseMoved",u[0]+(v[0]-u[0])*i/12,u[1]+(v[1]-u[1])*i/12);await wait(16)}if(a[5]==="hold")await wait(500);await mouse("mouseReleased",...v);await wait(80)}
}
console.log("page errors:",bad);ws.close();c.kill();process.exit(0);
