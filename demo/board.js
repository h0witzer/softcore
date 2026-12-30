// The board: a flat piece of canvas drawn beside its flight. Lengths in mm, angles in degrees; x to the right, y forward, about the
// middle that everything turns or flaps about. The solver reads the same list of numbers (demo/src/design.rs).
const SAMPLES=["Flapping wings","Aerial screw","Windmill","Jellyfish","Sail","Feathered wings","Blank sheet"],WOODS=["Ash","Spruce","Bamboo","Balsa"],WOODTINT=["#b98a54","#d9b98a","#cdb260","#e6d5b4"],TINT=["#a8323a","#e8e6df","#64748a","#dccba6"];
const MOTIONS=["Held still","Flaps","A motor turns it","The wind turns it"],TROUBLE=["","There is no piece of canvas yet.","The outline crosses itself.","The copies lie over each other.","It is larger than two metres from its middle."];
const board={d:null,tool:"move",sel:null,drag:null,pend:null,line:null,at:[0,0],scale:1,mid:[0,0],past:[],next:[],wide:0,open:true,soon:0,said:""};
const svg=$("draw"),hyp=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]),mix2=(a,b,t)=>[a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t],esc=s=>String(s).replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"})[c]);
const KEYS=["copies","motion","fabric","rate","stroke","wind","tilt","slack","rise"];
const pack=d=>[...KEYS.map(q=>d[q]),d.corners.length,d.strips.length,d.holds.length,...d.corners.flat(),...d.strips.flatMap(s=>[...s.a,...s.b,s.w,s.t,s.wood]),...d.holds.flatMap(h=>[h.x,h.y,h.r])];
function unpack(v,name){const d={name},[nc,ns,nh]=[v[9],v[10],v[11]];KEYS.forEach((q,i)=>d[q]=+v[i].toFixed(3));let p=12;const take=n=>[...v.slice(p,p+=n)].map(x=>+x.toFixed(2));
 d.corners=[...Array(nc)].map(()=>take(3));d.strips=[...Array(ns)].map(()=>{const q=take(7);return{a:[q[0],q[1]],b:[q[2],q[3]],w:q[4],t:q[5],wood:q[6]}});d.holds=[...Array(nh)].map(()=>{const q=take(3);return{x:q[0],y:q[1],r:q[2]}});return d}
const sample=i=>{const n=k.sample(i);return unpack(new Float32Array(mem.buffer,k.drawing(),n),SAMPLES[i])};
const send=()=>{const v=pack(board.d),at=k.board(v.length);new Float32Array(mem.buffer,at,v.length).set(v);return k.trouble()};       // asking for room can move the memory
const number=x=>typeof x==="number"&&isFinite(x);
function sound(d){// what a file or the browser kept, if it is a design
 try{return KEYS.every(q=>number(d[q]))&&d.corners.every(c=>c.length===3&&c.every(number))&&d.strips.every(s=>[...s.a,...s.b,s.w,s.t,s.wood].every(number)&&s.a.length===2&&s.b.length===2)&&d.holds.every(h=>[h.x,h.y,h.r].every(number))?{name:String(d.name||"My design").slice(0,60),...Object.fromEntries(KEYS.map(q=>[q,d[q]])),corners:d.corners,strips:d.strips,holds:d.holds}:null}catch{return null}}
const keep=()=>{try{localStorage.setItem("softcore-canvas",JSON.stringify(board.d))}catch{}},kept=()=>{try{return sound(JSON.parse(localStorage.getItem("softcore-canvas")))}catch{return null}};
const copies=()=>board.d.copies===0?2:Math.max(1,board.d.copies),copyOf=(i,[x,y])=>{if(!i)return[x,y];if(board.d.copies===0)return[-x,y];const a=i*2*Math.PI/board.d.copies,c=Math.cos(a),s=Math.sin(a);return[x*c-y*s,x*s+y*c]};

// ---- the edges: straight, or an arc as deep as its bow
function arc(a,b,bow){const l=hyp(a,b);if(Math.abs(bow)<.5||l<.1)return[a];const half=2*Math.atan(2*bow/l),n=24,o=[a],s=[-(b[1]-a[1])/l,(b[0]-a[0])/l];for(let i=1;i<n;i++){const t=half*(2*i/n-1),c=mix2(a,b,.5+.5*Math.sin(t)/Math.sin(half)),u=.5*l*(Math.cos(t)-Math.cos(half))/Math.sin(half);o.push([c[0]+s[0]*u,c[1]+s[1]*u])}return o}
const edge=i=>{const c=board.d.corners,a=c[i],b=c[(i+1)%c.length];return{a,b,bow:a[2],mid:(()=>{const l=hyp(a,b)||1,m=mix2(a,b,.5);return[m[0]-(b[1]-a[1])/l*a[2],m[1]+(b[0]-a[0])/l*a[2]]})()}};
const outline=()=>board.d.corners.flatMap((_,i)=>{const e=edge(i);return arc(e.a,e.b,e.bow)});
const inside=(p,r)=>r.reduce((s,a,i)=>{const b=r[(i+1)%r.length];return(a[1]>p[1])!==(b[1]>p[1])&&p[0]<a[0]+(p[1]-a[1])/(b[1]-a[1])*(b[0]-a[0])?!s:s},false),on=(p,r,far)=>inside(p,r)||r.some((a,i)=>hyp(onto(p,a,r[(i+1)%r.length]),p)<far);
const areaOf=r=>Math.abs(r.reduce((s,p,i)=>{const q=r[(i+1)%r.length];return s+p[0]*q[1]-p[1]*q[0]},0)/2);
const onto=(p,a,b)=>{const d=[b[0]-a[0],b[1]-a[1]],t=Math.max(0,Math.min(1,((p[0]-a[0])*d[0]+(p[1]-a[1])*d[1])/(d[0]*d[0]+d[1]*d[1]||1)));return mix2(a,b,t)};

// ---- where things are on the screen
const px=p=>[board.w/2+(p[0]-board.mid[0])*board.scale,board.h/2-(p[1]-board.mid[1])*board.scale],mm=(x,y)=>[(x-board.w/2)/board.scale+board.mid[0],-(y-board.h/2)/board.scale+board.mid[1]];
function fit(){const all=[...Array(copies()).keys()].flatMap(i=>[...outline(),...board.d.strips.flatMap(s=>[s.a,s.b]),...board.d.holds.flatMap(h=>[[h.x-h.r,h.y-h.r],[h.x+h.r,h.y+h.r]]),[0,0]].map(p=>copyOf(i,p))),lo=[0,1].map(j=>Math.min(...all.map(p=>p[j]))),hi=[0,1].map(j=>Math.max(...all.map(p=>p[j])));
 board.mid=[(lo[0]+hi[0])/2,(lo[1]+hi[1])/2];board.scale=Math.min((board.w-64)/Math.max(hi[0]-lo[0],60),(board.h-96)/Math.max(hi[1]-lo[1],60))}
function hit(p){// what the pointer is on, the smallest things first
 const d=board.d,near=(q,r)=>hyp(px(q),p)<r;for(let i=d.strips.length;i--;)for(const e of ["a","b"])if(near(d.strips[i][e],9))return{kind:"strip",i,e};
 for(let i=0;i<d.holds.length;i++){const h=d.holds[i];if(near([h.x+h.r,h.y],8))return{kind:"hold",i,e:"r"}}
 for(let i=0;i<d.corners.length;i++)if(near(d.corners[i],9))return{kind:"corner",i};
 for(let i=0;i<d.holds.length;i++){const h=d.holds[i];if(near([h.x,h.y],Math.min(9,Math.max(6,h.r*board.scale))))return{kind:"hold",i}}
 for(let i=0;i<d.corners.length;i++)if(near(edge(i).mid,9))return{kind:"edge",i,e:"bow"};
 const q=mm(...p);let best=null,n=8;d.strips.forEach((s,i)=>{const l=hyp(px(onto(q,s.a,s.b)),p);if(l<Math.max(n,s.w/2*board.scale)){n=Math.min(n,l);best={kind:"strip",i}}});if(best)return best;
 for(let i=0;i<d.corners.length;i++){const e=edge(i),r=[...arc(e.a,e.b,e.bow),e.b];for(let j=0;j+1<r.length;j++)if(hyp(px(onto(q,r[j],r[j+1])),p)<7)return{kind:"edge",i}}
 for(let i=0;i<d.holds.length;i++){const h=d.holds[i];if(near([h.x,h.y],h.r*board.scale))return{kind:"hold",i}}return null}
// A point goes to what is there already, or to whole 5 mm; with Alt held it stays where it is put.
function snap(p,e,not){const q=mm(...p),d=board.d;if(e?.altKey)return q.map(Math.round);
 const spots=[[0,0],...d.corners.filter((_,i)=>!(not?.kind==="corner"&&not.i===i)).map(c=>[c[0],c[1]]),...d.strips.flatMap((s,i)=>["a","b"].filter(z=>!(not?.kind==="strip"&&not.i===i&&(!not.e||not.e===z))).map(z=>s[z])),...d.holds.filter((_,i)=>!(not?.kind==="hold"&&not.i===i)).map(h=>[h.x,h.y])];
 let best=null,n=10;for(const s of spots){const l=hyp(px(s),p);if(l<n){n=l;best=s}}if(best)return[...best];return q.map(v=>Math.round(v/5)*5)}

// ---- the picture
function paint(){const d=board.d;if(!d||svg.hidden)return;const P=p=>px(p).map(v=>v.toFixed(1)).join(" "),path=(r,i=0)=>"M"+r.map(p=>P(copyOf(i,p))).join("L")+"Z",ring=outline(),o=[],s=board.scale,sel=board.sel,is=(kind,i)=>sel&&sel.kind===kind&&sel.i===i;
 const step=[1,2,5,10,20,50,100,200,500].find(v=>v*s>=9)||1000,a=mm(0,board.h),b=mm(board.w,0);for(const [st,c] of [[step,"fine"],[step*5,"bold"]]){let g="";for(let x=Math.ceil(a[0]/st)*st;x<=b[0];x+=st)g+=`M${px([x,0])[0].toFixed(1)} 0V${board.h}`;for(let y=Math.ceil(a[1]/st)*st;y<=b[1];y+=st)g+=`M0 ${px([0,y])[1].toFixed(1)}H${board.w}`;o.push(`<path class="${c}" d="${g}"/>`)}
 const strip=(q,i,ghost)=>{const [u,v]=[px(copyOf(i,q.a)),px(copyOf(i,q.b))];return`<line x1="${u[0]}" y1="${u[1]}" x2="${v[0]}" y2="${v[1]}" stroke="${ghost?"#cbb794":WOODTINT[q.wood]}" stroke-width="${Math.max(ghost?2:3.5,q.w*s).toFixed(1)}"/>`};
 for(let i=1;i<copies();i++){o.push(`<g class="ghost"><path d="${path(ring,i)}"/>`,...d.strips.map(q=>strip(q,i,1)),"</g>")}
 // what it turns or flaps about
 const O=px([0,0]);if(d.motion===1)o.push(`<line class="axis" x1="${O[0]}" x2="${O[0]}" y1="0" y2="${board.h}"/>`);o.push(`<path class="axis" d="M${O[0]-9} ${O[1]}h18M${O[0]} ${O[1]-9}v18"/>`);if(d.motion>1)o.push(`<circle class="axis" cx="${O[0]}" cy="${O[1]}" r="13"/>`);
 if(board.line){o.push(`<g class="dim">`)}
 if(ring.length)o.push(`<path class="piece${board.said?" wrong":""}" d="${path(ring)}" fill="${TINT[d.fabric]}"/>`);
 d.corners.forEach((c,i)=>{const e=edge(i);if(is("edge",i))o.push(`<path class="chosen" d="M${[...arc(e.a,e.b,e.bow),e.b].map(P).join("L")}"/>`)});
 d.holds.forEach((h,i)=>{const c=px([h.x,h.y]);o.push(`<circle class="hold${is("hold",i)?" on":""}" cx="${c[0]}" cy="${c[1]}" r="${Math.max(4,h.r*s)}"/>`)});
 d.strips.forEach((q,i)=>{const[u,v]=[px(q.a),px(q.b)];if(is("strip",i))o.push(`<line class="halo" x1="${u[0]}" y1="${u[1]}" x2="${v[0]}" y2="${v[1]}" stroke-width="${Math.max(3.5,q.w*s)+5}"/>`);o.push(strip(q,0))});
 if(board.tool==="move"){d.corners.forEach((c,i)=>{const e=edge(i),m=px(e.mid),q=px(c);if(hyp(px(e.a),px(e.b))>34)o.push(`<circle class="bow${is("edge",i)?" on":""}" cx="${m[0]}" cy="${m[1]}" r="3.6"/>`);o.push(`<rect class="corner${is("corner",i)?" on":""}" x="${q[0]-4}" y="${q[1]-4}" width="8" height="8"/>`)});
  d.strips.forEach((q,i)=>["a","b"].forEach(z=>{const c=px(q[z]);o.push(`<circle class="end${is("strip",i)?" on":""}" cx="${c[0]}" cy="${c[1]}" r="${is("strip",i)?4.5:3}"/>`)}));d.holds.forEach((h,i)=>{if(is("hold",i)){const c=px([h.x+h.r,h.y]);o.push(`<circle class="end on" cx="${c[0]}" cy="${c[1]}" r="4.5"/>`)}})}
 if(board.line){o.push("</g>");const l=board.line,c=px(board.at),q=l.map(px);o.push(`<path class="new" d="M${[...q,c].map(p=>p.join(" ")).join("L")}"/>`,...q.map((p,i)=>`<rect class="corner on" x="${p[0]-(i?3.5:5)}" y="${p[1]-(i?3.5:5)}" width="${i?7:10}" height="${i?7:10}"/>`));if(l.length)o.push(span(l[l.length-1],board.at))}
 if(board.pend){const[u,v]=[px(board.pend.a),px(board.pend.b)],w=lastStrip();o.push(`<line x1="${u[0]}" y1="${u[1]}" x2="${v[0]}" y2="${v[1]}" stroke="${WOODTINT[w.wood]}" stroke-width="${Math.max(3.5,w.w*s)}"/>`,span(board.pend.a,board.pend.b))}
 if(board.drag?.go&&sel){const q=sel.kind==="strip"?d.strips[sel.i]:null,c=d.corners,n=c.length;if(q)o.push(span(q.a,q.b));if(sel.kind==="corner")o.push(span(c[(sel.i+n-1)%n],c[sel.i]),span(c[sel.i],c[(sel.i+1)%n]));if(sel.kind==="edge"&&sel.e){const e=edge(sel.i),m=px(e.mid);o.push(tag(m[0]+10,m[1]-10,`bow ${Math.abs(Math.round(e.bow))} mm`))}if(sel.kind==="hold"&&sel.e){const h=d.holds[sel.i],m=px([h.x+h.r,h.y]);o.push(tag(m[0]+10,m[1]-10,`radius ${Math.round(h.r)} mm`))}}
 const bar=[10,20,50,100,200,500].find(v=>v*s>56)||1000;o.push(`<path class="bar" d="M16 ${board.h-16}v5h${(bar*s).toFixed(1)}v-5"/><text class="note" x="${16+bar*s/2}" y="${board.h-18}" text-anchor="middle">${bar} mm</text>`);
 const top=d.tilt>45?"top":"front";o.push(`<text class="note" x="12" y="20">${top} ↑${d.wind>0?d.tilt<=45?"   wind ↓":"   wind from behind the sheet":""}</text>`);
 svg.innerHTML=o.join("");svg.style.cursor=board.tool==="move"?(board.drag?"grabbing":"default"):"crosshair"}
const tag=(x,y,t)=>`<text class="size" x="${x}" y="${y}">${t}</text>`,span=(a,b)=>{const p=px(mix2(a,b,.5));return tag(p[0]+9,p[1]-9,Math.round(hyp(a,b))+" mm")},lastStrip=()=>{const s=board.d.strips,q=board.sel?.kind==="strip"?s[board.sel.i]:s[s.length-1];return q?{w:q.w,t:q.t,wood:q.wood}:{w:5,t:2,wood:0}};

// ---- changes: each is kept, can be undone and flies at once
const now_=()=>JSON.stringify(board.d);
function changed(was,refit){if(was===now_())return;board.past.push(was);if(board.past.length>200)board.past.shift();board.next=[];settle(refit)}
function settle(refit){keep();board.said=TROUBLE[send()];if(refit||!inView())fit();clearTimeout(board.soon);if(!board.said)board.soon=setTimeout(()=>{if(now===CANVAS&&!send())start(CANVAS)},60);show()}
const inView=()=>[...outline(),...board.d.strips.flatMap(s=>[s.a,s.b]),...board.d.holds.map(h=>[h.x,h.y])].every(p=>{const q=px(p);return q[0]>-4&&q[1]>-4&&q[0]<board.w+4&&q[1]<board.h+4});
function show(){paint();fields();$("undo").disabled=!board.past.length;$("redo").disabled=!board.next.length;document.querySelectorAll("#tools button").forEach(b=>b.setAttribute("aria-pressed",b.dataset.tool===board.tool));if(document.activeElement!==$("title"))$("title").value=board.d.name;
 $("tip").textContent=board.said?board.said+" The last good one goes on flying.":{move:"Drag corners, battens and clamps. Drag a round dot to bow an edge. Double-click an edge for a new corner.",canvas:board.line?.length?"Click the next corner. Click the first one again to close the piece.":"Click the corners of your piece of canvas, one after the other.",batten:"Drag from one end of the batten to the other.",clamp:"Click where the hub or a clamp holds the canvas and the battens."}[board.tool];$("tip").classList.toggle("bad",!!board.said)}
function step_(from,to){if(!from.length)return;to.push(now_());board.d=JSON.parse(from.pop());board.sel=board.line=board.pend=null;settle();panel()}
function choose(tool){board.tool=tool;board.sel=board.pend=null;board.line=tool==="canvas"?[]:null;if(board.line){fit();board.scale*=.6}show()}
function remove(){const s=board.sel,d=board.d;if(!s)return;const was=now_();if(s.kind==="strip")d.strips.splice(s.i,1);if(s.kind==="hold")d.holds.splice(s.i,1);if(s.kind==="corner"&&d.corners.length>3){d.corners[(s.i+d.corners.length-1)%d.corners.length][2]=0;d.corners.splice(s.i,1)}if(s.kind==="edge")d.corners[s.i][2]=0;board.sel=null;changed(was);show()}
function split(i,at){const was=now_(),e=edge(i);board.d.corners[i][2]=0;board.d.corners.splice(i+1,0,[...at,0]);board.sel={kind:"corner",i:i+1};changed(was)}
function fields(){const f=$("fields"),s=board.sel,d=board.d,row=(name,get,set,o={})=>{const l=document.createElement("label");l.innerHTML=`<span>${name}</span>`;let q;if(o.pick){q=document.createElement("select");q.innerHTML=o.pick.map((t,i)=>`<option value="${i}">${t}</option>`).join("");q.value=get()}else{q=document.createElement("input");q.type="number";q.step=o.step||1;if(o.min!==undefined)q.min=o.min;q.value=+(+get()).toFixed(1)}
  q.onchange=()=>{const was=now_(),v=+q.value;if(!isFinite(v))return;set(o.min!==undefined?Math.max(o.min,v):v);changed(was)};l.append(q);return l},but=(t,go)=>{const b=document.createElement("button");b.textContent=t;b.onclick=go;return b};
 const say=t=>{const p=document.createElement("p");p.textContent=t;return p};
 if(!s||(s.kind==="strip"&&!d.strips[s.i])||(s.kind==="hold"&&!d.holds[s.i])||(s.kind==="corner"&&!d.corners[s.i])){const r=outline(),n=copies();f.replaceChildren(say(r.length?`${n>1?n+" pieces of ":""}${(areaOf(r)/100).toFixed(0)} cm² canvas, ${d.strips.length} batten${d.strips.length===1?"":"s"}${n>1?" on each":""}`+(d.holds.length?"":". Nothing holds it, so it falls."):"No canvas yet"));return}
 if(s.kind==="corner"){const c=d.corners[s.i];f.replaceChildren(row("Right",()=>c[0],v=>c[0]=v),row("Forward",()=>c[1],v=>c[1]=v),but("Remove",remove))}
 if(s.kind==="edge"){const c=d.corners[s.i],e=edge(s.i);f.replaceChildren(row("Bow",()=>c[2],v=>c[2]=v),say(`${Math.round(hyp(e.a,e.b))} mm from corner to corner`),but("New corner",()=>split(s.i,e.mid.map(Math.round))))}
 if(s.kind==="strip"){const q=d.strips[s.i];f.replaceChildren(row("Long",()=>hyp(q.a,q.b),v=>{const l=hyp(q.a,q.b)||1;q.b=mix2(q.a,q.b,v/l).map(x=>+x.toFixed(1))},{min:5}),row("Wide",()=>q.w,v=>q.w=v,{min:1,step:.5}),row("Thick",()=>q.t,v=>q.t=v,{min:.3,step:.1}),row("Wood",()=>q.wood,v=>q.wood=v,{pick:WOODS}),but("Remove",remove))}
 if(s.kind==="hold"){const h=d.holds[s.i];f.replaceChildren(row("Right",()=>h.x,v=>h.x=v),row("Forward",()=>h.y,v=>h.y=v),row("Radius",()=>h.r,v=>h.r=v,{min:2}),but("Remove",remove))}}

// ---- the pointer
const spot=e=>{const r=svg.getBoundingClientRect();return[e.clientX-r.left,e.clientY-r.top]};
function finish(){const p=board.pend,was=now_();board.pend=null;if(hyp(p.a,p.b)>=5){const w=lastStrip();board.d.strips.push({a:p.a,b:p.b,...w});board.sel={kind:"strip",i:board.d.strips.length-1};changed(was)}show()}
function close(){const l=board.line;if(l.length>2){const was=now_();board.d.corners=l.map(p=>[p[0],p[1],0]);
 // what the new piece does not reach stays behind with the old one
 const r=outline();board.d.strips=board.d.strips.filter(s=>[0,.25,.5,.75,1].some(t=>on(mix2(s.a,s.b,t),r,s.w)));board.d.holds=board.d.holds.filter(h=>on([h.x,h.y],r,h.r)||board.d.strips.some(s=>hyp(onto([h.x,h.y],s.a,s.b),[h.x,h.y])<h.r));board.tool="move";board.line=null;changed(was,true)}else board.line=[];show()}
svg.onpointerdown=e=>{if(e.button)return;svg.setPointerCapture(e.pointerId);const p=spot(e);board.at=snap(p,e);
 if(board.tool==="canvas"){const l=board.line;if(l.length>2&&hyp(px(l[0]),p)<12)return close();if(!l.length||hyp(l[l.length-1],board.at)>1)l.push(board.at);else if(l.length>2)return close();return show()}
 if(board.tool==="batten"){if(board.pend){board.pend.b=board.at;return finish()}board.pend={a:board.at,b:board.at,from:p};return paint()}
 if(board.tool==="clamp"){const was=now_();board.d.holds.push({x:board.at[0],y:board.at[1],r:15});board.sel={kind:"hold",i:board.d.holds.length-1};board.tool="move";changed(was);return show()}
 // the picture is drawn anew between two clicks, so the browser does not see that they are a double one
 const l=board.last;board.last={p,t:e.timeStamp};if(l&&e.timeStamp-l.t<400&&hyp(p,l.p)<5){board.last=null;return twice(p)}
 board.sel=hit(p);board.drag={from:p,was:now_(),d:JSON.parse(now_()),mid:[...board.mid],go:false};show()};
svg.onpointermove=e=>{const p=spot(e);board.at=snap(p,e);if(board.pend){board.pend.b=board.at;if(e.shiftKey){const a=board.pend.a,b=board.at;board.pend.b=Math.abs(b[0]-a[0])>Math.abs(b[1]-a[1])?[b[0],a[1]]:[a[0],b[1]]}return paint()}if(board.line)return paint();const g=board.drag;if(!g){if(board.tool==="move")svg.style.cursor=hit(p)?"grab":"default";return}
 if(!g.go&&hyp(p,g.from)<3)return;g.go=true;const s=board.sel,d=board.d,by=[(p[0]-g.from[0])/board.scale,-(p[1]-g.from[1])/board.scale],round=e.altKey?1:5,move=q=>[q[0]+Math.round(by[0]/round)*round,q[1]+Math.round(by[1]/round)*round];
 if(!s){board.mid=[g.mid[0]-by[0],g.mid[1]-by[1]];return paint()}
 const to=snap(p,e,s);if(s.kind==="corner"){const c=d.corners[s.i];c[0]=to[0];c[1]=to[1]}
 if(s.kind==="strip"){const q=d.strips[s.i],w=g.d.strips[s.i];if(s.e)q[s.e]=to;else{q.a=move(w.a);q.b=move(w.b)}}
 if(s.kind==="hold"){const h=d.holds[s.i],w=g.d.holds[s.i];if(s.e)h.r=Math.max(2,Math.round(hyp(mm(...p),[h.x,h.y])));else[h.x,h.y]=hyp([w.x,w.y],mm(...g.from))<12/board.scale?to:move([w.x,w.y])}
 if(s.kind==="edge"){const n=d.corners.length,[a,b]=[d.corners[s.i],d.corners[(s.i+1)%n]];if(s.e){const l=hyp(a,b)||1,q=mm(...p),v=(-(b[1]-a[1])*(q[0]-a[0])+(b[0]-a[0])*(q[1]-a[1]))/l;a[2]=Math.abs(v)*board.scale<5?0:Math.round(Math.max(-l*.9,Math.min(l*.9,v)))}else{const[u,v]=[g.d.corners[s.i],g.d.corners[(s.i+1)%n]];[a[0],a[1]]=move(u);[b[0],b[1]]=move(v)}}
 paint()};
svg.onpointerup=e=>{if(board.pend&&hyp(board.pend.from,spot(e))>10)return finish();const g=board.drag;board.drag=null;if(g?.go&&board.sel)changed(g.was);if(board.tool==="move")show()};
svg.onpointercancel=()=>{if(board.drag?.go)board.d=board.drag.d;board.drag=board.pend=null;show()};
function twice(p){const h=hit(p);if(h?.kind==="edge"){const c=edge(h.i),q=mm(...p),r=[...arc(c.a,c.b,c.bow),c.b];let best=null,n=1e9;for(let j=0;j+1<r.length;j++){const o=onto(q,r[j],r[j+1]),l=hyp(o,q);if(l<n){n=l;best=o}}split(h.i,best.map(Math.round));show()}}
svg.addEventListener("wheel",e=>{e.preventDefault();const p=spot(e),was=mm(...p);board.scale=Math.max(.05,Math.min(20,board.scale*Math.exp(-e.deltaY*.001)));const is=mm(...p);board.mid=[board.mid[0]+was[0]-is[0],board.mid[1]+was[1]-is[1]];paint()},{passive:false});
addEventListener("keydown",e=>{if(now!==CANVAS||/INPUT|SELECT/.test(e.target.tagName))return;const c=e.ctrlKey||e.metaKey,z=e.key.toLowerCase();if(c&&z==="z"){e.preventDefault();e.shiftKey?step_(board.next,board.past):step_(board.past,board.next)}else if(c&&z==="y"){e.preventDefault();step_(board.next,board.past)}else if(z==="delete"||z==="backspace")remove();else if(z==="escape")choose("move");else if(z==="enter"&&board.line)close()});

// ---- its own part of the panel, and the buttons
function take(d,refit=true){points=Math.min(FINEST,points*1.3);board.d=d;board.past=[];board.next=[];board.sel=board.pend=board.line=null;board.tool="move";board.fresh=true;settle(refit);panel()}
function boardPanel(){const d=board.d,out=[],add=(name,key,o)=>{const l=document.createElement("label");if(o.pick){l.className="pick";l.innerHTML=`<span>${name}</span><select>${o.pick.map(([v,t])=>`<option value="${v}">${t}</option>`).join("")}</select>`;const q=l.lastChild;q.value=d[key];q.onchange=()=>{const was=now_();d[key]=+q.value;changed(was,key==="copies");panel()}}
  else{const t=v=>o.say?o.say(+v):(+v).toFixed(o.step<1?1:0)+o.unit;l.innerHTML=`<span>${name}<b></b></span><input type="range" min="${o.min}" max="${o.max}" step="${o.step}">`;const r=l.lastChild,b=l.querySelector("b");r.value=d[key];b.textContent=t(d[key]);let was=null;r.oninput=()=>{was??=now_();d[key]=+r.value;b.textContent=t(r.value);if(o.live!==undefined)k.set(o.live,+r.value);else paint()};
   r.onchange=()=>{const w=was;was=null;if(!w)return;if(o.live===undefined)return changed(w);board.past.push(w);board.next=[];keep();show()}}out.push(l)};
 add("Pieces","copies",{pick:[[1,"One"],[0,"Two, mirrored"],...[2,3,4,5,6,7,8,10,12].map(n=>[n,n+" around the middle"])]});add("Motion","motion",{pick:MOTIONS.map((t,i)=>[i,t])});
 if(d.motion===1)add("Beats a second","rate",{min:0,max:3,step:.1,unit:"",live:0}),add("Stroke","stroke",{min:0,max:60,step:1,unit:"°",live:2});if(d.motion===2)add("Turns a second","rate",{min:0,max:1.5,step:.1,unit:"",live:0});
 add("Wind","wind",{min:0,max:10,step:.5,unit:" m/s",live:1});add("Raised","tilt",{min:0,max:90,step:5,say:v=>v<1?"lies flat":v>89?"faces the wind":v+"°"});add("Fabric","fabric",{pick:FABRICS.map((t,i)=>[i,t])});add("Cut fuller","slack",{min:0,max:15,step:.5,unit:" %"});if(d.copies===1)add("Climbs in one turn","rise",{min:-400,max:400,step:10,unit:" mm"});return out}
$("from").innerHTML=`<option value="">Start from</option>`+SAMPLES.map((t,i)=>`<option value="${i}">${t}</option>`).join("");$("from").onchange=e=>{const i=e.target.value;e.target.value="";if(i==="")return;const was=board.d?now_():null;take(sample(+i));if(was){board.past=[was];show()}};
$("undo").onclick=()=>step_(board.past,board.next);$("redo").onclick=()=>step_(board.next,board.past);document.querySelectorAll("#tools button").forEach(b=>b.onclick=()=>choose(b.dataset.tool));
$("title").onchange=e=>{board.d.name=e.target.value.trim().slice(0,60)||"My design";keep();show()};
$("save").onclick=()=>{const a=document.createElement("a");a.href=URL.createObjectURL(new Blob([JSON.stringify(board.d,null,1)],{type:"application/json"}));a.download=board.d.name.replace(/[^\p{L}\p{N} _-]/gu,"")+".json";a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000)};
$("load").onclick=()=>$("file").click();$("file").onchange=async e=>{const f=e.target.files[0];e.target.value="";if(!f)return;let d=null;try{d=sound(JSON.parse(await f.text()))}catch{}if(!d){board.said="";$("tip").textContent="That file is not a design.";$("tip").classList.add("bad");return}const was=now_();take(d);board.past=[was];show()};
$("fold").onclick=()=>{board.open=!board.open;arrange()};
function arrange(){const on=now===CANVAS,b=$("board");b.hidden=!on;b.classList.toggle("shut",!board.open);$("fold").textContent=board.open?"Hide":"Show the drawing";$("hint").hidden=on&&board.open;board.wide=on&&board.open?b.getBoundingClientRect().right:0;if(on&&board.open){const r=svg.getBoundingClientRect(),same=board.w===r.width&&board.h===r.height;board.w=r.width;board.h=r.height;if(board.d&&!same)fit();if(board.d)show()}}
addEventListener("resize",arrange);
