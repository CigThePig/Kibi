// Films the finished page: the greeting, its closest moment, both mechanisms and the difference between them.
// Usage: node film.cjs OUT_FOLDER   Needs ffmpeg. Every frame is one saved sample, chosen by its time.
const path=require("path"),fs=require("fs"),os=require("os"),{execFileSync}=require("child_process");
const {chromium}=require(process.env.PLAYWRIGHT||"playwright");
const out=path.resolve(process.argv[2]),FPS=25,W=720,H=900,tmp=fs.mkdtempSync(path.join(os.tmpdir(),"kibi-film-"));
const record=JSON.parse(fs.readFileSync(path.join(out,"record.json"))),D=record.designs,win=record.ranking.winner||"B2",other=win==="B2"?"A2":"B2";
const NAME={A2:"A2, drive in the torso",B2:"B2, servo at the shoulder"},play=(from,to,speed=1)=>{const n=Math.round((to-from)/speed*FPS);return Array.from({length:n},(_,i)=>Math.round((from+i*speed/FPS)*1000))};
const hold=(at,s)=>Array(Math.round(s*FPS)).fill(Math.round(at*1000)),worst=D[win].limiting.find(l=>l.gesture==="greeting")||D[win].limiting[0],near=worst.time/1000;
const mm=v=>v.toFixed(2)+" mm";
const grams=Number(record.changed.hand_load_g??20);
const settling=["A2","B2"].filter(n=>D[n].rows.some(r=>r.worst.settle_s.status==="fail"));
const settleNote=settling.length ? " Settling limit missed by "+settling.join(" and ")+"." : "";
const scenes=[
  {name:"1",runs:[[win,"greeting","loaded"]],view:"hello",look:{want:false},at:play(0,5),text:[NAME[win],`Kibi notices someone, looks, raises an arm and waves. ${grams} g in the hand.`]},
  {name:"2",runs:[[win,worst.gesture,"worst"]],view:"close",look:{want:false},at:[...play(Math.max(0,near-.5),near,.25),...hold(near,1.6)],text:["The closest moment, slowed down",`${mm(D[win].head_gap_mm)} is the smallest gap to the head once drive, placement and size errors are added. The target is 1 mm.`]},
  {name:"3",runs:[[win,"greeting","loaded"]],view:"shoulder",look:{shell:2,names:true,want:false},at:play(.6,4.2),text:[`Inside ${NAME[win]}`,win==="B2"?"One servo turns the whole shoulder. A second rides on it and turns the arm directly.":"Both servos stay in the torso. A miter gear pair turns the arm."]},
  {name:"4",runs:[[other,"greeting","loaded"]],view:"shoulder",look:{shell:2,names:true,want:false},at:play(.6,4.2),text:[`Inside ${NAME[other]}`,other==="A2"?"Both servos stay in the torso. A miter gear pair turns the arm.":"One servo turns the whole shoulder. A second rides on it."]},
  {name:"5",runs:[["A2","wave","loaded"],["B2","wave","loaded"]],view:"front",look:{want:true},at:play(.1,1.9,.4),text:[`Wave with ${grams} g in hand. Blue shows the request.`,`Worst RMS hand error was ${mm(D.A2.hand_error_mm)} for A2 and ${mm(D.B2.hand_error_mm)} for B2.${settleNote}`]},
];
const css=`body>*:not(#stage):not(#cap):not(#sim):not(#tag){display:none!important}body{margin:0!important}#stage{position:fixed!important;inset:0;height:100vh!important;border-radius:0!important}
#cap{position:fixed;left:0;right:0;bottom:0;padding:18px 24px 22px;background:rgba(35,33,31,.88);color:#fffdf8;font:21px/1.35 system-ui,sans-serif;z-index:9}#cap b{display:block;font-size:27px}#sim{position:fixed;right:16px;top:14px;font:600 17px system-ui;color:#23211f;background:rgba(255,253,248,.85);border-radius:8px;padding:4px 10px;z-index:9}#tag{position:fixed;left:16px;top:14px;font:600 25px system-ui;color:#23211f;z-index:9}`;
async function shoot(browser,scene,k){
  const wide=W/scene.runs.length,page=await browser.newPage({viewport:{width:wide,height:H},deviceScaleFactor:1}),[design,gesture,choice]=scene.runs[k];
  await page.goto("file://"+path.join(out,"Kibi-Upper-Body.html")+"#still");await page.waitForFunction(()=>window.kibi?.ready,null,{timeout:60000});await page.addStyleTag({content:css});
  const split=scene.runs.length>1;
  await page.evaluate(async([d,g,c,s,first,split])=>{const add=(id,h)=>{const e=document.createElement("div");e.id=id;e.innerHTML=h;document.body.append(e)};document.body.append(document.getElementById("stage"));if(!split)add("cap",`<b>${s.text[0]}</b>${s.text[1]}`);if(!split||!first)add("sim","Simulation");if(split)add("tag",d);
    await kibi.choose({design:d,gesture:g,choice:c});dispatchEvent(new Event("resize"));kibi.seek(s.at.at(-1));kibi.look(s.view);kibi.set(s.look);const v=kibi.cam,full=s.view==="hello";if(!split)kibi.set({cam:{d:v.d*(full?1.22:1.05),t:v.t.map((x,i)=>i===2?x-v.d*(full?.04:.06):x)}})},[design,gesture,choice,scene,k===0,split]);
  for(let i=0;i<scene.at.length;i++){await page.evaluate(([v,follow,d])=>{kibi.seek(v);if(follow){const s=kibi.state(),e=Math.hypot(...s.right_hand.map((x,i)=>x-s.asked_right_hand[i]));kibi.set({cam:{az:0,el:2,d:115,t:s.right_hand.map((x,i)=>x+[8,0,-6][i])}});document.getElementById("tag").textContent=`${d}: ${e.toFixed(1)} mm off`}},[scene.at[i],split,design]);await page.screenshot({path:path.join(tmp,`${scene.name}${k}-${String(i).padStart(4,"0")}.jpg`),type:"jpeg",quality:93})}
  await page.close();
}
const ff=a=>execFileSync("ffmpeg",["-loglevel","error","-y",...a]);
(async()=>{
  const browser=await chromium.launch({executablePath:process.env.CHROME||undefined,args:["--use-angle=swiftshader","--enable-unsafe-swiftshader","--no-sandbox"]}),jobs=scenes.flatMap(s=>s.runs.map((_,k)=>[s,k]));
  await Promise.all([0,1,2].map(async()=>{for(let j;(j=jobs.shift());)await shoot(browser,...j)}));
  const cap=await browser.newPage({viewport:{width:W,height:H}}),s=scenes.find(s=>s.runs.length>1);await cap.setContent(`<style>${css}body{background:transparent}</style><div id="cap"><b>${s.text[0]}</b>${s.text[1]}</div>`);await cap.screenshot({path:path.join(tmp,"cap.png"),omitBackground:true});await browser.close();
  const files=[];
  for(const s of scenes){const f=path.join(tmp,s.name+".mp4"),x=["-c:v","libx264","-pix_fmt","yuv420p","-crf","23","-r",String(FPS)],i=k=>["-framerate",String(FPS),"-i",path.join(tmp,`${s.name}${k}-%04d.jpg`)];
    if(s.runs.length>1)ff([...i(0),...i(1),"-i",path.join(tmp,"cap.png"),"-filter_complex","[0][1]hstack[a];[a][2]overlay",...x,f]);else ff([...i(0),...x,f]);files.push(`file '${f}'`)}
  fs.writeFileSync(path.join(tmp,"list.txt"),files.join("\n"));ff(["-f","concat","-safe","0","-i",path.join(tmp,"list.txt"),"-c","copy","-movflags","+faststart",path.join(out,"Kibi-Upper-Body.mp4")]);
  const sums=path.join(out,"SHA256SUMS"),film=path.join(out,"Kibi-Upper-Body.mp4"),kept=fs.readFileSync(sums,"utf8").split("\n").filter(l=>l&&!l.endsWith(".mp4"));
  fs.writeFileSync(sums,[...kept,`${require("crypto").createHash("sha256").update(fs.readFileSync(film)).digest("hex")}  Kibi-Upper-Body.mp4`,""].join("\n"));
  fs.rmSync(tmp,{recursive:true});console.log(JSON.stringify({seconds:scenes.reduce((a,s)=>a+s.at.length,0)/FPS,bytes:fs.statSync(path.join(out,"Kibi-Upper-Body.mp4")).size}));
})().catch(e=>{console.error(e);process.exit(1)});
