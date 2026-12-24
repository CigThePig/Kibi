// Films the finished page. Every frame is one saved simulation sample, chosen by its time and shown at real speed.
// Usage: node film.cjs RUN_FOLDER PAGE.html OUT.mp4   Needs ffmpeg.
const path=require("path"),fs=require("fs"),os=require("os"),{execFileSync}=require("child_process");
const {chromium}=require(process.env.PLAYWRIGHT||"playwright");
const [folder,page_,out]=process.argv.slice(2).map(p=>path.resolve(p)),FPS=25,W=720,H=900,tmp=fs.mkdtempSync(path.join(os.tmpdir(),"kibi-film-"));
const record=JSON.parse(fs.readFileSync(path.join(folder,fs.existsSync(path.join(folder,"record.json"))?"record.json":"quick.json"))),C=record.candidates,best=C[record.recommended]?record.recommended:Object.keys(C)[0];
const key=r=>path.basename(r.trace,".npz"),find=(id,group,label)=>C[id]?.[group]?.find(r=>r.label===label);
const play=(a,b)=>Array.from({length:Math.round((b-a)*FPS)},(_,i)=>a+i/FPS),hold=(t,s)=>Array(Math.round(s*FPS)).fill(t);
const name=id=>C[id].label.split(",")[0].replace(/ legs$/i," legs"),pct=v=>`${Math.round(100*v)}%`,hello=find(best,"required","hello, 20 g"),shift=find(best,"required","shift"),m=hello.metrics;
const other=Object.keys(C).find(i=>C[i].build.lower!==C[best].build.lower&&C[i].adverse.some(r=>(r.metrics.fall_at_s??0)>0));
const scenes=[
  {name:"1",runs:[[best,key(hello)]],view:"hello",at:play(0,11),text:["Kibi's greeting, one unbroken run at real speed","@"]},
  {name:"2",runs:[[best,key(hello)]],view:"side",look:{balance:true},at:play(.5,6.6),text:["The same run from the side",`Purple marks the centre of mass and orange the force on each foot. The torso strays at most ${m.tilt_error_deg.toFixed(1)}° from its request.`]},
  {name:"3",runs:[[best,key(shift)]],view:"feet",look:{shell:1,balance:true},at:play(.6,5.2),text:["How two servos move the weight",`The waist leans the torso over a foot. ${pct(shift.metrics.share_reached)} of the weight reaches it, and both feet stay down.`]},
];
if(other){
  const falls=C[other].adverse.filter(r=>r.metrics.fall_at_s>0).map(r=>[r,find(best,"adverse",r.label)]).filter(([,b])=>b&&!(b.metrics.fall_at_s>0)),[a,b]=falls[0]||[];
  if(a)scenes.push({name:"4",runs:[[best,key(b)],[other,key(a)]],view:"hello",at:[...play(Math.max(0,a.metrics.fall_at_s-3.2),a.metrics.fall_at_s+.8),...hold(a.metrics.fall_at_s+.8,1)],text:["Everything against it at once",`Worn gears, a slow link, more weight and a sloped table. ${name(other)} fall at ${a.metrics.fall_at_s.toFixed(1)} s. ${name(best)} stay up${b.status==="pass"?"":" but miss a limit"}.`]});
}
const edge=C[best].edge||[],falls=r=>r.metrics.fall_at_s>0,kept=edge.find(r=>!falls(r)),lost=edge.find(falls),way=["to the right","forward and right","forward","forward and left","to the left","backward and left","backward","backward and right"];
if(kept&&lost)scenes.push({name:"5",runs:[[best,key(kept)],[best,key(lost)]],tags:[kept,lost].map(r=>`${r.push.impulse_mNs} mN·s`),view:"side",at:play(kept.push.at_s-.4,kept.push.at_s+2.2),text:["Where a push becomes too much",`A short push ${way[Math.round(lost.push.direction_deg/45)%8]}, the weakest direction. Kibi stands up to ${kept.push.impulse_mNs} mN·s and falls at ${lost.push.impulse_mNs}.`]});
const css=`body>*:not(#stage):not(#cap):not(#sim):not(#tag){display:none!important}body{margin:0!important}#stage{position:fixed!important;inset:0;height:100vh!important;border-radius:0!important}
#cap{position:fixed;left:0;right:0;bottom:0;height:128px;box-sizing:border-box;padding:16px 24px;background:rgba(35,33,31,.9);color:#fffdf8;font:20px/1.35 system-ui,sans-serif;z-index:9}#cap b{display:block;font-size:26px}#sim{position:fixed;right:16px;top:14px;font:600 17px system-ui;color:#23211f;background:rgba(255,253,248,.85);border-radius:8px;padding:4px 10px;z-index:9}#tag{position:fixed;left:14px;top:14px;font:600 21px system-ui;color:#23211f;z-index:9}`;
async function shoot(browser,s,k){
  const split=s.runs.length>1,[design,trial]=s.runs[k],page=await browser.newPage({viewport:{width:W/s.runs.length,height:H},deviceScaleFactor:1});
  await page.goto("file://"+page_+"#still");await page.waitForFunction(()=>window.kibi,null,{timeout:60000});await page.addStyleTag({content:css});
  await page.evaluate(async([design,trial,s,first,split,tag])=>{
    const add=(id,h)=>{const e=document.createElement("div");e.id=id;e.innerHTML=h;document.body.append(e)};document.body.append(document.getElementById("stage"));
    if(!split)add("cap",`<b>${s.text[0]}</b><span></span>`);if(!split||!first)add("sim","Simulation");if(split)add("tag",tag);
    await kibi.choose({design,trial});if(kibi.state().design!==design||kibi.state().trial!==trial)throw Error("The page has no "+design+" "+trial);
    dispatchEvent(new Event("resize"));kibi.look(s.view);kibi.set({shell:0,balance:false,names:false,want:false,...s.look});
    const c=kibi.cam,wide=split?.98:s.view==="feet"?1.15:1.16;kibi.set({cam:{d:c.d*wide,t:c.t.map((x,i)=>i===2?x-c.d*(s.view==="feet"?.03:.055):x)}})},[design,trial,s,k===0,split,s.tags?s.tags[k]:name(design)]);
  for(let i=0;i<s.at.length;i++){
    await page.evaluate(([t,s,split])=>{kibi.seek(t/kibi.state().step_s);if(!split)document.querySelector("#cap span").textContent=s.text[1]==="@"?`${t.toFixed(1)} s  ${kibi.state().event}`:s.text[1]},[s.at[i],s,split]);
    await page.screenshot({path:path.join(tmp,`${s.name}${k}-${String(i).padStart(4,"0")}.jpg`),type:"jpeg",quality:93});
  }
  await page.close();
}
const ff=a=>execFileSync("ffmpeg",["-loglevel","error","-y",...a]);
(async()=>{
  const browser=await chromium.launch({executablePath:process.env.CHROME||undefined,args:["--use-angle=swiftshader","--enable-unsafe-swiftshader","--no-sandbox"]}),jobs=scenes.flatMap(s=>s.runs.map((_,k)=>[s,k]));
  await Promise.all([0,1,2,3].map(async()=>{for(let j;(j=jobs.shift());)await shoot(browser,...j)}));
  const files=[];
  for(const s of scenes){
    const f=path.join(tmp,s.name+".mp4"),x=["-c:v","libx264","-pix_fmt","yuv420p","-crf","22","-preset","slow","-r",String(FPS)],i=k=>["-framerate",String(FPS),"-i",path.join(tmp,`${s.name}${k}-%04d.jpg`)];
    if(s.runs.length>1){
      const cap=await browser.newPage({viewport:{width:W,height:H}}),png=path.join(tmp,s.name+"cap.png");await cap.setContent(`<style>${css}body{background:transparent}</style><div id="cap"><b>${s.text[0]}</b>${s.text[1]}</div>`);await cap.screenshot({path:png,omitBackground:true});await cap.close();
      ff([...i(0),...i(1),"-i",png,"-filter_complex","[0][1]hstack[a];[a][2]overlay",...x,f]);
    }else ff([...i(0),...x,f]);
    files.push(`file '${f}'`);
  }
  await browser.close();
  fs.writeFileSync(path.join(tmp,"list.txt"),files.join("\n"));ff(["-f","concat","-safe","0","-i",path.join(tmp,"list.txt"),"-c","copy","-movflags","+faststart",out]);
  // The greeting alone, still at real speed, as an animation that plays inside a README on a phone.
  ff(["-i",path.join(tmp,scenes[0].name+".mp4"),"-vf","fps=12.5,scale=360:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=none:diff_mode=rectangle",path.join(path.dirname(path.resolve(out)),"greeting.gif")]);
  if(process.env.FRAMES){fs.mkdirSync(process.env.FRAMES,{recursive:true});for(const s of scenes)for(const q of [.15,.5,.98])s.runs.forEach((_,k)=>{const n=String(Math.min(s.at.length-1,Math.floor(s.at.length*q))).padStart(4,"0");fs.copyFileSync(path.join(tmp,`${s.name}${k}-${n}.jpg`),path.join(process.env.FRAMES,`${s.name}${k}-${n}.jpg`))})}
  fs.rmSync(tmp,{recursive:true});console.log(JSON.stringify({scenes:scenes.length,seconds:scenes.reduce((a,s)=>a+s.at.length,0)/FPS,bytes:fs.statSync(out).size}));
})().catch(e=>{console.error(e);process.exit(1)});
