// Opens the finished page offline at phone and desktop size and compares what it shows with the exported numbers.
// Usage: node replay_check.cjs PAGE.html replay-check.json [SCREENSHOT_FOLDER]
const path=require("path"),fs=require("fs"),assert=require("assert");
const {chromium}=require(process.env.PLAYWRIGHT||"playwright");
const page_=path.resolve(process.argv[2]),points=JSON.parse(fs.readFileSync(process.argv[3])),shots=path.resolve(process.argv[4]||"runs/shots");fs.mkdirSync(shots,{recursive:true});
const WORD={pass:"Passes",fail:"Fails",missing:"Missing evidence"};
// The same check serves the 25 cm study and every workbench page, so nothing here names a body or a trial.
const designs=[...new Set(points.map(p=>p.design))],trials=d=>new Set(points.filter(p=>p.design===d).map(p=>p.trial)),file=d=>d.replace(/[^\w.-]+/g,"-");
const shared=[...trials(designs[0])].filter(t=>designs.every(d=>trials(d).has(t))),HELLO=shared.find(t=>/hello-20-g$/.test(t))||shared.find(t=>/hello/.test(t))||shared[0];
assert(HELLO,"every design on the page has at least one trial in common");
const near=(a,b,by,what)=>assert(Math.abs(a-b)<=by,`${what}: page ${a}, export ${b}`);
async function open(browser,width,height,phone){
  const context=await browser.newContext({viewport:{width,height},deviceScaleFactor:2,hasTouch:phone,isMobile:phone,offline:true}),page=await context.newPage(),bad=[];
  page.on("pageerror",e=>bad.push(e.message));page.on("console",m=>m.type()==="error"&&bad.push(m.text()));page.on("request",r=>/^(https?|wss?):/.test(r.url())&&bad.push("network "+r.url()));
  await page.goto("file://"+page_+"#still");await page.waitForFunction(()=>window.kibi,null,{timeout:60000});
  assert.equal(await page.evaluate(()=>kibi.failed||kibi.state().trouble),null);return{context,page,bad};
}
const state=p=>p.evaluate(()=>kibi.state());
const pixels=p=>p.evaluate(()=>{const c=document.getElementById("gl"),g=c.getContext("webgl2"),d=new Uint8Array(c.width*c.height*4);kibi.draw();g.readPixels(0,0,c.width,c.height,g.RGBA,g.UNSIGNED_BYTE,d);let n=0,h=0;for(let i=0;i<d.length;i+=4){if(d[i+3])n++;h=(h*31+d[i]+d[i+1]*3+d[i+2]*7)>>>0}return{drawn:n/(c.width*c.height),hash:h}});
async function phone(browser){
  const{context,page,bad}=await open(browser,360,740,true);let s=await state(page);
  assert.equal(await page.evaluate(()=>document.scrollingElement.scrollWidth),360,"no sideways scrolling");
  assert((await pixels(page)).drawn>.15,"Kibi and the floor are drawn");const rest=await page.evaluate(n=>{kibi.seek(0);const h=kibi.state().right_hand;kibi.seek(n);return h},s.sample);assert(Math.hypot(...rest.map((v,i)=>v-s.right_hand[i]))>30,"the page opens in the middle of a gesture: "+s.right_hand);
  await page.screenshot({path:path.join(shots,"phone.png"),fullPage:true});
  // Every run: right name, right verdict, and the hand and loads where the trace has them.
  for(const c of points){
    s=await page.evaluate(async c=>{await kibi.choose({design:c.design,trial:c.trial});kibi.seek(c.sample);return kibi.state()},c);const tag=`${c.design} ${c.trial}`;
    assert.deepEqual([s.design,s.trial,s.sample,s.status],[c.design,c.trial,c.sample,c.status],tag);
    for(let i=0;i<3;i++)near(s.right_hand[i],c.right_hand[i],.35,tag+" right hand");for(let i=0;i<2;i++)near(s.load[i],c.load[i],2e-3,tag+" load");near(s.time,c.time,1e-6,tag+" time");
    const badge=await page.textContent("#badge");assert(badge.includes(c.design)&&badge.includes(WORD[c.status]),tag+" badge "+badge);
  }
  // The comparison above only means something if another design's motion would have failed it.
  const same=(a,b)=>Math.hypot(...a.right_hand.map((v,i)=>v-b.right_hand[i]))<=.7&&Math.max(...a.load.map((v,i)=>Math.abs(v-b.load[i])))<=4e-3,runs={};
  for(const p of points)((runs[p.trial]??={})[p.design]??=[]).push(p);
  for(const a of designs)for(const b of designs)if(a<b)assert(Object.values(runs).some(by=>by[a]&&by[b]&&by[a].some((p,i)=>by[b][i]&&!same(p,by[b][i]))),`${a} and ${b} look alike in every trial, so a mix-up would go unseen`);
  // Two quick choices: the later one wins.
  assert.deepEqual(await page.locator("#designs [data-id]").evaluateAll(b=>b.map(x=>x.dataset.id)),designs,"each button carries the full name of its design");
  if(designs.length>1){
    const r=await page.evaluate(async([a,b,trial])=>{await kibi.choose({design:a,trial});kibi.seek(150);const before=kibi.state();await Promise.all([kibi.choose({design:b}),kibi.choose({design:a})]);const s=kibi.state();return[s.design,s.sample,""+s.right_hand===""+before.right_hand]},[designs[0],designs[1],HELLO]);
    assert.deepEqual(r,[designs[0],150,true],"motion shown under another design's name");
    await page.evaluate(()=>{kibi.cam.az=33});await page.locator("#designs [data-id]").nth(1).tap();await page.waitForFunction(i=>kibi.state().design===i,designs[1]);s=await state(page);assert.deepEqual([s.sample,s.az],[150,33],"switching keeps the moment and the view");
  }
  // Playback runs at real speed and reaches the end.
  await page.evaluate(()=>{kibi.seek(0);kibi.play(true)});const t0=Date.now();await page.waitForFunction(()=>kibi.state().time>=1.5,null,{timeout:20000});const took=(Date.now()-t0)/1000;assert(took>1.2,"playback is not faster than real time: "+took);
  await page.locator("#play").tap();assert(!(await state(page)).playing);
  await page.locator("#at").evaluate(e=>{e.value=e.max;e.dispatchEvent(new Event("input"))});s=await state(page);assert.equal(s.sample,s.samples-1,"scrubbing reaches the last sample");
  // Touch: one finger turns, two fingers zoom.
  const before=await state(page),touch=(type,pts)=>page.evaluate(([type,pts])=>{const c=document.getElementById("gl"),b=c.getBoundingClientRect();for(const[id,x,y]of pts)c.dispatchEvent(new PointerEvent(type,{pointerId:id,pointerType:"touch",clientX:b.x+x,clientY:b.y+y,bubbles:true}))},[type,pts]);
  await page.evaluate(()=>{const c=document.getElementById("gl");c.setPointerCapture=()=>{}});
  await touch("pointerdown",[[1,100,100]]);await touch("pointermove",[[1,160,110]]);await touch("pointerup",[[1,160,110]]);assert.notEqual((await state(page)).az,before.az,"a finger turns the view");
  await touch("pointerdown",[[1,100,100],[2,200,100]]);await touch("pointermove",[[1,80,100],[2,240,100]]);await touch("pointermove",[[1,60,100],[2,280,100]]);await touch("pointerup",[[1,60,100],[2,280,100]]);assert((await state(page)).dist<before.dist,"two fingers zoom");
  // Shells and overlays change the picture.
  await page.evaluate(()=>{kibi.look("front");kibi.set({shell:0,balance:false})});const on=(await pixels(page)).hash;await page.locator("#shells").tap();const through=(await pixels(page)).hash;await page.locator("#shells").tap();assert(new Set([on,through,(await pixels(page)).hash]).size===3,"three shell states");await page.locator("#shells").tap();
  await page.locator("#balance").tap();assert(await page.locator("#balancekey").isVisible());assert(await page.evaluate(()=>{const c=document.getElementById("over"),d=c.getContext("2d").getImageData(0,0,c.width,c.height).data;let n=0;for(let i=3;i<d.length;i+=4)n+=d[i]>0;return n>300}),"the balance overlay is drawn");
  await page.locator("#stage").screenshot({path:path.join(shots,"phone-balance.png")});
  assert.deepEqual(bad,[]);await context.close();return{runs:Object.values(runs).reduce((n,by)=>n+Object.keys(by).length,0),moments:points.length};
}
async function desktop(browser){
  const{context,page,bad}=await open(browser,1280,860,false);await page.screenshot({path:path.join(shots,"desktop.png")});
  for(const d of designs){await page.evaluate(async([design,trial])=>{await kibi.choose({design,trial});kibi.seek(160);kibi.set({shell:0,balance:false,names:false});kibi.look("hello")},[d,HELLO]);await page.locator("#stage").screenshot({path:path.join(shots,`${file(d)}-hello.png`)});
    await page.evaluate(()=>{kibi.set({shell:2,names:true});kibi.look("feet")});await page.locator("#stage").screenshot({path:path.join(shots,`${file(d)}-legs.png`)})}
  const s=await state(page),b=await page.locator("#gl").boundingBox();await page.mouse.move(b.x+200,b.y+200);await page.mouse.down();await page.mouse.move(b.x+260,b.y+210);await page.mouse.up();assert.notEqual((await state(page)).az,s.az,"mouse turns the view");
  await page.mouse.wheel(0,-300);await page.waitForTimeout(100);assert((await state(page)).dist<s.dist,"wheel zooms");
  assert(await page.evaluate(()=>document.scrollingElement.scrollWidth<=innerWidth));assert.deepEqual(bad,[]);await context.close();
}
(async()=>{
  const browser=await chromium.launch({executablePath:process.env.CHROME||undefined,args:["--use-angle=swiftshader","--enable-unsafe-swiftshader","--no-sandbox"]});
  try{const[n]=await Promise.all([phone(browser),desktop(browser)]);console.log(JSON.stringify({ok:true,...n}))}finally{await browser.close()}
})().catch(e=>{console.error(e.message,e.stack);process.exit(1)});
