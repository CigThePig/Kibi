// Drives the finished page offline on a phone-sized and a desktop window and compares it with the exported numbers.
// Usage: node check_viewer.cjs OUT_FOLDER   (OUT_FOLDER holds Kibi-Upper-Body.html and viewer-check.json)
const path=require("path"),fs=require("fs"),assert=require("assert");
const {chromium}=require(process.env.PLAYWRIGHT||"playwright");
const out=path.resolve(process.argv[2]),shots=path.join(out,"frames");fs.mkdirSync(shots,{recursive:true});
const points=JSON.parse(fs.readFileSync(path.join(out,"viewer-check.json"))),record=JSON.parse(fs.readFileSync(path.join(out,"record.json")));
const WORD={pass:"Passes",fail:"Fails",unresolved:"Unresolved",missing:"Missing evidence"};
const near=(a,b,by,what)=>assert(Math.abs(a-b)<=by,`${what}: page ${a}, export ${b}`);

async function open(browser,width,height,phone){
  const context=await browser.newContext({viewport:{width,height},deviceScaleFactor:2,hasTouch:phone,isMobile:phone,offline:true}),page=await context.newPage(),bad=[];
  page.on("pageerror",e=>bad.push(e.message));page.on("console",m=>m.type()==="error"&&bad.push(m.text()));page.on("request",r=>/^(https?|wss?):/.test(r.url())&&bad.push("network "+r.url()));
  await page.goto("file://"+path.join(out,"Kibi-Upper-Body.html")+"#still");await page.waitForFunction(()=>window.kibi,null,{timeout:60000});
  assert.equal(await page.evaluate(()=>kibi.failed||kibi.state().trouble),null);
  return{context,page,bad};
}
const state=p=>p.evaluate(()=>kibi.state());
const pixels=p=>p.evaluate(()=>{const c=document.getElementById("gl"),g=c.getContext("webgl2"),d=new Uint8Array(c.width*c.height*4);kibi.draw();g.readPixels(0,0,c.width,c.height,g.RGBA,g.UNSIGNED_BYTE,d);let n=0,h=0;for(let i=0;i<d.length;i+=4){if(d[i+3])n++;h=(h*31+d[i]+d[i+1]*3+d[i+2]*7)>>>0}return{drawn:n/(c.width*c.height),hash:h}});

async function phone(browser){
  const{context,page,bad}=await open(browser,360,740,true);
  let s=await state(page);
  assert.deepEqual([s.gesture,s.choice],["greeting","loaded"]);assert(s.right_hand[2]>20,"the page opens with the arm raised");
  assert.equal(await page.evaluate(()=>document.scrollingElement.scrollWidth),360,"no sideways scrolling");
  assert((await pixels(page)).drawn>.12,"Kibi is drawn");
  await page.screenshot({path:path.join(shots,"phone.png"),fullPage:true});
  // Two quick choices: the later one wins, even if the run chosen first takes longer to unpack. This needs runs that are not open yet.
  const raced=await page.evaluate(async others=>{
    kibi.seek(1500);const before=kibi.state(),out=[];
    for(const i of others){await Promise.all([kibi.choose({design:i}),kibi.choose({design:before.design})]);const s=kibi.state();out.push([i,s.design===before.design&&s.sample===1500&&""+s.achieved===""+before.achieved])}
    return out},Object.keys(record.designs).filter(i=>i!==s.design));
  assert(raced.length&&raced.every(r=>r[1]),"motion shown under another design's name: "+raced);
  // Every exported checkpoint, on every run.
  for(const c of points){
    s=await page.evaluate(async c=>{await kibi.choose({design:c.design,gesture:c.gesture,choice:c.choice});kibi.seek(c.sample);return kibi.state()},c);
    const tag=`${c.design} ${c.gesture} ${c.choice} ${c.sample}`;
    assert.deepEqual([s.design,s.gesture,s.choice,s.sample],[c.design,c.gesture,c.choice,c.sample],tag);
    for(let i=0;i<3;i++){near(s.right_hand[i],c.right_hand[i],1e-3,tag+" right hand");near(s.left_hand[i],c.left_hand[i],1e-3,tag+" left hand")}
    near(s.gap.head.mm,c.head_mm,1e-9,tag+" head gap");near(s.gap.body.mm,c.body_mm,1e-9,tag+" body gap");
    if(c.head_mm>=0)assert((await page.textContent("#gapbox")).includes(c.head_mm.toFixed(2)+" mm"),tag+" text");
  }
  // Status text comes from the record, whatever it is.
  for(const[id,d]of Object.entries(record.designs)){await page.evaluate(i=>kibi.choose({design:i,gesture:"greeting",choice:"loaded"}),id);assert((await page.textContent("#badge")).includes(WORD[d.status]),id+" status")}
  // An empty settling cell once looked like a successful wave. Check both
  // the actual cell and its verdict against the saved per-load evidence.
  for(const [design,d] of Object.entries(record.designs))for(const gesture of ["wave","double_wave"]){
    await page.evaluate(change=>kibi.choose(change),{design,gesture,choice:"loaded"});
    const cell=page.locator("#gates tr").filter({hasText:"Settling time"}).locator("td").nth(1);
    const evidence=d.rows.filter(r=>r.gesture===gesture).map(r=>r.worst.settle_s);
    assert(evidence.length && evidence.every(e=>Number.isFinite(e.value)||e.value==="never"),design+" "+gesture+" settling evidence");
    const shown=await cell.textContent();
    assert(/^(never|[0-9]+\.[0-9]+ s)/.test(shown),design+" "+gesture+" settling value");
    assert.equal(shown.includes("✕"),evidence.some(e=>e.status==="fail"),design+" "+gesture+" settling status");
  }
  // Switching design holds time and camera.
  const ids=Object.keys(record.designs);
  await page.evaluate(i=>kibi.choose({design:i,gesture:"greeting",choice:"loaded"}),ids[0]);await page.evaluate(()=>{kibi.cam.az=33;kibi.seek(1720)});
  await page.locator(`#designs [data-id=${ids[1]}]`).tap();await page.waitForFunction(i=>kibi.state().design===i,ids[1]);s=await state(page);
  assert.deepEqual([s.sample,s.az],[1720,33]);
  // During playback a new gesture starts at its beginning. The greeting is the longer one, so a stale clock cannot wrap to zero here.
  await page.evaluate(i=>kibi.choose({design:i,gesture:"wave",choice:"loaded"}),ids[0]);
  let at=await page.evaluate(async()=>{
    const frame=()=>new Promise(requestAnimationFrame),length=kibi.state().samples,menu=document.getElementById("gesture");
    kibi.seek(1000);kibi.play(true);await frame();
    menu.value="greeting";menu.dispatchEvent(new Event("change"));
    while(kibi.state().samples===length)await frame();
    await frame();await frame();const at=kibi.state().sample;kibi.play(false);return at});
  assert(at>=0&&at<700,"a new gesture starts at its beginning, not at sample "+at);
  // A new design carries on from the same moment.
  at=await page.evaluate(async i=>{
    const frame=()=>new Promise(requestAnimationFrame);
    kibi.seek(1500);kibi.play(true);await frame();await kibi.choose({design:i});await frame();await frame();
    const at=kibi.state().sample;kibi.play(false);return at},ids[1]);
  assert(at>=1500&&at<2400,"a new design keeps the moment, not sample "+at);
  // Jumps land on the extremes of the saved run.
  await page.locator("#case").selectOption("worst");await page.waitForFunction(()=>kibi.state().choice==="worst");
  await page.locator("[data-jump=head]").tap();s=await state(page);near(s.gap.head.mm,s.lows[15],1e-9,"worst head gap");
  await page.locator("[data-jump=track]").tap();s=await state(page);near(Math.max(...s.achieved.map((v,i)=>Math.abs(v-s.requested[i]))),s.error,1e-9,"worst tracking");
  // Touch: one finger turns, two fingers zoom, a tap names a part.
  await page.evaluate(()=>scrollTo(0,0));const box=await page.locator("#gl").boundingBox(),x=box.x+box.width/2,y=box.y+box.height*.3;
  const before=await state(page),touch=(type,pts)=>page.evaluate(([type,pts])=>{const c=document.getElementById("gl"),b=c.getBoundingClientRect();for(const[id,x,y]of pts)c.dispatchEvent(new PointerEvent(type,{pointerId:id,pointerType:"touch",clientX:b.x+x,clientY:b.y+y,bubbles:true}))},[type,pts]);
  await page.evaluate(()=>{const c=document.getElementById("gl");c.setPointerCapture=()=>{}});
  await touch("pointerdown",[[1,100,100]]);await touch("pointermove",[[1,160,110]]);await touch("pointerup",[[1,160,110]]);assert.notEqual((await state(page)).az,before.az,"a finger turns the view");
  await touch("pointerdown",[[1,100,100],[2,200,100]]);await touch("pointermove",[[1,80,100],[2,240,100]]);await touch("pointermove",[[1,60,100],[2,280,100]]);await touch("pointerup",[[1,60,100],[2,280,100]]);assert((await state(page)).dist<before.dist,"two fingers zoom");
  await page.evaluate(()=>{kibi.look("front")});await page.touchscreen.tap(x,y);await page.waitForSelector("#part",{state:"visible"});assert(/Appearance only/.test(await page.textContent("#part")),"a tap names the part");
  // Shells, labels and part types change the picture.
  const on=(await pixels(page)).hash;await page.locator("#shells").tap();const through=(await pixels(page)).hash;await page.locator("#shells").tap();const off=(await pixels(page)).hash;assert(new Set([on,through,off]).size===3,"three shell states");
  await page.locator("#shells").tap();await page.locator("#kinds").tap();assert.notEqual((await pixels(page)).hash,on,"part types");assert(await page.locator("#kindkey").isVisible());await page.locator("#kinds").tap();
  // Playback never hides the smallest gap it stepped over.
  await page.evaluate(()=>{kibi.seek(500);kibi.play(true)});await page.waitForFunction(()=>kibi.state().sample>700,null,{timeout:20000});await page.locator("#play").tap();s=await state(page);assert(!s.playing&&(s.passed===null||s.passed<=s.gap.mm+1e-9),"passed gap");
  // Contact, where a design has one.
  const hit=await page.evaluate(()=>D.runs.filter(r=>r.choice==="worst").map(r=>[r.design,r.gesture]));let touched=0;
  for(const[d,g]of hit){await page.evaluate(([d,g])=>kibi.choose({design:d,gesture:g,choice:"worst"}),[d,g]);s=await state(page);
    if(s.contact!==null){touched++;await page.locator("[data-jump=contact]").tap();s=await state(page);assert(s.gap.mm<0&&s.sample===s.contact);assert(/overlap/.test(await page.textContent("#gapbox")));if(touched===1)await page.locator("#stage").screenshot({path:path.join(shots,"first-contact.png")})}}
  assert.deepEqual(bad,[]);await context.close();return{checkpoints:points.length,runs_with_contact:touched};
}
async function desktop(browser){
  const{context,page,bad}=await open(browser,1280,860,false),two=Object.keys(record.designs).slice(0,2);
  await page.screenshot({path:path.join(shots,"desktop.png")});
  for(const d of two)for(const[name,sample]of[["rest",0],["peak",1330],["reversal",1680]]){
    await page.evaluate(async([d,k])=>{await kibi.choose({design:d,gesture:"greeting",choice:"loaded"});kibi.set({shell:0,names:false});kibi.look("hello");kibi.seek(k)},[d,sample]);await page.locator("#stage").screenshot({path:path.join(shots,`${d}-${name}.png`)})}
  for(const d of two){await page.evaluate(async d=>{await kibi.choose({design:d,gesture:"greeting",choice:"worst"});kibi.jump("head");kibi.look("close")},d);await page.locator("#stage").screenshot({path:path.join(shots,`${d}-closest.png`)});
    await page.evaluate(()=>kibi.look("shoulder"));await page.locator("#stage").screenshot({path:path.join(shots,`${d}-inside.png`)})}
  const s=await state(page),b=await page.locator("#gl").boundingBox();await page.mouse.move(b.x+200,b.y+200);await page.mouse.down();await page.mouse.move(b.x+260,b.y+210);await page.mouse.up();assert.notEqual((await state(page)).az,s.az,"mouse turns the view");
  await page.mouse.wheel(0,-300);await page.waitForTimeout(100);assert((await state(page)).dist<s.dist,"wheel zooms");
  assert(await page.evaluate(()=>document.scrollingElement.scrollWidth<=innerWidth));assert.deepEqual(bad,[]);await context.close();
}
(async()=>{
  const browser=await chromium.launch({executablePath:process.env.CHROME||undefined,args:["--use-angle=swiftshader","--enable-unsafe-swiftshader","--no-sandbox"]});
  try{const[a]=await Promise.all([phone(browser),desktop(browser)]);console.log(JSON.stringify({ok:true,...a}))}finally{await browser.close()}
})().catch(e=>{console.error(e);process.exit(1)});
