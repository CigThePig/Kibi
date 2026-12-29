// Opens the finished character page offline at phone and desktop size and checks what it shows.
// Usage: node show_check.cjs PAGE.html [SCREENSHOT_FOLDER]
const path=require("path"),fs=require("fs"),assert=require("assert");
const {chromium}=require(process.env.PLAYWRIGHT||"playwright");
const file=path.resolve(process.argv[2]),shots=path.resolve(process.argv[3]||"runs/shots");fs.mkdirSync(shots,{recursive:true});
const sum=p=>p.textContent("#sum"),grams=async p=>+(await sum(p)).match(/([\d.]+)\sg/)[1];
async function open(browser,width,height,phone){
  const context=await browser.newContext({viewport:{width,height},hasTouch:phone,isMobile:phone,offline:true}),page=await context.newPage(),bad=[];
  // The page asks for one web font and falls back on the system's own. Anything else from the network is a mistake.
  page.on("pageerror",e=>bad.push(e.message));page.on("request",r=>/^(https?|wss?):/.test(r.url())&&!r.url().startsWith("https://fonts.googleapis.com/")&&bad.push("network "+r.url()));
  await page.goto("file://"+file);await page.waitForFunction(()=>document.body.dataset.ready,null,{timeout:60000});assert.equal(await page.evaluate(()=>document.body.dataset.ready),"1",await sum(page));
  assert.equal(await page.evaluate(()=>document.scrollingElement.scrollWidth),width,"no sideways scrolling");return{context,page,bad}}
async function look(browser,width,height,phone){
  const{context,page,bad}=await open(browser,width,height,phone),D=await page.evaluate(()=>{const{data:d}=kibi;return{modules:d.modules,check:d.check,links:d.links,poses:d.poses,parts:d.parts.map(({name,module,grams})=>({name,module,grams})),grams:d.grams,moves:d.moves.length,cannot:d.cannot.map(m=>m.title),tests:d.tests.length}});
  assert(await page.evaluate(()=>kibi.pixels())>.05,"Kibi is drawn");
  // Every part is drawn where the files have it, however far out it is.
  const lost=await page.evaluate(()=>kibi.data.parts.filter(p=>{const[lo,hi]=kibi.box(p);return p.at.some((v,a)=>v<lo[a]-.1||v>hi[a]+.1)}).map(p=>p.name));assert.deepEqual(lost,[],"drawn in another place");
  // The page adds up weights and levers itself. The simulator has to agree in every pose.
  for(const[pose,by]of Object.entries(D.check)){const got=await page.evaluate(p=>kibi.hold(p),D.poses[pose]);for(const[j,v]of Object.entries(by))assert(Math.abs(got[j]-v)<=2,`${pose}, ${j}: page ${got[j]}, simulator ${v}`)}
  // Cranks and rods are looked up in tables. They have to stand where the exact sums have them.
  for(const[pose,by]of Object.entries(D.links)){const got=await page.evaluate(p=>kibi.links(p),D.poses[pose]);for(const[k,v]of Object.entries(by))v.forEach((x,i)=>assert(Math.abs(got[k][i]-x)<=(i<9?.005:.05),`${pose}, ${k}: number ${i} of its place is ${got[k][i]} on the page and ${x} in the drawing`))}
  // Every module comes off with its weight, and back on.
  assert(Math.abs(await grams(page)-D.grams)<=1.5,"weight of the whole robot");
  for(const m of D.modules){const box=page.locator(`[id="m-${m.name}"]`),before=await grams(page),gone=D.modules.filter(k=>k.name===m.name||k.needs===m.name).map(k=>k.name),w=D.parts.filter(p=>gone.includes(p.module)).reduce((s,p)=>s+p.grams,0);
    await box.uncheck();assert(Math.abs(before-w-await grams(page))<=1.5,m.name+" takes its weight along");assert.equal(await page.evaluate(()=>kibi.seen()),D.parts.filter(p=>!gone.includes(p.module)).length,m.name+" is no longer drawn");await page.click("#full")}
  await page.locator("#apart").fill("70");assert.equal((await page.evaluate(()=>kibi.where())).pull,.7);await page.screenshot({path:path.join(shots,`character-${width}-apart.png`)});await page.locator("#apart").fill("0");
  // A tap names a part and takes it off.
  const b=await page.locator("#gl").boundingBox();let hit=null;for(let k=1;k<9&&!hit;k++){await page.mouse.click(b.x+b.width/2,b.y+b.height*k/9);hit=(await page.evaluate(()=>kibi.where())).picked}
  assert(hit,"a tap finds a part");assert((await page.textContent("#tip")).toLowerCase().includes(hit.toLowerCase()));const n=await page.evaluate(()=>kibi.seen());await page.click("#hide");assert.equal(await page.evaluate(()=>kibi.seen()),n-1);await page.click("#full");
  await page.click("nav [data-k=pose]");await page.locator("#starts button").nth(1).click();await page.screenshot({path:path.join(shots,`character-${width}-pose.png`)});
  // Every gesture sends both hands where it says. An open hand has its fingertips further down than a closed one, and only the index when it points.
  const sides=await page.evaluate(()=>Object.keys(kibi.data.hands));assert.equal(await page.locator("#grip").isVisible(),sides.length>0,"finger controls only for fingers that move");
  if(sides.length){const list=await page.evaluate(()=>Object.values(kibi.data.hands)[0].gestures),low={};
    for(const[i,g]of list.entries()){await page.locator("#gestures button").nth(i).click();await page.waitForFunction(v=>Object.values(kibi.fingers()).every(h=>Math.abs(h.spool-v)<.01),g.spool,{timeout:20000});low[g.name]=await page.evaluate(()=>kibi.fingers())}
    for(const s of sides){const bend=(g,k)=>Math.acos(Math.min(1,Math.max(-1,low[g][s].tips[k][0].reduce((t,v,n)=>t+v*low.closed[s].tips[k][0][n],0)/2-.5)))*180/Math.PI;
      assert(bend("open",0)>100&&bend("open",1)>100&&bend("open",2)>25,s+" hand opens");assert(bend("point",0)>100&&bend("point",1)<1&&bend("point",2)<1,s+" hand points with its index alone")}
    await page.locator("#gestures button").first().click();await page.screenshot({path:path.join(shots,`character-${width}-fingers.png`)})}
  await page.click("nav [data-k=moves]");for(const c of D.cannot)assert((await page.innerText("#cannot")).includes(c),"says that it cannot do: "+c);for(let i=0;i<D.moves;i++){await page.locator("#list button").nth(i).click();const a=await page.evaluate(()=>kibi.where());assert(a.playing);await page.waitForFunction(t=>kibi.where().at>t+.3,a.at,{timeout:20000});await page.click("#play");assert(!(await page.evaluate(()=>kibi.where())).playing);await page.locator("#seek").fill("1000");const e=await page.evaluate(()=>kibi.where());assert(Math.abs(e.at-e.length)<.05,"the slider reaches the end")}
  await page.click("nav [data-k=tests]");for(let i=0;i<D.tests;i++){await page.locator("#tbars button").nth(i).click();for(const k of["step","dash","hold","sweep"]){await page.click(`#detail [data-k=${k}]`);assert.equal(await page.locator("#angle polyline").count(),2);assert(!/NaN|undefined/.test(await page.innerHTML("#detail")),"a chart without numbers")}}
  await page.screenshot({path:path.join(shots,`character-${width}-tests.png`)});assert.equal(await page.evaluate(()=>document.scrollingElement.scrollWidth),width,"no sideways scrolling");assert.deepEqual(bad,[]);await context.close()}
(async()=>{const browser=await chromium.launch({executablePath:process.env.CHROME||undefined,args:["--use-gl=angle","--use-angle=swiftshader","--enable-unsafe-swiftshader"]});
  try{await look(browser,360,740,true);await look(browser,1280,800,false);console.log("The character page works at phone and desktop size.")}finally{await browser.close()}})().catch(e=>{console.error(e);process.exit(1)});
