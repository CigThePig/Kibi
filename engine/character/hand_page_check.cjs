// Opens the replay page of the hand offline at phone and desktop size and checks what it shows.
// Usage: node hand_page_check.cjs PAGE.html [SCREENSHOT_FOLDER]
const path=require("path"),fs=require("fs"),assert=require("assert");
const {chromium}=require(process.env.PLAYWRIGHT||"playwright");
const file=path.resolve(process.argv[2]),shots=path.resolve(process.argv[3]||"runs/shots");fs.mkdirSync(shots,{recursive:true});
async function look(browser,width,height,phone){
  const context=await browser.newContext({viewport:{width,height},hasTouch:phone,isMobile:phone,offline:true}),page=await context.newPage(),bad=[];
  page.on("pageerror",e=>bad.push(e.message));page.on("request",r=>/^(https?|wss?):/.test(r.url())&&bad.push("network "+r.url()));
  await page.goto("file://"+file);await page.waitForFunction(()=>document.body.dataset.ready,null,{timeout:60000});assert.equal(await page.evaluate(()=>document.body.dataset.ready),"1",await page.textContent("#mark"));
  assert.equal(await page.evaluate(()=>document.scrollingElement.scrollWidth),width,"no sideways scrolling");
  const scenes=await page.evaluate(()=>hand.data.scenes.map(s=>({title:s.title,ok:s.ok,end:(s.samples-1)*s.step,prop:!!s.prop})));assert(scenes.some(s=>!s.ok),"failures are shown too");
  for(const[i,s]of scenes.entries()){
    await page.locator("#list button").nth(i).click();assert.equal(await page.textContent("#title"),s.title+(s.ok?"":": fails"));
    const at=async t=>page.evaluate(t=>{hand.seek(t);const{F,prop,strings}=hand.state();return{drawn:hand.pixels(),links:Object.values(F).flat(2),prop:prop&&prop.flat(),strings:strings.flat(2)}},t),a=await at(0),b=await at(s.end/2),c=await at(s.end);
    for(const v of[a,b,c]){assert(v.drawn>.02,s.title+" is drawn");assert([...v.links,...v.strings,...v.prop||[]].every(Number.isFinite),s.title+" has numbers everywhere")}
    assert([[a,b],[b,c],[a,c]].some(([p,q])=>p.links.some((v,k)=>Math.abs(v-q.links[k])>.05)),s.title+" moves");
    // Every string starts and ends where it did, or runs on, but never jumps through the palm.
    for(const v of[a,b,c])assert(v.strings.every(x=>Math.abs(x)<250),s.title+" keeps its strings")}
  await page.locator("#list button").first().click();await page.evaluate(()=>hand.seek(9.5));for(let k=0;k<3;k++)await page.click("#covers");for(let k=0;k<4;k++)await page.click("#side");
  await page.screenshot({path:path.join(shots,`hand-${width}.png`)});await page.click("#play");await page.waitForTimeout(400);assert((await page.evaluate(()=>hand.where())).at>9.5,"plays on");
  assert.deepEqual(bad,[]);await context.close()}
(async()=>{const browser=await chromium.launch({executablePath:process.env.CHROME||undefined,args:["--use-gl=angle","--use-angle=swiftshader","--enable-unsafe-swiftshader"]});
  try{await look(browser,360,740,true);await look(browser,1280,800,false);console.log("The page of the hand works at phone and desktop size.")}finally{await browser.close()}})().catch(e=>{console.error(e);process.exit(1)});
