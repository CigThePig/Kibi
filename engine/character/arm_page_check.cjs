// Opens the page of the new arm or of the new legs offline at phone and desktop size and checks what it shows.
// Usage: node arm_page_check.cjs PAGE.html [SCREENSHOT_FOLDER]
const path=require("path"),fs=require("fs"),assert=require("assert");
const {chromium}=require(process.env.PLAYWRIGHT||"playwright");
const file=path.resolve(process.argv[2]),shots=path.resolve(process.argv[3]||"runs/shots");fs.mkdirSync(shots,{recursive:true});
async function look(browser,width,height,phone){
  const context=await browser.newContext({viewport:{width,height},hasTouch:phone,isMobile:phone,offline:true}),page=await context.newPage(),bad=[];
  page.on("pageerror",e=>bad.push(e.message));page.on("request",r=>/^(https?|wss?):/.test(r.url())&&bad.push("network "+r.url()));
  await page.goto("file://"+file);await page.waitForFunction(()=>document.body.dataset.ready,null,{timeout:60000});assert.equal(await page.evaluate(()=>document.body.dataset.ready),"1",await page.textContent("#mark"));
  assert.equal(await page.evaluate(()=>document.scrollingElement.scrollWidth),width,"no sideways scrolling");
  // The page has to show the body with the new parts, not the one with the old ones or the hand alone.
  const names=await page.evaluate(()=>arm.data.parts.map(p=>p.name));
  const legs=names.includes("right knee rod");
  if(legs){
    for(const s of["right","left"])for(const n of["hip roll rod","hip pitch rod","knee rod","ankle pitch rod","knee crank","hip yoke","sole pad"])assert(names.includes(`${s} ${n}`),`${s} ${n} is drawn`);
    const rods=await page.evaluate(()=>arm.data.joints.filter(j=>/_(rod|crank)$/.test(j.child)));assert.equal(new Set(rods.map(j=>j.child)).size,16,"every crank and rod turns by itself");assert(rods.every(j=>j.column>=0),"every crank and rod moves with the recording")
  }else{
    for(const s of["right","left"])for(const n of["shoulder yoke","wrist rotor"])assert(names.some(x=>x===`${s} ${n}`||x.startsWith(s)&&x.includes(n)),`${s} ${n} is drawn`);
    const turns=await page.evaluate(()=>arm.data.joints.filter(j=>j.name.endsWith("_turn")).map(j=>[j.name,j.child,j.column>=0]));assert.equal(turns.length,2,"both wrists turn");
    assert(await page.evaluate(()=>{const under=l=>arm.data.joints.filter(j=>j.parent===l).flatMap(j=>[j.child,...under(j.child)]);return arm.data.joints.filter(j=>j.name.endsWith("_turn")).every(j=>under(j.child).length>=4)}),"every finger hangs on the part that turns");
  }
  const scenes=await page.evaluate(()=>arm.data.scenes.map(s=>({title:s.title,ok:s.ok,end:(s.samples-1)*s.step})));assert(scenes.some(s=>!s.ok),"failures are shown too");
  for(const[i,s]of scenes.entries()){
    await page.locator("#list button").nth(i).click();assert.equal(await page.textContent("#title"),s.title+(s.ok?"":": fails"));
    const at=async t=>page.evaluate(t=>{arm.seek(t);const{F,prop,wires}=arm.state();return{drawn:arm.pixels(),links:Object.values(F).flat(2),prop:prop&&prop.flat(),wires:wires.flat(2)}},t),a=await at(0),b=await at(s.end*.45),c=await at(s.end);
    for(const v of[a,b,c]){assert(v.drawn>.02,s.title+" is drawn");assert([...v.links,...v.wires,...v.prop||[]].every(Number.isFinite),s.title+" has numbers everywhere")}
    assert([[a,b],[b,c],[a,c]].some(([p,q])=>p.links.some((v,k)=>Math.abs(v-q.links[k])>.005)),s.title+" moves")}
  await page.locator("#list button").first().click();await page.evaluate(()=>arm.seek(3.2));for(let k=0;k<3;k++)await page.click("#covers");for(let k=0;k<4;k++)await page.click("#side");for(let k=0;k<2;k++)await page.click("#near");
  await page.screenshot({path:path.join(shots,`${legs?"legs":"arm"}-${width}.png`)});await page.click("#play");await page.waitForTimeout(400);assert((await page.evaluate(()=>arm.where())).at>3.2,"plays on");
  assert.deepEqual(bad,[]);await context.close()}
(async()=>{const browser=await chromium.launch({executablePath:process.env.CHROME||undefined,args:["--use-gl=angle","--use-angle=swiftshader","--enable-unsafe-swiftshader"]});
  try{await look(browser,360,740,true);await look(browser,1280,800,false);console.log(path.basename(file)+" works at phone and desktop size.")}finally{await browser.close()}})().catch(e=>{console.error(e);process.exit(1)});
