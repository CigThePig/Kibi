// Drive the finished offline review in a phone-sized and a desktop browser.
// node research/optimizer/check_review.cjs runs/full/Kibi-Turn.html [screenshot folder]
const {chromium} = require(process.env.PLAYWRIGHT || "playwright");
const assert = require("node:assert"), path = require("node:path"), {pathToFileURL} = require("node:url");
(async () => {
  const page_url = pathToFileURL(path.resolve(process.argv[2])).href, shots = process.argv[3];
  const browser = await chromium.launch(process.env.CHROME ? {executablePath: process.env.CHROME} : {});
  for (const [name, width, height] of [["phone", 360, 740], ["desktop", 1200, 900]]) {
    const context = await browser.newContext({viewport: {width, height}, deviceScaleFactor: 2, offline: true});
    const page = await context.newPage(), errors = [], requests = [];
    page.on("pageerror", e => errors.push(String(e)));
    page.on("console", m => m.type() === "error" && errors.push(m.text()));
    page.on("request", r => r.url() !== page_url && requests.push(r.url()));
    await page.goto(page_url);
    const text = id => page.locator("#" + id).innerText(), clock = async () => parseFloat(await text("clock"));
    assert(await page.locator("#live").isVisible(), "replay hidden");
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth), width, "sideways scroll");
    const small = await page.evaluate(() => [...document.querySelectorAll("main *")].filter(e => e.offsetParent && e.children.length === 0 && e.textContent.trim() && !e.closest("svg") && parseFloat(getComputedStyle(e).fontSize) < 13).length);
    assert.equal(small, 0, "text under 13 px");
    const low = await page.evaluate(() => [...document.querySelectorAll("button,select")].filter(e => e.getBoundingClientRect().height < 40).length);
    assert.equal(low, 0, "small touch target");
    if (shots) await page.screenshot({path: path.join(shots, name + ".png"), fullPage: true});
    // The tightest pose must show the reported minimum to the resolution of a frame.
    const value = s => parseFloat(s.replace("−", "-"));
    for (const i of [0, 1]) {
      await page.click("#tight" + i);
      assert(Math.abs(value(await text("now" + i)) - value(await text("min" + i))) < 0.02, "tightest pose differs from minimum");
    }
    await page.locator("#slider").evaluate(e => { e.value = 0; e.dispatchEvent(new Event("input")); });
    assert.equal(await clock(), 0);
    const still = await page.locator("#view1").evaluate(c => c.toDataURL());
    await page.click("#play");
    await page.waitForTimeout(500);
    assert(await clock() > 0, "play did not advance");
    await page.click("#play");
    const paused = await clock();
    await page.waitForTimeout(150);
    assert.equal(await clock(), paused, "pause did not hold");
    assert.notEqual(await page.locator("#view1").evaluate(c => c.toDataURL()), still, "scene did not move");
    const seen = new Set();
    for (const g of [0, 1]) for (const s of [0, 1]) for (const m of [0, 1]) {
      for (const [id, k] of [["gesture", g], ["source", s], ["mode", m]]) await page.locator(`#${id} button`).nth(k).click();
      seen.add(await text("min0") + await text("min1"));
      for (const id of ["gesture", "source", "mode"]) assert.equal(await page.locator(`#${id} button[aria-pressed=true]`).count(), 1);
    }
    assert(seen.size >= 7, "switches do not change the replay");
    const picks = await page.locator("#pick option").evaluateAll(o => o.map(e => e.value));
    for (const p of picks) { await page.selectOption("#pick", p); assert((await text("shape1")).length > 5); }
    await page.locator("#chart").click({position: {x: width === 360 ? 150 : 500, y: 60}});
    assert(await clock() > 0.2, "chart tap did not seek");
    await page.click("#turnview");
    if (shots) await page.locator("#live").screenshot({path: path.join(shots, name + "-behind.png")});
    assert.deepEqual(errors, []); assert.deepEqual(requests, []);
    await context.close();
  }
  const plain = await (await browser.newContext({javaScriptEnabled: false, viewport: {width: 360, height: 740}})).newPage();
  await plain.goto(page_url);
  assert(await plain.locator("#figure").isVisible() && await plain.locator("table").first().isVisible(), "no static fallback");
  assert(!await plain.locator("#live").isVisible());
  await browser.close();
  console.log("Review controls, phone layout, offline use and static fallback passed");
})().catch(e => { console.error(e); process.exit(1); });
