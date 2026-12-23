import os
from playwright.sync_api import sync_playwright
import json
from pathlib import Path
out=Path('out')
with sync_playwright() as pw:
    browser=pw.chromium.launch(executable_path=os.environ.get('BROWSER'),args=['--no-sandbox'])
    page=browser.new_page(has_touch=True,is_mobile=True)
    issues=[];page.on('pageerror',lambda e:issues.append(str(e)))
    data=json.loads((out/'arm_result.json').read_text())
    for width in (320,390,430):
        page.set_viewport_size(dict(width=width,height=844))
        page.goto(Path("Kibi-Reach.html").resolve().as_uri())
        assert page.evaluate("document.body.scrollWidth<=innerWidth")
        print(width,page.locator('#status').inner_text())
        if width==390:page.screenshot(path='out/base.png',full_page=True)
        page.tap('#lift')
        assert 'Clear' in page.inner_text('#status')
        if width==390:page.screenshot(path='out/lift.png',full_page=True)
        page.tap('#fit');assert '1.19 mm gap' in page.inner_text('#worst')
        if width==390:page.screenshot(path='out/fit.png',full_page=True)
        for case in data['head']:
            page.evaluate("x=>setPose(120,x.height,x.overhang)",case)
            assert float(page.inner_text('#limit')[:-1])==round(case['first_contact_deg'],1)
        page.tap('#base')
        assert 'Overlap' in page.inner_text('#status')
    assert not issues,issues
    print(browser.version);browser.close()
