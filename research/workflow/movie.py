"""Script the same review diagram into a no-JavaScript fallback."""
from playwright.sync_api import sync_playwright
import subprocess,os,math
from pathlib import Path
with sync_playwright() as pw:
    browser=pw.chromium.launch(executable_path=os.environ.get('BROWSER'),args=['--no-sandbox'])
    page=browser.new_page(viewport={'width':360,'height':594},device_scale_factor=2)
    page.goto(Path('Kibi-Reach.html').resolve().as_uri())
    page.add_style_tag(content='main{min-height:594px;padding:16px} .bar,details,#fields {display:none} h1{font-size:23px} #status{font-size:14px} #worst{font-size:13px} #tag{margin-top:10px;color:#3a5951;font-size:13px} section b{font-size:18px}')
    page.evaluate("""document.querySelector('main').insertAdjacentHTML('beforeend','<div id="tag">Trial geometry only · 70 mm arm · 20 g load</div>')""")
    pr=subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','image2pipe','-framerate','24','-i','-','-pix_fmt','yuv420p','-c:v','libx264','-crf','17','-movflags','+faststart','out/Kibi-Reach.mp4'],stdin=subprocess.PIPE)
    for j,(h,d,title) in enumerate([(15,20,'Baseline · 15 mm / 20 mm'),(20,20,'Raise edge · 20 mm / 20 mm'),(22,18,'Reshape · 22 mm / 18 mm')]):
        page.evaluate("""s=>{document.querySelector('h1').textContent=s;el('top').textContent='EDGE / OVERHANG'}""", title)
        for i in range(63):
            a=round(120*(1-math.cos(math.pi*i/62))/2)
            page.evaluate("x=>setPose(...x)",[a,h,d])
            assert page.evaluate("document.getElementById('tag').getBoundingClientRect().bottom<=594")
            frame=page.screenshot()
            pr.stdin.write(frame)
            if i==62:
                for k in range(57):pr.stdin.write(frame)
    pr.stdin.close();assert pr.wait()==0
    browser.close()
