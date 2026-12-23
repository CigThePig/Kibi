"""Replay in a clean target with Python assertions on. No modification of archived outputs."""
from pathlib import Path
import argparse,subprocess,sys,time,json,shutil,os
root=Path(__file__).resolve().parent
parser=argparse.ArgumentParser()
parser.add_argument("target",type=Path,help="New directory for the results")
parser.add_argument("--full",action='store_true',help="Also require KiCad, ngspice and Chromium")
parser.add_argument("--video",action='store_true',help="With --full, also regenerate the MP4")
opt=parser.parse_args()
if opt.video and not opt.full:parser.error('--video requires --full')
if not __debug__ or os.environ.get("PYTHONOPTIMIZE"):parser.error("Run with assertions enabled.")
out=opt.target.resolve();out.mkdir(parents=True,exist_ok=False)
shutil.copy(root/'Kibi-Reach.html',out)
jobs=['ring','arm','search','thermal']
if opt.full: jobs+=['bare','board','supply','preview']
if opt.video: jobs+=['movie']
results={}
for name in jobs:
    t=time.monotonic()
    p=subprocess.run([sys.executable,str(root/(name+'.py'))],cwd=out,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    results[name]=dict(exit=p.returncode,seconds=round(time.monotonic()-t,3))
    (out/(name+'.log')).write_text(p.stdout)
    print(name,results[name],flush=True)
    if p.returncode:print(p.stdout[-800:])
(out/'run.json').write_text(json.dumps(results,indent=2))
if any(r['exit'] for r in results.values()):sys.exit(1)
for name in ['search','ring_result','arm_result','thermal']+(['supply','drc_summary','bare/drc_summary'] if opt.full else []):
    ref=json.loads((root/'out'/(name+'.json')).read_text())
    actual=json.loads((out/'out'/(name+'.json')).read_text())
    print(name, 'matches exactly' if actual==ref else 'DIFFERS from bundled JSON, inspect values and version')
