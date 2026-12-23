"""Minimal synthetic DRC observer test. No schematic or functional circuit."""
import json,subprocess,pathlib
out=pathlib.Path("out")
out.mkdir(exist_ok=True)
def check(name,end):
    b=out/(name+".kicad_pcb")
    b.write_text(f'''(kicad_pcb (version 20240108) (generator "kibi")
(general (thickness 1.6))
(layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
(net 0 "") (net 1 "A") (net 2 "B")
(gr_rect (start 0 0) (end 20 20) (stroke(width 0.05)(type default)) (fill none)(layer "Edge.Cuts"))
(footprint "p" (layer "F.Cu") (at 4 10) (pad "1" smd circle (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "A")) (pad "2" smd circle (at 12 0) (size 1 1) (layers "F.Cu") (net 1 "A")) (pad "3" smd circle (at 6 -6) (size 1 1) (layers "F.Cu") (net 2 "B")) (pad "4" smd circle (at 6 {end-10}) (size 1 1) (layers "F.Cu") (net 2 "B")))
(segment (start 4 10) (end 16 10) (width 0.3) (layer "F.Cu") (net 1))
(segment (start 10 4) (end 10 {end}) (width 0.3) (layer "F.Cu") (net 2))
)''')
    path=b.with_suffix(".json")
    p=subprocess.run(["kicad-cli","pcb","drc","--format","json","--severity-error","--exit-code-violations","-o",str(path),str(b)])
    types=[e['type'] for e in json.loads(path.read_text())['violations']]
    print(name,p.returncode,types)
    return dict(exit=p.returncode,types=types)
results={'version':subprocess.check_output(['kicad-cli','version'],text=True).strip(),'separate':check('separate',8),'cross':check('cross',16)}
assert results['separate']['exit']==0 and results['cross']['exit']!=0 and 'tracks_crossing' in results['cross']['types']
(out/'drc_summary.json').write_text(json.dumps(results,indent=2))
