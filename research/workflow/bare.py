"""Minimal synthetic DRC observer test. No schematic, pads or functional circuit."""
import json,subprocess,pathlib
out=pathlib.Path("out/bare")
out.mkdir(parents=True, exist_ok=True)
def check(name,end):
    b=out/(name+".kicad_pcb")
    b.write_text(f'''(kicad_pcb (version 20240108) (generator "kibi")
(general (thickness 1.6))
(layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
(net 0 "") (net 1 "A") (net 2 "B")
(gr_rect (start 0 0) (end 20 20) (stroke(width 0.05)(type default)) (fill none)(layer "Edge.Cuts"))
(segment (start 4 10) (end 16 10) (width 0.3) (layer "F.Cu") (net 1))
(segment (start 10 4) (end 10 {end}) (width 0.3) (layer "F.Cu") (net 2))
)''')
    path=b.with_suffix(".json")
    p=subprocess.run(["kicad-cli","pcb","drc","--format","json","--exit-code-violations","-o",str(path),str(b)])
    types=[e['type'] for e in json.loads(path.read_text())['violations']]
    print(name,p.returncode,types)
    return dict(exit=p.returncode,types=types)
results={'version':subprocess.check_output(['kicad-cli','version'],text=True).strip(),'separate':check('separate',8),'cross':check('cross',16)}
# Reproduce the unanchored trace test and record the result.
(out/'drc_summary.json').write_text(json.dumps(results,indent=2))
