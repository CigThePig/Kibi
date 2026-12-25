"""Reproduce PR 1 under its own assumptions, twice: with its code, and with this study's distance kernel."""
import numpy as np

import design as dm
import gaps as g
import moves as mv

SAVED = {"uncut": {"wave": -1.09, "double_wave": -1.31}, "cut": {"wave": 1.91, "double_wave": 1.67}}


def reproduce():
    study_mod, motion, search = mv.optimizer()
    study, waves = mv.known_waves()
    designs = {"uncut": dict(edge_mm=25, overhang_mm=18, relief_mm=0), "cut": dict(edge_mm=25, overhang_mm=18, relief_mm=4)}
    dims = search.dimension_cases(study)
    out = {}
    for name, gesture in waves.items():
        cases, index, arms, yaws = search.motion_table(gesture, study, [0])
        theirs = search.score(study, gesture, list(designs.values()), [0], workers=1)
        for k, (label, d) in enumerate(designs.items()):
            best = (np.inf, None)
            for v in dims:
                relief = max(0, d["relief_mm"]-v["shallow"])
                w, dp, h = study.size
                pivot = w/2-(d["overhang_mm"]+v["overhang"])
                head = g.prism(dm.head_section(dict(width=w, edge=d["edge_mm"]+v["edge"], height=h, chamfer_width=2*relief, chamfer_depth=relief)), "y", -dp/2, dp/2)
                arm = g.capsule((0, 0, 0), (0, 0, -study.length), study.radius+v["radius"])
                cover = g.ball((0, 0, 0), study.cover)
                q = np.zeros((arms.size, 5))
                q[:, 0], q[:, 2] = yaws.ravel(), arms.ravel()
                f = dm.frames(q, pivot)
                for part, shape in (("arm", arm), ("cover", cover)):
                    value = g.measure(head, shape, *f["head"], *f["right_arm"])
                    i = int(value.argmin())
                    if value[i] < best[0]:
                        best = (float(value[i]), dict(pair=f"head-{part}", dimensions=v["name"], arm_deg=float(q[i, 2]), yaw_deg=float(q[i, 0])))
            block = theirs["frames"][k, 0][..., [search.km.PAIRS.index(p) for p in search.km.BARE]]
            bound = theirs["gaps"][k, 0][..., [search.km.PAIRS.index(p) for p in search.km.BARE]]
            out.setdefault(label, {})[name] = dict(pr1_code_sampled_mm=float(block.min()), pr1_code_all_time_mm=float(bound.min()), this_kernel_sampled_mm=best[0],
                                                   saved_mm=SAVED[label][name], difference_mm=abs(best[0]-float(block.min())), **best[1])
    return out
