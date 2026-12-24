"""Dimensioned front and side view with the height budget, drawn from the parameter set."""


def views(spec):
    h, t, l, a = spec["head"], spec["torso"], spec["legs"], spec["arm"]
    s, floor = 2.1, l["floor"]
    top = h["edge"]+h["height"]
    height = top-floor
    fx, sx, base = 235, 610, 40+(top+h["bow_height"]-floor)*s
    X, Y, Z = (lambda x: fx+s*x), (lambda y: sx-s*y), (lambda z: base-s*(z-floor))
    out = []
    add = lambda text: out.append(text)
    box = lambda x0, x1, z0, z1, c, r=0, f=X: add(f'<rect x="{min(f(x0), f(x1)):.1f}" y="{Z(z1):.1f}" width="{abs(f(x1)-f(x0)):.1f}" height="{s*(z1-z0):.1f}" rx="{r}" fill="{c}" stroke="#23211f"/>')
    label = lambda x, y, text, anchor="middle", size=13, c="#23211f": add(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" text-anchor="{anchor}" fill="{c}">{text}</text>')
    def tall(x, z0, z1, text, side=-1):
        add(f'<path d="M{x-5} {Z(z0):.1f}h10M{x-5} {Z(z1):.1f}h10M{x} {Z(z0):.1f}V{Z(z1):.1f}" stroke="#23211f" fill="none"/>')
        label(x+side*8, (Z(z0)+Z(z1))/2+4, text, "end" if side < 0 else "start")
    def wide(f, a_, b_, z, text, up=True):
        add(f'<path d="M{f(a_):.1f} {Z(z)-5:.1f}v10M{f(b_):.1f} {Z(z)-5:.1f}v10M{f(a_):.1f} {Z(z):.1f}H{f(b_):.1f}" stroke="#23211f" fill="none"/>')
        label((f(a_)+f(b_))/2, Z(z)+(-7 if up else 16), text)
    w, c, d = h["width"]/2, h["chamfer_width"], h["chamfer_depth"]
    pivot = w-h["overhang"]
    # Front
    box(-l["half_width"], l["half_width"], floor, t["bottom"], "#e6e0d5")
    box(-t["half_width"], t["half_width"], t["bottom"], t["top"], "#57545c", 5)
    box(-spec["neck"]["radius"], spec["neck"]["radius"], t["top"], h["edge"], "#8aa39b")
    for x in (-1, 1):
        box(x*pivot-a["radius"], x*pivot+a["radius"], -a["length"]-a["radius"], a["radius"], "#fffdf8", 14)
        box(x*w, x*(w+h["ear_out"]), h["edge"]+h["ear_up"]-h["ear_radius"], h["edge"]+h["ear_up"]+h["ear_radius"], "#fffdf8", 3)
        add(f'<circle cx="{X(x*pivot):.1f}" cy="{Z(0):.1f}" r="4" fill="#d95a16"/>')
    pts = [(-w+c, h["edge"]), (w-c, h["edge"]), (w, h["edge"]+d), (w, top), (-w, top), (-w, h["edge"]+d)]
    add(f'<polygon points="{" ".join(f"{X(x):.1f},{Z(z):.1f}" for x, z in pts)}" fill="#efcfa4" stroke="#23211f"/>')
    box(-h["bow_half_width"], h["bow_half_width"], top, top+h["bow_height"], "#d67476", 4)
    # Side, face to the right
    F = lambda y: sx+s*y
    box(-l["half_depth"], l["half_depth"], floor, t["bottom"], "#e6e0d5", 0, F)
    box(-t["half_depth"], t["half_depth"], t["bottom"], t["top"], "#57545c", 5, F)
    box(-spec["neck"]["radius"], spec["neck"]["radius"], t["top"], h["edge"], "#8aa39b", 0, F)
    box(-h["depth"]/2, h["depth"]/2, h["edge"], top, "#efcfa4", 0, F)
    add(f'<circle cx="{F(h["ear_forward"]):.1f}" cy="{Z(h["edge"]+h["ear_up"]):.1f}" r="{h["ear_radius"]*s:.1f}" fill="#fffdf8" stroke="#23211f"/>')
    box(*h["bow_y"], top, top+h["bow_height"], "#d67476", 3, F)
    box(-a["radius"], a["radius"], -a["length"]-a["radius"], a["radius"], "#fffdf8", 14, F)
    add(f'<circle cx="{F(0):.1f}" cy="{Z(0):.1f}" r="4" fill="#d95a16"/>')
    # Dimensions
    tall(52, floor, top, f"{height:g}")
    x = 90
    for z0, z1 in ((floor, t["bottom"]), (t["bottom"], t["top"]), (t["top"], h["edge"]), (h["edge"], top)):
        tall(x, z0, z1, f"{z1-z0:g}")
    tall(420, 0, h["edge"], f"{h['edge']:g}", 1)
    tall(420, -a["length"], 0, f"{a['length']:g} arm", 1)
    wide(X, -w, w, h["edge"]+60, f"{h['width']:g} head", True)
    wide(X, -pivot, pivot, floor-7, f"{2*pivot:g} between pivots", False)
    wide(F, -h["depth"]/2, h["depth"]/2, h["edge"]+68, f"{h['depth']:g} deep", True)
    wide(F, -t["half_depth"], t["half_depth"], floor-7, f"{2*t['half_depth']:g} torso depth", False)
    end = base+62
    label(fx, end, "Front", size=15), label(sx, end, "Side, face to the right", size=15)
    label(410, end+24, f"Height budget {height:g} mm without the bow: lower body {t['bottom']-floor:g}, torso {t['top']-t['bottom']:g}, neck {h['edge']-t['top']:g}, head {h['height']:g}. The bow adds {h['bow_height']:g}.")
    label(410, end+43, f"Orange dots are the shoulder pivots, {-floor:g} mm above the floor. The lower body is reserved space. Dimensions in mm.", c="#6b655d")
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 820 {end+58:.0f}" font-family="system-ui,sans-serif">'
            f'<rect width="820" height="{end+58:.0f}" fill="#fffdf8"/>{"".join(out)}</svg>\n')
