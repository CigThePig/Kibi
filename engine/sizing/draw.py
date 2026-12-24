"""Front views of configurations, side by side and to one scale. One unit in the picture is one millimetre."""
from math import cos, radians, sin
from xml.sax.saxutils import escape

from size import joints_of, servo_of, SERVOS

INK, SKIN, WHITE, RED, FRAME, SERVO = "#26262b", "#f0cfa3", "#f7f5ef", "#d4706c", "#e29a4e", "#4d74a8"
FONT = 'font-family="system-ui, sans-serif"'


def box(x, y, w, h, r, fill, extra=""):
    return f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{r:.1f}" fill="{fill}" {extra}/>'


def limb(points, width, colour):
    path = " ".join(f"{x:.1f},{y:.1f}" for x, y in points)
    return f'<polyline points="{path}" fill="none" stroke="{colour}" stroke-width="{width:.1f}" stroke-linecap="round" stroke-linejoin="round"/>'


def figure(r, cutout=False):
    """One Kibi standing on y = 0, with y pointing down the page. A cutout has no arms or servos, and a strip to pin arms to."""
    c, z = r["config"], r["heights"]
    w, _, h = r["sizes"]["head"]
    span, hips, legs = c["shoulder_span_mm"]/2, c["hip_spacing_mm"]/2, c["legs"]
    out, spots = [], []
    at = lambda place, x, y: spots.append((place, x, y))
    if legs == "stand":
        out += [box(-9, -z["hip"], 18, z["hip"]-6, 2, "#9a948a"), box(-50, -8, 100, 8, 3, "#9a948a")]
    else:
        for s in (-1, 1):
            out.append(limb([(s*hips, -z["hip"]+4), (s*hips, -z["ankle"])], 15, FRAME))
            out.append(box(s*hips-c["foot_mm"][1]/2, -z["ankle"], c["foot_mm"][1], z["ankle"], 6, RED))
            for place in ("knee", "ankle"):
                at(place, s*hips, -z[place])
        for s in (-1, 1) if legs != "linked" else ():
            at("hip", s*hips, -z["hip"]+8)
        if legs == "linked":
            at("hip", 0, -z["hip"]+8)
            out.append(box(-hips-7, -z["hip"], 2*hips+14, 24, 5, FRAME))
    out.append(box(-z["shoulder"]*.125, -z["chin"], z["shoulder"]*.25, 30, 2, "#55555c"))
    out.append(box(-span+9, -z["shoulder"]-9, 2*span-18, z["shoulder"]-z["hip"]+11, 8, INK))
    a = c["arm_mm"]/2
    up, fore = radians(62), radians(152)
    elbow = (-span-a*sin(up), -z["shoulder"]+a*cos(up))
    wave = [(-span, -z["shoulder"]), elbow, (elbow[0]-a*sin(fore), elbow[1]+a*cos(fore))]
    rest = [(span, -z["shoulder"]), (span+a*sin(.16), -z["shoulder"]+a*cos(.16)), (span+a*sin(.16), -z["shoulder"]+a*cos(.16)+a)]
    if cutout:
        out.append(limb([(-span, -z["shoulder"]), (span, -z["shoulder"])], 16, INK))
    for arm in () if cutout else (rest, wave):
        out += [limb(arm, 2*c["arm_radius_mm"], "#cfcac0"), limb(arm, 2*c["arm_radius_mm"]-2, WHITE)]
        at("shoulder", *arm[0])
        at("elbow", *arm[1])
    # Head: hair, face and bow.
    top = -z["crown"]
    out += [*(box(s*w/2-6, top+h*.42, 12, h*.36, 4, WHITE, 'stroke="#b5afa3" stroke-width=".5"') for s in (-1, 1)), box(-w/2, top, w, h, h*.3, INK),
            box(-w/2, top+h*.5, w, h*.5, 5, INK), box(-w*.36, top+h*.4, w*.72, h*.54, 5, SKIN)]
    for s in (-1, 1):
        x = s*w*.2
        out += [f'<ellipse cx="{x:.1f}" cy="{top+h*.62:.1f}" rx="{h*.055:.1f}" ry="{h*.115:.1f}" fill="{INK}"/>',
                f'<ellipse cx="{x:.1f}" cy="{top+h*.6:.1f}" rx="{h*.02:.1f}" ry="{h*.06:.1f}" fill="{WHITE}"/>',
                f'<circle cx="{s*w*.29:.1f}" cy="{top+h*.77:.1f}" r="{h*.03:.1f}" fill="{RED}" opacity=".6"/>',
                f'<path d="M0 {top-6:.1f} L{s*w*.32:.1f} {top-h*.2:.1f} V{top+2:.1f} Z" fill="{RED}"/>']
    out += [f'<path d="M{-h*.07:.1f} {top+h*.8:.1f} Q0 {top+h*.87:.1f} {h*.07:.1f} {top+h*.8:.1f}" fill="none" stroke="{INK}" stroke-width="1.6" stroke-linecap="round"/>',
            box(-6, top-10, 12, 10, 3, RED)]
    # Servos at their real size, one mark per place.
    biggest = {}
    for joint, (_, place) in joints_of(c).items():
        place = {"torso": "shoulder", "head": "head", "hand": "elbow"}.get(place, place)
        size = SERVOS[servo_of(c, joint)]["size_mm"]
        biggest[place] = max(biggest.get(place, size), size, key=lambda v: v[0]*v[1])
    for place, x, y in spots:
        if place in biggest and not cutout:
            sw, sl, _ = biggest[place]
            sw, sl = (sl, sw) if place == "hip" and legs == "linked" else (sw, sl)
            y = min(y, -sl/2-2)             # nothing hangs below the sole
            out.append(box(x-sw/2, y-sl/2, sw, sl, 2, SERVO, f'fill-opacity=".72" stroke="{WHITE}" stroke-width=".8"'))
    return "\n".join(out)


def svg(results):
    gap, left, floor = 235, 84, 24
    tall = max(max(r["config"]["height_mm"] for r in results)*1.09, 260)
    width, height = left+gap*len(results), tall+floor+62
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width:.0f} {height:.0f}" width="{width:.0f}mm" height="{height:.0f}mm" role="img">',
           f'<title>Front view of {escape("; ".join(r["name"] for r in results))}, to one scale</title>', box(0, 0, width, height, 0, "#ddd7cc"),
           f'<g transform="translate(0 {tall+floor:.1f})">']
    dashes = 'stroke-dasharray="3 4" opacity=".45"'
    for mark in sorted({0, 250, *(round(r["config"]["height_mm"]) for r in results)}):
        out.append(f'<line x1="62" x2="{width-12:.0f}" y1="{-mark}" y2="{-mark}" stroke="#26262b" stroke-width=".7" {dashes if mark else ""}/>'
                   f'<text x="56" y="{-mark+4}" {FONT} font-size="11" text-anchor="end" fill="{INK}">{mark} mm</text>')
    for i, r in enumerate(results):
        x = left+gap*(i+.5)
        low, high = (round(m, -1) for m in r["mass_g"])
        name, _, changes = r["name"].partition(", ")
        say = lambda y, size, text, more="": f'<text y="{y}" {FONT} font-size="{size}" text-anchor="middle" fill="{INK}" {more}>{escape(text)}</text>'
        out += [f'<g transform="translate({x:.0f} 0)">', figure(r), say(20, 15, name, 'font-weight="600"'), say(35, 11.5, f"{r['servo_count']} servos, {low:.0f} to {high:.0f} g"),
                say(50, 11.5, changes), "</g>"]
    return "\n".join(out+["</g></svg>"])+"\n"
