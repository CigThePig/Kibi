"""Render the held pose from above. Both arms are projected into plan view."""
from math import cos, radians, sin


def plan(spec, span, links, cup, tray, solve):
    a, b = links
    radius = cup["diameter_mm"]/2
    pad = spec["arm"]["radius"]
    torso = spec["torso"]
    y, down = cup["end_mm"], cup["down_mm"]
    low, high = spec["limits"]["side"]
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 720 452" font-family="sans-serif" text-anchor="middle" fill="#1b353e">',
           '<rect width="720" height="452" fill="#f5f5ef" rx="15"/>',
           '<text text-anchor="middle" x="360" y="31" font-size="21" font-weight="bold">Cup Test · full extension from above</text>',
           f'<text text-anchor="middle" x="360" y="55" font-size="16">Shoulders {span:.1f} mm apart · arms {a+b:.0f} mm · cup {y} mm forward</text>']
    for cx, width, label in [(180, 2*(radius+pad), "Direct contact"), (540, tray["grip_span_mm"], "Cradle")]:
        front, side, flex = solve(a, b, (width-span)/2, y, down)
        color = "#b24026" if not low <= side <= high else "#116a60"
        svg.append(f'<g transform="translate({cx},158) scale(1.95)" stroke-linejoin="round">')
        w, d = torso["half_width"], torso["half_depth"]
        svg.append(f'<rect x="{-w}" y="{-d}" width="{2*w}" height="{2*d}" fill="#d6dddf" rx="4"/>')
        svg.append('<text text-anchor="middle" y="3" font-size="9">Torso</text>')
        if width == tray["grip_span_mm"]:
            svg.append(f'<path d="M{-width/2} {y}h{width}" stroke="#9ab0ae" stroke-width="8"/>')
        svg.append(f'<circle cy="{y}" r="{radius}" fill="white" stroke="#375565" stroke-width="1.5"/>')
        svg.append(f'<text text-anchor="middle" y="{y+3}" font-size="9">{2*radius:g} mm</text>')
        for sign in (-1, 1):
            x0 = sign*span/2
            x1 = x0 + sign*a*sin(radians(side))
            y1 = a*cos(radians(side))*sin(radians(front))
            x2 = sign*width/2
            svg.append(f'<path d="M{x0:.2f} 0 L{x1:.2f} {y1:.2f} L{x2} {y}" stroke="{color}" stroke-width="5" fill="none"/>')
            for x, y0, r in [(x0, 0, 6), (x1, y1, 4), (x2, y, pad)]:
                svg.append(f'<circle cx="{x:.2f}" cy="{y0:.2f}" r="{r}" fill="{color}"/>')
            svg.append(f'<circle cx="{x1:.2f}" cy="{y1:.2f}" r="1.8" fill="#fff"/>')
        svg.extend(['</g>', f'<text text-anchor="middle" x="{cx}" y="94" font-size="20" font-weight="bold">{label} · {width:g} mm</text>',
                    f'<text text-anchor="middle" x="{cx}" y="418" font-size="18" fill="{color}" font-weight="bold">Side angle {side:+.1f}°</text>'])
    svg.extend([f'<text text-anchor="middle" x="360" y="442" font-size="15">B2 allows {low}° to +{high}° · negative means inward</text>', '</svg>'])
    return "\n".join(svg)+"\n"
