"""Render the README figure with standard Python. Redirect stdout to a file."""
import sweep


def chart():
    def x(error):
        return 70 + error * 180

    def y(value):
        return 310 - 95 * value

    lines = ['''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 680 424" width="680" height="424"
     font-family="system-ui, sans-serif" font-size="19" fill="#173a38">
<title>Shoulder clearance as the arm rises above its target</title>
<desc>Raising the underside of the head by one millimetre extends the extra rotation available at a one millimetre gap from 0.40 to 2.18 degrees.</desc>
<rect width="680" height="424" rx="16" fill="#f9f8f3"/>
<text x="24" y="35" font-size="23" font-weight="700">Arm clearance (mm)</text>
<rect x="70" y="82" width="540" height="133" fill="#e1efe7"/>
<rect x="70" y="310" width="540" height="43" fill="#f9dfd6"/>''']
    for tick in (0, 1, 2):
        lines.append(f'<text x="52" y="{y(tick)+6}" text-anchor="end">{tick}</text>')
        lines.append(f'<path d="M70 {y(tick)}h540" stroke="#77908a" stroke-dasharray="5 4"/>')
    for e in sweep.ERRORS:
        lines.append(f'<text x="{x(e)}" y="377" text-anchor="middle">{e}°</text>')
    lines.append('<text x="340" y="408" text-anchor="middle">Extra raise above 120°</text>')
    for pair, color, label_x in [(sweep.TRIAL, "#99502d", 306), (sweep.RAISED, "#006e68", 479)]:
        lines.append(f'<g fill="{color}">')
        lines.append(f'<path d="M{label_x} 28h26" stroke="{color}" stroke-width="5"/>')
        lines.append(f'<text x="{label_x+34}" y="35">{pair[0]} / {pair[1]} mm</text>')
        points = " ".join(f"{x(i/20):.2f},{y(sweep.gap(*pair, i/20)):.2f}" for i in range(61))
        lines.append(f'<polyline points="{points}" stroke="{color}" stroke-width="4" fill="none"/>')
        limit = sweep.angle_at(*pair, sweep.MIN_GAP) - sweep.TARGET
        lines.append(f'<circle cx="{x(limit):.2f}" cy="215" r="7" stroke="white" stroke-width="2"/>')
        lines.append(f'<text x="{x(limit)-5:.2f}" y="246" text-anchor="end" font-weight="700">{limit:.2f}°</text>')
        lines.append('</g>')
    lines.append('<text x="598" y="114" text-anchor="end">≥ 1 mm</text>')
    lines.append('<text x="82" y="339" fill="#883c25">Overlap</text></svg>')
    return "\n".join(lines)


if __name__ == "__main__":
    print(chart())
