"""Regenerate the synthetic wave close-up with the standard library."""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import calibrate
import sweep


def chart():
    model = calibrate.fit(calibrate.read_trace(HERE / "calibration.csv"))
    wave = calibrate.read_trace(HERE / "wave.csv")
    predicted = model.predict(wave.command, wave.angle[0])

    def x(t):
        return 72 + (t-0.36)*3712.5

    def y(a):
        return 310 - (a-120)*53

    out = ['''<svg xmlns="http://www.w3.org/2000/svg" width="720" height="416" viewBox="0 0 720 416"
font-family="system-ui, sans-serif" font-size="18" fill="#173a38">
<title>Brief overshoot in a synthetic shoulder trace</title>
<desc>Near 0.44 seconds the synthetic angle rises above the angle for first contact with the 22 mm head edge. The prediction stays below it.</desc>
<rect width="720" height="416" rx="16" fill="#f9f8f3"/>
<text x="24" y="34" font-weight="700" font-size="22">Synthetic wave · close-up</text>
<path d="M376 27h26" stroke="#006e68" stroke-width="5"/>
<text x="412" y="34">Prediction</text>
<path d="M531 27h26" stroke="#9f4024" stroke-width="5"/>
<text x="567" y="34">Test input</text>''']
    for angle in range(120, 125):
        out.append(f'<text x="60" y="{y(angle)+6}" text-anchor="end">{angle}°</text>')
        out.append(f'<path d="M72 {y(angle)}h594" stroke="#ccd5d0"/>')
    for edge, label in [(22, "22 mm edge"), (23, "23 mm edge")]:
        line = y(sweep.angle_at(edge, 18, 0))
        out.append(f'<path d="M72 {line:.2f}h594" stroke="#6d4d39" stroke-dasharray="5 5"/>')
        out.append(f'<text x="660" y="{line-7:.2f}" text-anchor="end">Contact · {label}</text>')
    for values, color, dash in [(wave.angle, "#9f4024", "none"), (predicted, "#006e68", "10 6")]:
        points = " ".join(f"{x(t):.2f},{y(a):.2f}" for t, a in zip(wave.time, values) if 0.36 <= t <= 0.52)
        out.append(f'<polyline points="{points}" stroke="{color}" stroke-dasharray="{dash}" stroke-width="4" fill="none"/>')
    for i in range(36, 53, 4):
        out.append(f'<text x="{x(i/100):.2f}" y="360" text-anchor="middle">{i/100:.2f}</text>')
    out.append('<text x="369" y="394" text-anchor="middle">Time (seconds)</text></svg>')
    return "\n".join(out)+"\n"


if __name__ == "__main__":
    (HERE / "wave.svg").write_text(chart(), encoding="utf-8")
