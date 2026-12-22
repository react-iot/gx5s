# Generates the OBD-II and J1939 pin maps: python3 tools/vehicle_connector_svgs.py docs/assets
# Mapping and notes are in docs/wiring.md. Same look as harness_pinout_svg.py.
import sys, math, html
W = 1140
BLUE, TEAL, IDLE = "#1877f2", "#0f8b8d", "#c9ced3"
# signal: (harness pin, fill, text colour)
SIG = {"VCC": (7, "#ffd400", "#222"), "GND": (1, "#111111", "#fff"), "CANH": (10, "#0a9d58", "#fff"), "CANL": (4, "#0a9d58", "#fff")}
OBD = {16: "VCC", 4: "GND", 6: "CANH", 14: "CANL"}
J1939 = {"B": "VCC", "A": "GND", "C": "CANH", "D": "CANL"}
assert sorted(OBD.values()) == sorted(J1939.values()) == sorted(SIG)  # every connector maps all four wires once

def page(h, title, sub, desc, body):
    return f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {h}" width="{W}" height="{h}" font-family="Helvetica, Arial, sans-serif" role="img" aria-labelledby="t d">
<title id="t">GX5s {html.escape(title)}</title>
<desc id="d">{html.escape(desc)}</desc>
<rect width="{W}" height="{h}" fill="#fff"/>
<rect x="40" y="36" width="330" height="76" rx="14" fill="{TEAL}"/>
<text x="205" y="92" font-size="56" font-weight="800" fill="#fff" text-anchor="middle">GX5s</text>
<text x="392" y="70" font-size="28" font-weight="700" fill="#222">{html.escape(title)}</text>
<text x="392" y="100" font-size="18" fill="#666">{html.escape(sub)}</text>
<rect x="40" y="126" width="{W - 80}" height="46" rx="8" fill="#fff4cc" stroke="#d98a00" stroke-width="2"/>
<path d="M72 136 L88 163 L56 163 Z" fill="#d98a00"/><rect x="70.5" y="144" width="3" height="10" fill="#fff"/><circle cx="72" cy="158.5" r="1.8" fill="#fff"/>
<text x="102" y="155" font-size="18" fill="#5c3b00"><tspan font-weight="800">WARNING</tspan>  Always check the pin assignment before connecting. The wrong voltage on a pin may cause damage.</text>
''' + "\n".join(body) + "\n</svg>\n"

def obd():
    o, cw, ch, LEN, PW, TUCK = [], 92, 84, (48, 110, 130), 38, 24
    fx, fy = (W - cw * 8) / 2, 200 + sum(LEN) + 30
    x0, x1, y0, y1 = fx - 14, fx + cw * 8 + 14, fy - 10, fy + ch * 2 + 10
    # trapezoid body: the row with pins 1-8 is the wide one
    o.append(f'<path d="M{x0} {y0} L{x1} {y0} L{x1 - 46} {y1} L{x0 + 46} {y1} Z" fill="#1d1d1f" stroke="#1d1d1f" stroke-width="20" stroke-linejoin="round"/>')
    for ri in (0, 1):
        for ci in range(8):
            n = ci + 1 + ri * 8
            cx, cy = fx + ci * cw + (0 if ri == 0 else (ci - 3.5) * -8), fy + ri * ch   # lower row pulled in to follow the taper
            sig = OBD.get(n)
            hp, fill, fg = SIG[sig] if sig else (None, IDLE, "#444")
            o.append(f'<rect x="{cx + 6}" y="{cy + 5}" width="{cw - 12}" height="{ch - 10}" rx="9" fill="{fill}" stroke="#fff" stroke-width="1.5"/>'
                     f'<text x="{cx + cw/2}" y="{cy + (39 if sig else 51)}" font-size="27" font-weight="800" fill="{fg}" text-anchor="middle">{n}</text>'
                     + (f'<text x="{cx + cw/2}" y="{cy + 63}" font-size="16" font-weight="600" fill="{fg}" text-anchor="middle">{sig}</text>' if sig else ""))
            if not sig: continue
            d, px = (-1, cx + cw / 2) if ri == 0 else (1, cx + cw / 2)
            pos, segs = (y0 - 22 if ri == 0 else y1 + 22), []
            for (text, f, g), ln in zip(((str(n), BLUE, "#fff"), (sig, fill, fg), (f"Harness {hp}", TEAL, "#fff")), LEN):
                segs.append((pos, ln, text, f, g)); pos += d * ln
            for j, (p0, ln, text, f, g) in reversed(list(enumerate(segs))):   # joined: each tucks under the one before
                ya, yb = sorted((p0 - d * (TUCK if j else 0), p0 + d * ln))
                o.append(f'<rect x="{px - PW/2}" y="{ya}" width="{PW}" height="{yb - ya}" rx="{PW/2}" fill="{f}" stroke="#fff" stroke-width="2.5"/>'
                         f'<text transform="translate({px - 6} {p0 + d * ln / 2 + (d * 4 if j else 0)}) rotate(90)" font-size="16" font-weight="600" fill="{g}" text-anchor="middle">{text}</text>')
    for d, edge in ((-1, y0 - 22), (1, y1 + 22)):
        pos = edge
        for name, ln in zip(("OBD-II PIN", "SIGNAL", "HARNESS PIN"), LEN):
            o.append(f'<text x="{fx - 40}" y="{pos + d * ln / 2 + 5}" font-size="13" font-weight="700" fill="#888" text-anchor="end">{name}</text>'); pos += d * ln
    o.append(f'<text x="{x1 + 30}" y="{fy + ch - 12}" font-size="19" font-weight="700" fill="#222">Vehicle socket,</text>'
             f'<text x="{x1 + 30}" y="{fy + ch + 12}" font-size="19" font-weight="700" fill="#222">front view</text>'
             f'<text x="{x1 + 30}" y="{fy + ch + 36}" font-size="14" fill="#666">wide row up</text>'
             f'<text x="{x0 - 30}" y="{fy + ch - 2}" font-size="14" fill="#666" text-anchor="end">grey pins:</text>'
             f'<text x="{x0 - 30}" y="{fy + ch + 18}" font-size="14" fill="#666" text-anchor="end">not connected</text>')
    return page(y1 + 22 + sum(LEN) + 40, "OBD-II Connector Pin Map", "SAE J1962, 16 pin · to the GX5s harness connector",
                "OBD-II vehicle socket seen from the front: pin 16 to harness 7 VCC, pin 4 to harness 1 GND, pin 6 to harness 10 CANH, pin 14 to harness 4 CANL.", o)

def j1939():
    o, cx, cy, R = [], 400, 470, 150
    # face as drawn in the PEAK PCAN-Cable J1939 datasheet: A centre, B at 9 o'clock, then clockwise; C and J sit further in
    POS = {"A": (0, 0), "B": (180, 1.0), "C": (135, 0.70), "D": (90, 1.0), "E": (45, 1.0), "F": (0, 1.0), "G": (-45, 1.0), "H": (-90, 1.0), "J": (-135, 0.70)}
    o.append(f'<circle cx="{cx}" cy="{cy}" r="{R + 86}" fill="#1d1d1f"/><circle cx="{cx}" cy="{cy}" r="{R + 52}" fill="#3a3a3c"/><circle cx="{cx}" cy="{cy}" r="{R + 46}" fill="#f1f2f4"/>')
    for a in (90, -30, 210):   # three keys: 12, 4 and 8 o'clock
        o.append(f'<circle cx="{cx + (R + 52) * math.cos(math.radians(a)):.1f}" cy="{cy - (R + 52) * math.sin(math.radians(a)):.1f}" r="13" fill="#3a3a3c"/>')
    for k, (a, f) in POS.items():
        x, y = cx + R * f * math.cos(math.radians(a)), cy - R * f * math.sin(math.radians(a))
        sig = J1939.get(k); _, fill, fg = SIG[sig] if sig else (None, IDLE, "#444")
        r = 26 if k in "CJ" else 34
        o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r}" fill="{fill}" stroke="#fff" stroke-width="2"/>'
                 f'<text x="{x:.1f}" y="{y + 9:.1f}" font-size="26" font-weight="800" fill="{fg}" text-anchor="middle">{k}</text>')
    o.append(f'<text x="{cx}" y="{cy + R + 126}" font-size="19" font-weight="700" fill="#222" text-anchor="middle">Cable plug, mating face</text>'
             f'<text x="{cx}" y="{cy + R + 150}" font-size="14" fill="#666" text-anchor="middle">the vehicle socket is the mirror image · grey pins: not connected</text>')
    tx, ty = 720, cy - 132
    for name, x in (("J1939 PIN", tx), ("SIGNAL", tx + 96), ("HARNESS PIN", tx + 186)):
        o.append(f'<text x="{x}" y="{ty - 34}" font-size="13" font-weight="700" fill="#888">{name}</text>')
    for i, (k, sig) in enumerate(J1939.items()):
        hp, fill, fg = SIG[sig]; y = ty + i * 66
        for x, w, text, f, g in reversed(((tx, 70, k, BLUE, "#fff"), (tx + 46, 140, sig, fill, fg), (tx + 162, 160, f"Harness {hp}", TEAL, "#fff"))):
            o.append(f'<rect x="{x}" y="{y - 20}" width="{w}" height="40" rx="20" fill="{f}" stroke="#fff" stroke-width="2.5"/>'
                     f'<text x="{x + w/2 + (0 if x == tx else 10)}" y="{y + 6}" font-size="17" font-weight="600" fill="{g}" text-anchor="middle">{text}</text>')
    return page(cy + R + 190, "J1939 Connector Pin Map", "9 pin Deutsch HD10 (SAE J1939-13) · to the GX5s harness connector",
                "J1939 9 pin Deutsch cable plug seen from its mating face: B to harness 7 VCC, A to harness 1 GND, C to harness 10 CANH, D to harness 4 CANL.", o)

for name, fn in (("gx5s-obd2-pinout.svg", obd), ("gx5s-j1939-pinout.svg", j1939)):
    open(f"{sys.argv[1]}/{name}", "w").write(fn())
