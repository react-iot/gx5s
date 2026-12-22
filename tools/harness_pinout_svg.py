# Generates docs/assets/gx5s-harness-pinout.svg: python3 tools/harness_pinout_svg.py docs/assets/gx5s-harness-pinout.svg
# The notes that go with it are in docs/wiring.md.
import sys, html
W, H = 1140, 1040
C = dict(pin="#1877f2", gnd="#111111", pwr="#e02020", can="#0a9d58", uart="#7a7a7a", i2c="#e61fbf",
         sys="#6b3fd4", volt="#f39200", mcu="#3b8fb5", wire="#0f8b8d", note="#8a5a00")
def tw(s, fs): return len(s) * fs * 0.57 + 24
out = []
def pill(x, y, text, fill, fs=18, h=34, fg="#fff", anchor="l"):
    w = tw(text, fs)
    if anchor == "r": x -= w
    out.append(f'<rect x="{x:.0f}" y="{y - h/2:.0f}" width="{w:.0f}" height="{h}" rx="{h/2}" fill="{fill}"/>'
               f'<text x="{x + w/2:.0f}" y="{y + fs*0.35:.0f}" font-size="{fs}" fill="{fg}" text-anchor="middle" font-weight="600">{html.escape(text)}</text>')
    return w
# pin, net, kind, function, voltage, mcu, wiring
L = [(1, "GND", "gnd", "Supply return", "0 V", None, "Vehicle ground · OBD-II 4 / 5"),
     (2, "GND", "gnd", "Signal / 5 V ground", "0 V", None, "Ground for external device"),
     (3, "INT", "sys", "Wake input, high = wake", "3.3 V", "IO26", "Unused by firmware"),
     (4, "CANL", "can", "CAN 2.0B low", "−4 … +16 V max", "U4", "OBD-II 14"),
     (5, "RX", "uart", "UART", "3.3 V", "IO21", "External device serial *"),
     (6, "SCL", "i2c", "I2C clock", "3.3 V", "IO27", "External I2C device")]
R = [(7, "VCC", "pwr", "Supply in", "9–36 V", None, "Battery + · OBD-II 16"),
     (8, "5V0", "pwr", "5 V rail", "5 V", None, "Power for external device"),
     (9, "ACC", "sys", "Ignition sense, high = on", "0–36 V", "IO34", "Ignition / ACC switched +"),
     (10, "CANH", "can", "CAN 2.0B high", "−4 … +16 V max", "U4", "OBD-II 6"),
     (11, "TX", "uart", "UART", "3.3 V", "IO19", "External device serial *"),
     (12, "SDA", "i2c", "I2C data", "3.3 V", "IO14", "External I2C device")]
SILK = {1: "GND", 2: "GND", 3: "INT", 4: "CANL", 5: "RX", 6: "SCL", 7: "VCC", 8: "5V0", 9: "ACC", 10: "CANH", 11: "TX", 12: "SDA"}
PIN = {n: (net, kind, fn, v, mcu, wire) for n, net, kind, fn, v, mcu, wire in L + R}
# voltage colour by level: 3.3 V orange, 5 V red, vehicle voltage (up to 36 V) yellow
VCOL = [("3.3 V logic", "#f39200", "#fff"), ("5 V", "#e02020", "#fff"), ("Vehicle, up to 36 V", "#ffd400", "#222"),
        ("CAN bus", "#5b6770", "#fff"), ("Ground", "#111111", "#fff")]
def VOLT(v):
    i = 0 if v.startswith("3.3") else 1 if v == "5 V" else 2 if "36" in v else 3 if "16" in v else 4
    return VCOL[i][1], VCOL[i][2]
def SIG(n):  # signal colour: vehicle-voltage pins take the voltage colour
    net, kind, _, v, *_ = PIN[n]
    return VOLT(v) if "36" in v else (C[kind], "#fff")
# warning banner: icon and words, not colour alone
out.append(f'<rect x="40" y="126" width="{W - 80}" height="46" rx="8" fill="#fff4cc" stroke="#d98a00" stroke-width="2"/>'
           f'<path d="M72 136 L88 163 L56 163 Z" fill="#d98a00"/><rect x="70.5" y="144" width="3" height="10" fill="#fff"/><circle cx="72" cy="158.5" r="1.8" fill="#fff"/>'
           f'<text x="102" y="155" font-size="18" fill="#5c3b00"><tspan font-weight="800">WARNING</tspan>  Always check the pin assignment before connecting. The wrong voltage on a pin may cause damage.</text>')
# ── the connector: cable plug seen from the wire side, latch up; labels run up from the top row, down from the bottom row ──
cw, ch = 112, 84
LEN = (48, 124, 100)   # pin, signal, voltage
TUCK, PW = 24, 38
stack = sum(LEN) + 30
fx, fy = (W - cw * 6) / 2, 150 + stack + 30
out.append(f'<text x="{fx - 12}" y="{fy - 34}" font-size="20" font-weight="700" fill="#222">Cable plug, wire side</text>'
           f'<text x="{fx - 12}" y="{fy + ch*2 + 44}" font-size="15" fill="#666">where the wires go in · latch up ·</text>'
           f'<text x="{fx - 12}" y="{fy + ch*2 + 64}" font-size="15" fill="#666">same order as looking into the board socket</text>' if False else '')
out.append(f'<rect x="{W/2 - 40}" y="{fy - 26}" width="80" height="20" rx="3" fill="#1d1d1f"/>'
           f'<rect x="{fx - 12}" y="{fy - 8}" width="{cw*6 + 24}" height="{ch*2 + 16}" rx="12" fill="#1d1d1f"/>')
for ri, row in enumerate(([12, 11, 10, 9, 8, 7], [6, 5, 4, 3, 2, 1])):
    for ci, n in enumerate(row):
        x0, y0 = fx + ci * cw, fy + ri * ch
        net, kind, fn, v, mcu, wire = PIN[n]
        sf, sfg = SIG(n)
        out.append(f'<rect x="{x0 + 4}" y="{y0 + 4}" width="{cw - 8}" height="{ch - 8}" rx="9" fill="{sf}" stroke="#fff" stroke-width="1.5"/>'
                   f'<text x="{x0 + cw/2}" y="{y0 + 39}" font-size="27" font-weight="800" fill="{sfg}" text-anchor="middle">{n}</text>'
                   f'<text x="{x0 + cw/2}" y="{y0 + 63}" font-size="16" font-weight="600" fill="{sfg}" text-anchor="middle">{SILK[n]}</text>')
        vf, vfg = VOLT(v)
        parts = [(str(n), C["pin"], "#fff"), (net, sf, sfg)] + ([(v, vf, vfg)] if v not in ("0 V", "5 V") and kind != "can" else [])  # ground, 5V0 and CAN: no voltage label
        d = -1 if ri == 0 else 1                      # up from the top row, down from the bottom row
        px, edge = x0 + cw / 2, (fy - 20 if ri == 0 else fy + ch * 2 + 20)
        pos, segs = edge, []
        for (text, fill, fg), ln in zip(parts, LEN):
            segs.append((pos, ln, text, fill, fg)); pos += d * ln
        for j, (p0, ln, text, fill, fg) in reversed(list(enumerate(segs))):  # joined: each tucks under the one before
            t = TUCK if j else 0
            ya, yb = sorted((p0 - d * t, p0 + d * ln))
            mid = p0 + d * ln / 2 + (d * 4 if j else 0)
            out.append(f'<rect x="{px - PW/2}" y="{ya}" width="{PW}" height="{yb - ya}" rx="{PW/2}" fill="{fill}" stroke="#fff" stroke-width="2.5"/>'
                       f'<text transform="translate({px - 6} {mid}) rotate(90)" font-size="16" font-weight="600" fill="{fg}" text-anchor="middle">{html.escape(text)}</text>')
out.append(f'<text x="{fx + cw*6 + 30}" y="{fy + ch - 12}" font-size="19" font-weight="700" fill="#222">Connector,</text>'
           f'<text x="{fx + cw*6 + 30}" y="{fy + ch + 12}" font-size="19" font-weight="700" fill="#222">board side</text>'
           f'<text x="{fx + cw*6 + 30}" y="{fy + ch + 36}" font-size="14" fill="#666">latch up,</text>'
           f'<text x="{fx + cw*6 + 30}" y="{fy + ch + 54}" font-size="14" fill="#666">looking at connector</text>'
           f'<text x="{fx - 30}" y="{fy + ch - 12}" font-size="14" fill="#666" text-anchor="end">looking into the</text>'
           f'<text x="{fx - 30}" y="{fy + ch + 8}" font-size="14" fill="#666" text-anchor="end">board socket; same as</text>'
           f'<text x="{fx - 30}" y="{fy + ch + 28}" font-size="14" fill="#666" text-anchor="end">cable plug, wire side</text>')
# what each segment is, beside the first stack on each side
lx = fx - 34
for d, edge in ((-1, fy - 20), (1, fy + ch * 2 + 20)):
    pos = edge
    for name, ln in zip(("PIN", "SIGNAL", "VOLTAGE LIMIT"), LEN):
        out.append(f'<text x="{lx}" y="{pos + d * ln / 2 + 5}" font-size="13" font-weight="700" fill="#888" text-anchor="end">{name}</text>')
        pos += d * ln
ly = fy + ch * 2 + 20 + stack + 20
out.append(f'<text x="64" y="{ly + 6}" font-size="14" font-weight="700" fill="#666">LEGEND</text>')
x = 150
for name, fill, fg in VCOL[:3] + [("CAN", C["can"], "#fff"), ("I2C", C["i2c"], "#fff"), ("UART", C["uart"], "#fff")]:
    w = len(name) * 9 + 30
    out.append(f'<rect x="{x}" y="{ly - 15}" width="{w}" height="30" rx="15" fill="{fill}"/>'
               f'<text x="{x + w/2}" y="{ly + 5}" font-size="15" font-weight="600" fill="{fg}" text-anchor="middle">{name}</text>')
    x += w + 8
ly += 50
head = f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="Helvetica, Arial, sans-serif" role="img" aria-labelledby="t d">
<title id="t">GX5s harness connector pin map</title>
<desc id="d">Molex Micro-Fit 3.0 2x6 harness connector, looking into the board socket: pin numbers, signals and voltage limits.</desc>
<rect width="{W}" height="{H}" fill="#fff"/>
<rect x="40" y="36" width="330" height="76" rx="14" fill="#0f8b8d"/>
<text x="205" y="92" font-size="56" font-weight="800" fill="#fff" text-anchor="middle">GX5s</text>
<text x="392" y="70" font-size="28" font-weight="700" fill="#222">Harness Connector Pin Map</text>
<text x="392" y="100" font-size="18" fill="#666">Molex Micro-Fit 3.0, 2 × 6 · board rev 0620</text>'''
open(sys.argv[1], "w").write(head + "\n" + "\n".join(out) + "\n</svg>\n")
