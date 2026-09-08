#!/usr/bin/env python3
# breadcrumbs - Developed by acidvegas in Python (https://github.com/acidvegas)
# tools/wiring_schem.py

"""Schematic-style Breadcrumbs wiring diagram, drawn with schemdraw.

The board is drawn as the 3-sided castellated stamp it actually is - 9 pins
down each long edge, 5 across the top - with all 23 header positions present
and the unused ones greyed. Orientation is Waveshare's pinout rotated 180
degrees so the USB-C is at the bottom, which puts GP0..GP8 on the left and the
power pins on the right. Verified against tools/ref/pinout.png.

Every module carries its real header in silkscreen order, all on one row
because that is how the parts are built:

  ATGM336H GPS   5 pins   VCC GND TXD RXD PPS      RXD and PPS unused
  GY-271 compass 5 pins   VCC GND SCL SDA DRDY     DRDY unused
  SSD1306 OLED   4 pins   GND VCC SCL SDA          all four used
  tactile button 4 legs   opposite pairs joined    two legs redundant
  passive buzzer 2 pins

Modules sit above, to the left of and below the board, and each one's pin row
faces the board. That last part matters: making every header face right forces
the whole set into a column down one side, which is what earlier versions did.
Nothing is placed due east because 3V3 and GND are the only pins on that edge
and they carry no drawn wire.

Every signal leaves the west edge, so the wires to the modules underneath run
down a lane beside the board and then across below it - never through it. One
colour per net.

schemdraw has no auto-router, so all placement here is explicit.
"""
import pathlib
import schemdraw
import schemdraw.elements as elm

OUT = pathlib.Path(__file__).resolve().parent.parent / "wiring_schematic.png"

PWRC = "#c02020"
GREY = "#aaaaaa"
NET = {
    "GP1": "#1050b0",
    "GP2": "#7a3fbf",
    "GP3": "#c2185b",
    "GP4": "#0a7d3a",
    "GP5": "#d97706",
    "GP6": "#0e7490",
}

TOP = ["GP9", "GP10", "GP11", "GP12", "GP13"]
LEFT = ["GP8", "GP7", "GP6", "GP5", "GP4", "GP3", "GP2", "GP1", "GP0"]
RIGHT = ["GP14", "GP15", "GP26", "GP27", "GP28", "GP29", "3V3", "GND", "5V"]

V, G, S, N = "pwr", "gnd", "sig", "nc"
PINCOL = {"sig": "black", "pwr": PWRC, "gnd": PWRC, "nc": GREY}


def boardpin(p):
    if p in NET:
        return NET[p]
    return PWRC if p in ("3V3", "GND") else GREY


def modblock(pins, side):
    """One header row on `side`, the edge that faces the board."""
    n = len(pins)
    ic = []
    for i, (name, kind) in enumerate(pins):
        # left/right rows read downward, top/bottom rows read left to right
        slot = f"{n - i}/{n}" if side in ("left", "right") else f"{i + 1}/{n}"
        ic.append(elm.IcPin(name=name, side=side, slot=slot,
                            color=PINCOL[kind], lblsize=10))
    if side in ("top", "bottom"):
        # width has to be given explicitly: the default box is far too narrow
        # for n pin names side by side and they overlap into mush
        return elm.Ic(pins=ic, size=(n * 1.9, 2.6), plblsize=10)
    return elm.Ic(pins=ic, edgepadH=0.5, edgepadW=1.4)


with schemdraw.Drawing(file=str(OUT), dpi=140, show=False) as d:
    d.config(fontsize=11, unit=2.0)

    pins = []
    for i, p in enumerate(TOP):
        pins.append(elm.IcPin(name=p, side="top", slot=f"{i + 1}/{len(TOP)}",
                              color=boardpin(p), lblsize=9))
    for i, p in enumerate(LEFT):
        pins.append(elm.IcPin(name=p, side="left", slot=f"{len(LEFT) - i}/{len(LEFT)}",
                              color=boardpin(p), lblsize=10))
    for i, p in enumerate(RIGHT):
        pins.append(elm.IcPin(name=p, side="right", slot=f"{len(RIGHT) - i}/{len(RIGHT)}",
                              color=boardpin(p), lblsize=10))

    mcu = d.add(elm.Ic(pins=pins, edgepadH=1.4, edgepadW=1.2,
                       size=(7.0, 12.0)).at((0, 0)))

    L, R = mcu.GP8[0], mcu.GP14[0]
    T, B = mcu.GP9[1], mcu.GP0[1]
    cx, cy = (L + R) / 2, (mcu.GP8[1] + B) / 2

    d.add(elm.Label().at((cx, cy + 1.0)).label("Waveshare\nRP2350-Zero",
                                               fontsize=15, halign="center"))
    d.add(elm.Label().at((cx, cy - 1.2)).label(
        "9 pins each side, 5 on top\ngreyed pins are unused",
        fontsize=8.5, halign="center", color="#777777"))
    d.add(elm.Label().at((cx, B - 2.3)).label("USB-C this end", fontsize=10,
                                              halign="center", color="#555555"))

    d.add(elm.Vdd().at(getattr(mcu, "3V3")).color(PWRC))
    d.add(elm.Ground().at(mcu.GND).color(PWRC))

    # (key, title, side facing the board, anchor xy, title xy)
    layout = [
        ("buzz", "Passive buzzer, 2 pins\ntone() sets pitch\nNEG \u2192 GND rail", "bottom",
         (L - 5.2, T + 3.2), (L - 3.4, T + 8.4),
         [("POS", S), ("NEG", G)]),
        ("oled", "SSD1306 OLED\n4 pins, 128x32", "right",
         (L - 7.0, mcu.GP5[1] + 2.6), (L - 11.5, mcu.GP5[1] + 1.1),
         [("GND", G), ("VCC", V), ("SCL", S), ("SDA", S)]),
        ("comp", "GY-271 compass\n5 pins, QMC5883P / L", "right",
         (L - 7.0, mcu.GP2[1] + 0.6), (L - 11.5, mcu.GP2[1] - 1.4),
         [("VCC", V), ("GND", G), ("SCL", S), ("SDA", S), ("DRDY", N)]),
        ("btnb", "Button B, 4 legs\nopposite pairs joined\nleg 2 \u2192 GND rail", "top",
         (L - 4.6, B - 7.0), (L - 2.6, B - 11.0),
         [("leg 1", S), ("leg 2", G), ("leg 3", N), ("leg 4", N)]),
        ("btna", "Button A, 4 legs\nopposite pairs joined\nleg 2 \u2192 GND rail", "top",
         (L + 3.2, B - 7.0), (L + 5.2, B - 11.0),
         [("leg 1", S), ("leg 2", G), ("leg 3", N), ("leg 4", N)]),
        ("gps", "ATGM336H GPS, 5 pins\n9600 baud NMEA\nVCC \u2192 3V3 rail, GND \u2192 GND rail", "top",
         (L + 11.0, B - 7.0), (L + 13.5, B - 11.6),
         [("VCC", V), ("GND", G), ("TXD", S), ("RXD", N), ("PPS", N)]),
    ]

    placed = {}
    for key, title, side, at, tpos, pins_ in layout:
        el = d.add(modblock(pins_, side).at(at).anchor(pins_[0][0]))
        placed[key] = el
        d.add(elm.Label().at(tpos).label(title, fontsize=10, halign="center"))
        if side == "right":
            # vertical headers have room for a per-pin note; horizontal ones
            # carry it in the caption instead
            for name, kind in pins_:
                if kind in ("pwr", "gnd"):
                    node = getattr(el, name)
                    tag = "3V3 rail" if kind == "pwr" else "GND rail"
                    d.add(elm.Label().at((node[0] + 0.3, node[1])).label(
                        f"→ {tag}", fontsize=8, halign="left", color=PWRC))

    def route(src, dst, key, lane, floor=None):
        """West out of the board, down a lane, then across to the module."""
        col = NET[key]
        pts = [src, (lane, src[1])]
        if floor is not None:
            pts += [(lane, floor), (dst[0], floor)]
        else:
            pts += [(lane, dst[1])]
        pts.append(dst)
        for a, b in zip(pts, pts[1:]):
            d.add(elm.Line().at(a).to(b).color(col).linewidth(1.9))

    def bus(src, taps, key, lane):
        col = NET[key]
        d.add(elm.Line().at(src).to((lane, src[1])).color(col).linewidth(1.9))
        ys = [t[1] for t in taps] + [src[1]]
        d.add(elm.Line().at((lane, min(ys))).to((lane, max(ys))).color(col).linewidth(1.9))
        for t in taps:
            d.add(elm.Line().at((lane, t[1])).to(t).color(col).linewidth(1.9))
            d.add(elm.Dot(radius=0.10).at((lane, t[1])).color(col))

    # buzzer sits above and left, so west-then-north lands on it directly
    d.add(elm.Wire("-|", arrow=None).at(mcu.GP6).to(placed["buzz"].POS)
          .color(NET["GP6"]).linewidth(1.9))

    bus(mcu.GP4, [placed["oled"].SDA, placed["comp"].SDA], "GP4", L - 1.2)
    bus(mcu.GP5, [placed["oled"].SCL, placed["comp"].SCL], "GP5", L - 2.2)

    # the three below the board share a floor line under it, each on its own lane
    route(mcu.GP3, getattr(placed["btnb"], "leg 1"), "GP3", L - 3.2, B - 3.0)
    route(mcu.GP2, getattr(placed["btna"], "leg 1"), "GP2", L - 4.2, B - 4.0)
    route(mcu.GP1, placed["gps"].TXD, "GP1", L - 5.2, B - 5.0)

print("wrote", OUT)
