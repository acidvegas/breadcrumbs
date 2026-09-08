#!/usr/bin/env python3
# breadcrumbs - Developed by acidvegas in Python (https://github.com/acidvegas)
# tools/wiring_dot.py

"""Generate the Breadcrumbs wiring diagram with graphviz.

The board is drawn as the 3-sided castellated stamp it actually is: 9 pins down
each long edge and 5 across the end, all 23 header positions present, the 8 in
use highlighted and the rest greyed.

Orientation is Waveshare's own pinout rotated 180 degrees so the USB-C sits at
the bottom. That is a rotation, not a mirror - you are still looking at the top
face of the board - so the rails swap sides compared to the Waveshare drawing:
GP0..GP8 end up on the left and 5V/GND/3V3/GP29..GP14 on the right.

Verified against the official pinout image, tools/ref/pinout.png.

Laid out with neato and pinned coordinates rather than dot, which forces rank
columns and stacks every module down one side. Only signal wires are drawn;
power is a rail everything taps, so nine more lines would add clutter and no
information. One colour per net, because two wires sharing a colour cannot be
told apart where they run together.
"""
import subprocess, sys, pathlib

OUT = pathlib.Path(__file__).resolve().parent.parent / "wiring.png"

# Waveshare's pinout, rotated 180 so USB-C is at the bottom.
TOP = ["GP9", "GP10", "GP11", "GP12", "GP13"]                      # left to right
LEFT = ["GP8", "GP7", "GP6", "GP5", "GP4", "GP3", "GP2", "GP1", "GP0"]
RIGHT = ["GP14", "GP15", "GP26", "GP27", "GP28", "GP29", "3V3", "GND", "5V"]

NET = {
    "GP1": ("#1050b0", "GPS TX"),
    "GP2": ("#7a3fbf", "Button A leg 1"),
    "GP3": ("#c2185b", "Button B leg 1"),
    "GP4": ("#0a7d3a", "I2C SDA - OLED + compass"),
    "GP5": ("#d97706", "I2C SCL - OLED + compass"),
    "GP6": ("#0e7490", "Buzzer +"),
}
POWER = {"3V3", "GND"}
PWRBG, SIGBG, GREY = "#fbdada", "#cfe6ff", "#a8a8a8"


def cell(p, pad=6):
    if p in NET:
        return (f'<TD PORT="{p}" BGCOLOR="{SIGBG}" CELLPADDING="{pad}">'
                f'<FONT COLOR="{NET[p][0]}"><B>{p}</B></FONT></TD>')
    if p in POWER:
        return f'<TD PORT="{p}" BGCOLOR="{PWRBG}" CELLPADDING="{pad}"><B>{p}</B></TD>'
    return (f'<TD PORT="{p}" CELLPADDING="{pad}">'
            f'<FONT COLOR="{GREY}" POINT-SIZE="10">{p}</FONT></TD>')


# The five end-edge pins are all unused, so they need no ports and can live in
# a nested table - which is what makes the three-sided shape drawable at all.
top_row = ('<TABLE BORDER="0" CELLBORDER="1" CELLSPACING="0"><TR>'
           + "".join(cell(p, 4) for p in TOP) + "</TR></TABLE>")

body = ('<TD ROWSPAN="9" CELLPADDING="14" BGCOLOR="#1c1c1c" VALIGN="MIDDLE">'
        '<FONT COLOR="white" POINT-SIZE="15"><B>Waveshare</B></FONT><BR/>'
        '<FONT COLOR="white" POINT-SIZE="15"><B>RP2350-Zero</B></FONT><BR/>'
        '<FONT COLOR="#999999" POINT-SIZE="9"> </FONT><BR/>'
        '<FONT COLOR="#bbbbbb" POINT-SIZE="9">RP2350A &#183; 4MB flash</FONT><BR/>'
        '<FONT COLOR="#bbbbbb" POINT-SIZE="9">GP16 = onboard RGB LED</FONT><BR/>'
        '<FONT COLOR="#bbbbbb" POINT-SIZE="9">GP17-GP25 underside only</FONT></TD>')

rows = ""
for i, (l, r) in enumerate(zip(LEFT, RIGHT)):
    rows += "<TR>" + cell(l) + (body if i == 0 else "") + cell(r) + "</TR>"

board = (
    '<<TABLE BORDER="0" CELLBORDER="0" CELLSPACING="0" CELLPADDING="0">'
    f'<TR><TD></TD><TD>{top_row}</TD><TD></TD></TR>'
    '<TR><TD COLSPAN="3" CELLPADDING="0"><TABLE BORDER="0" CELLBORDER="1" '
    f'CELLSPACING="0" CELLPADDING="0">{rows}</TABLE></TD></TR>'
    '<TR><TD COLSPAN="3" CELLPADDING="4"><FONT POINT-SIZE="10" COLOR="#555555">'
    '&#9660; USB-C this end &#9660;</FONT></TD></TR></TABLE>>'
)


def mod(name, sub, pins):
    """pins is (label, kind) with kind sig / pwr / gnd / nc.

    Every physical header pin on the module is listed, so the drawing matches
    the part in your hand. Pins the build does not use are greyed exactly like
    the spare pins on the board.
    """
    r = ""
    for p, kind in pins:
        if kind == "sig":
            r += f'<TR><TD PORT="{p}"><B>{p}</B></TD></TR>'
        elif kind == "nc":
            r += (f'<TR><TD PORT="{p}"><FONT COLOR="{GREY}">{p}'
                  f'<FONT POINT-SIZE="8">  not connected</FONT></FONT></TD></TR>')
        else:
            tag = "3V3 rail" if kind == "pwr" else "GND rail"
            r += (f'<TR><TD PORT="{p}" BGCOLOR="{PWRBG}">{p}'
                  f'<FONT POINT-SIZE="8" COLOR="#8a3030">  &#8594; {tag}</FONT></TD></TR>')
    return ('<<TABLE BORDER="0" CELLBORDER="1" CELLSPACING="0" CELLPADDING="5">'
            f'<TR><TD BGCOLOR="#333333"><FONT COLOR="white"><B>{name}</B></FONT><BR/>'
            f'<FONT COLOR="#bbbbbb" POINT-SIZE="9">{sub}</FONT></TD></TR>{r}</TABLE>>')


V, G, S, N = "pwr", "gnd", "sig", "nc"

# GP1..GP6 are now the LEFT edge, so every signal leaves westward and the
# modules ring the board through the west. 3V3 and GND are the only pins on the
# east side and they carry no drawn wire, so the text panels live there.
# Modules follow the left edge in pin order - GP6, GP5, GP4, GP3, GP2, GP1
# reading downward - so the fan runs anticlockwise from the top and the wires
# do not have to cross each other to reach their pins.
POS = {
    "mcu": (0.0, 0.0),
    "buzz": (-2.5, 8.6),      # top          GP6
    "oled": (-11.6, 3.0),     # upper left   GP4 + GP5
    "comp": (-11.6, -3.6),    # left         GP4 + GP5
    "btnb": (-9.0, -9.4),     # lower left   GP3
    "btna": (-2.4, -11.2),    # bottom left  GP2
    "gpsm": (4.6, -10.6),     # bottom       GP1
    "legend": (10.2, 2.4),    # east - no wires reach here
    "power": (10.2, -4.6),
}
P = lambda k: f'pos="{POS[k][0]},{POS[k][1]}!"'

legend_rows = "".join(
    f'<TR><TD BGCOLOR="{NET[k][0]}" WIDTH="22"></TD>'
    f'<TD ALIGN="LEFT"><B>{k}</B></TD>'
    f'<TD ALIGN="LEFT">{NET[k][1]}</TD></TR>'
    for k in ["GP1", "GP2", "GP3", "GP4", "GP5", "GP6"])

g = f"""graph wiring {{
  layout=neato;
  splines=true;
  overlap=false;
  bgcolor=white;
  sep="+16";
  esep="+9";
  node [shape=plaintext fontname="DejaVu Sans" fontsize=11];
  edge [penwidth=2.0];

  mcu  [label={board} {P('mcu')}];
  gpsm [label={mod("ATGM336H GPS", "5-pin breakout &#183; 9600 baud", [("VCC",V),("GND",G),("TXD",S),("RXD",N),("PPS",N)])} {P('gpsm')}];
  btna [label={mod("Button A", "4 legs, opposite pairs joined", [("leg 1",S),("leg 2",G),("leg 3",N),("leg 4",N)])} {P('btna')}];
  btnb [label={mod("Button B", "4 legs, opposite pairs joined", [("leg 1",S),("leg 2",G),("leg 3",N),("leg 4",N)])} {P('btnb')}];
  oled [label={mod("SSD1306 OLED", "4 pins &#183; 128x32, 0.91 inch", [("GND",G),("VCC",V),("SCL",S),("SDA",S)])} {P('oled')}];
  comp [label={mod("GY-271 compass", "5 pins &#183; QMC5883P / L / HMC5883L", [("VCC",V),("GND",G),("SCL",S),("SDA",S),("DRDY",N)])} {P('comp')}];
  buzz [label={mod("Passive buzzer", "tone() sets the pitch", [("+",S),("-",G)])} {P('buzz')}];

  mcu:GP1:w -- gpsm:TXD:e      [color="{NET['GP1'][0]}"];
  mcu:GP2:w -- btna:"leg 1":e [color="{NET['GP2'][0]}"];
  mcu:GP3:w -- btnb:"leg 1":e [color="{NET['GP3'][0]}"];
  mcu:GP6:w -- buzz:"+":w     [color="{NET['GP6'][0]}"];

  // one wire per signal, two devices hanging off each - that is the bus
  mcu:GP4:w -- oled:SDA:e [color="{NET['GP4'][0]}"];
  mcu:GP4:w -- comp:SDA:e [color="{NET['GP4'][0]}"];
  mcu:GP5:w -- oled:SCL:e [color="{NET['GP5'][0]}"];
  mcu:GP5:w -- comp:SCL:e [color="{NET['GP5'][0]}"];

  legend [{P('legend')} label=<
    <TABLE BORDER="0" CELLBORDER="1" CELLSPACING="0" CELLPADDING="5">
      <TR><TD COLSPAN="3" BGCOLOR="#eeeeee"><B>One colour per wire</B></TD></TR>
      {legend_rows}
      <TR><TD COLSPAN="3" ALIGN="LEFT"><FONT POINT-SIZE="9">8 of 23 header pins used &#183; greyed pins are free<BR/>USB-C at the bottom, so this is Waveshare's<BR/>pinout rotated 180 degrees</FONT></TD></TR>
    </TABLE>>];

  power [{P('power')} label=<
    <TABLE BORDER="0" CELLBORDER="1" CELLSPACING="0" CELLPADDING="5">
      <TR><TD COLSPAN="2" BGCOLOR="{PWRBG}"><B>Power rails</B></TD></TR>
      <TR><TD ALIGN="LEFT"><B>3V3</B></TD>
          <TD ALIGN="LEFT">OLED VCC<BR/>compass VCC<BR/>GPS VCC</TD></TR>
      <TR><TD ALIGN="LEFT"><B>GND</B></TD>
          <TD ALIGN="LEFT">OLED GND<BR/>compass GND<BR/>GPS GND<BR/>Button A leg 2<BR/>Button B leg 2<BR/>buzzer &#8722;</TD></TR>
    </TABLE>>];
}}
"""

src = OUT.with_suffix(".dot")
src.write_text(g)
r = subprocess.run(["neato", "-Tpng", "-Gdpi=110", str(src), "-o", str(OUT)],
                   capture_output=True, text=True)
if r.returncode:
    sys.exit(r.stderr)
src.unlink()
print("wrote", OUT)
