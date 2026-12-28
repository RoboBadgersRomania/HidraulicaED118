#!/usr/bin/env python3
"""
Server I/O pentru instalatia hidraulica (Raspberry Pi Zero 2W).

- citeste distanta de la Arduino UNO pe UART (/dev/serial0, 9600 baud)
- comanda releele SUS/JOS cu interlock + releul de viteza (convertizor 60/11 Hz)
- REMOTE: server UDP pentru MATLAB/Simulink, cu watchdog
- MANUAL: pagina web de service pe portul 5000 (mereu 60 Hz)

Protocol UDP (double, little-endian):
  PC -> RPi:5005          [seq, u]  or  [seq, u, prag]
                          u: +1 SUS 60 Hz, +0.5 SUS 11 Hz, -0.5 JOS 11 Hz, -1 JOS 60 Hz, 0 oprit
                          prag (optional, sensor cm, NaN = none): local stop threshold. The RPi
                          stops by itself at the first new sensor value at/past prag in the
                          direction of u (~22 Hz instead of the 10 Hz PC loop), and keeps that
                          direction stopped until the PC sends u = 0 or another direction.
  RPi:5005 -> PC:5006     [seq, t_rpi, y_cm, stale, u_aplicat]   (u_aplicat in aceeasi codare)
"""
import math
import socket
import struct
import threading
import time

import serial
import RPi.GPIO as GPIO
from flask import Flask, jsonify, render_template_string

# ======================= CONFIG =======================
ACTIVE_LOW  = False
PINI        = {"sus": [20, 12], "jos": [21, 16]}
PIN_LENT    = 26      # releu viteza: ON -> convertizor pe 11 Hz, OFF -> 60 Hz
SERIAL_PORT = "/dev/serial0"
SERIAL_BAUD = 9600
DIST_MIN, DIST_MAX = 4.0, 90.0
STALE_S     = 0.5     # senzor fara date noi -> invalid
UDP_PORT    = 5005    # PC -> RPi (raspunsurile pleaca tot de pe acest port)
REPLY_PORT  = 5006    # RPi -> PC
WATCHDOG_S  = 0.3     # fara comanda UDP -> tot OFF
MAX_ON_S    = 15.0    # limita in modul MANUAL
REVERS_S    = 0.5     # mandatory pause at 0 before reversing direction
REPAUS_LENT = True    # REMOTE: speed relay stays on 11 Hz at u = 0 (the pump keeps running for a while after a stop)
RIGLA_A, RIGLA_B = 0.80688, -22.5008    # ruler = A*sensor + B (5-point fit, new UNO firmware, 12 Dec 2026)
# ======================================================

ON, OFF = (GPIO.LOW, GPIO.HIGH) if ACTIVE_LOW else (GPIO.HIGH, GPIO.LOW)
GPIO.setwarnings(False)
GPIO.setmode(GPIO.BCM)
for p in PINI["sus"] + PINI["jos"] + [PIN_LENT]:
    GPIO.setup(p, GPIO.OUT, initial=OFF)

T0 = time.monotonic()
lock = threading.Lock()
st = {"u": 0, "lent": False, "t_on": 0.0, "mod": "MANUAL", "t_cmd": 0.0, "pc": None, "rx": 0,
      "stop": False,                     # STOP pressed in REMOTE, latched until the REMOTE watchdog expires
      "dir_ant": 0, "t_stop": 0.0,       # last non-zero direction and when the output went to 0
      "prag": math.nan,                  # REMOTE local stop threshold (sensor cm), NaN = none
      "prag_atins": 0}                   # direction stopped by the threshold (latched), 0 = none
senzor = {"y": None, "t": 0.0}


def _out(pini, val):
    for p in pini:
        GPIO.output(p, val)


def comanda(u, lent=False):
    """u: +1 SUS, -1 JOS, 0 OPRIT; lent: True -> 11 Hz. Se apeleaza doar cu lock luat."""
    u = 1 if u > 0 else (-1 if u < 0 else 0)
    # reversal pause: the opposite direction is refused while moving, and for REVERS_S
    # after the output went to 0; comanda(0) is always allowed
    if u != 0 and (u == -st["u"] or
                   (u == -st["dir_ant"] and time.monotonic() - st["t_stop"] < REVERS_S)):
        u = 0
    lent = bool(lent) and u != 0
    # The pump motor keeps running for several seconds after a stop and needs ~1 s from 60 to 11 Hz.
    # At rest in REMOTE it is kept at 11 Hz, so it does not speed up while the valve closes and a slow
    # move does not start with the 60 Hz flow. In MANUAL the relay is OFF (60 Hz).
    pin_lent = lent or (REPAUS_LENT and u == 0 and st["mod"] == "REMOTE")
    # interlock: intai se opreste ce nu trebuie, apoi viteza, abia apoi se porneste
    if u != 1:
        _out(PINI["sus"], OFF)
    if u != -1:
        _out(PINI["jos"], OFF)
    GPIO.output(PIN_LENT, ON if pin_lent else OFF)
    if u == 1:
        _out(PINI["sus"], ON)
    if u == -1:
        _out(PINI["jos"], ON)
    if u != st["u"]:
        st["t_on"] = time.monotonic()
        if u == 0:
            st["t_stop"] = st["t_on"]
    if u != 0:
        st["dir_ant"] = u
    st["u"], st["lent"] = u, lent


def prag_depasit(d, y):
    """True if position y (sensor cm) is at/past the local stop threshold for direction d."""
    p = st["prag"]
    return math.isfinite(p) and ((d > 0 and y >= p) or (d < 0 and y <= p))


def citire():
    y, t = senzor["y"], senzor["t"]
    return y, (y is None or time.monotonic() - t > STALE_S)


# ---------------- senzor (UART) ----------------
def cititor_serial():
    while True:
        try:
            with serial.Serial(SERIAL_PORT, SERIAL_BAUD, timeout=1) as s:
                s.reset_input_buffer()
                s.readline()                       # prima linie poate fi taiata
                while True:
                    linie = s.readline().decode("ascii", "ignore").strip()
                    try:
                        v = float(linie)
                    except ValueError:
                        continue
                    if DIST_MIN <= v <= DIST_MAX:
                        senzor["y"], senzor["t"] = v, time.monotonic()
                        with lock:
                            if st["mod"] == "REMOTE" and st["u"] != 0 and prag_depasit(st["u"], v):
                                st["prag_atins"] = st["u"]
                                comanda(0)
        except (serial.SerialException, OSError):
            time.sleep(1)


# ---------------- UDP (MATLAB / Simulink) ----------------
def server_udp():
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("0.0.0.0", UDP_PORT))
    while True:
        data, addr = rx.recvfrom(64)
        if len(data) == 16:
            seq, u = struct.unpack("<2d", data)
            prag = math.nan
        elif len(data) == 24:
            seq, u, prag = struct.unpack("<3d", data)
        else:
            continue
        a = abs(u) if math.isfinite(u) else 0.0
        y, stale = citire()
        with lock:
            st["mod"], st["t_cmd"], st["pc"] = "REMOTE", time.monotonic(), addr[0]
            st["rx"] += 1
            # |u| < 0.25 -> oprit;  0.25..0.75 -> 11 Hz;  >= 0.75 -> 60 Hz
            # a latched STOP forces 0 but the session stays REMOTE (t_cmd updated, reply sent)
            d = 0 if (stale or st["stop"] or a < 0.25) else (1 if u > 0 else -1)
            st["prag"] = prag if math.isfinite(prag) else math.nan
            if d != st["prag_atins"]:
                st["prag_atins"] = 0        # u = 0 or another direction releases the local stop
            if d != 0 and (d == st["prag_atins"] or (y is not None and prag_depasit(d, y))):
                st["prag_atins"] = d        # threshold reached: keep this direction stopped
                d = 0
            comanda(d, a < 0.75)
            u_apl = st["u"] * (0.5 if st["lent"] else 1.0)
        # raspunsul pleaca de pe portul 5005 (Simulink UDP Receive filtreaza dupa portul sursa)
        rx.sendto(struct.pack("<5d", seq, time.monotonic() - T0,
                              y if y is not None else math.nan,
                              1.0 if stale else 0.0, float(u_apl)),
                  (addr[0], REPLY_PORT))


# ---------------- watchdog ----------------
def paznic():
    while True:
        time.sleep(0.05)
        with lock:
            acum = time.monotonic()
            if st["mod"] == "REMOTE" and acum - st["t_cmd"] > WATCHDOG_S:
                st["mod"] = "MANUAL"        # before comanda(0): the speed relay goes OFF as well
                comanda(0)
                st["stop"] = False          # Simulink stopped sending: a new session may start
                st["prag"], st["prag_atins"] = math.nan, 0
            elif st["mod"] == "MANUAL" and st["u"] != 0 and acum - st["t_on"] > MAX_ON_S:
                comanda(0)


# ---------------- pagina de service ----------------
app = Flask(__name__)
HTML = """<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Hidraulica</title>
<style>body{background:#1a1a1a;color:#eee;font-family:Arial;text-align:center;margin-top:30px}
#y{font-size:48px;font-weight:bold}.bad{color:#c0392b}#mod{font-size:20px;margin:10px}
button{width:240px;height:80px;font-size:24px;font-weight:bold;border:none;border-radius:10px;color:#fff;margin:8px}
.off{background:#27ae60}.on{background:#c0392b}#stop{background:#555}button:disabled{opacity:.3}</style></head><body>
<div id="y">-- cm</div><div id="mod"></div><div id="msg" class="bad"></div>
<button id="sus" class="off" onclick="c('sus')">SUS</button><br>
<button id="jos" class="off" onclick="c('jos')">JOS</button><br>
<button id="stop" onclick="c('stop')">STOP</button>
<script>
function r(s){const e=document.getElementById('y');
 if(s.stale){e.textContent='-- cm';e.className='bad'}
 else{e.textContent=({{ a }}*s.y+({{ b }})).toFixed(1)+' cm rigla ('+s.y.toFixed(1)+' senzor)';e.className=''}
 document.getElementById('mod').textContent='Mod: '+s.mod+(s.mod=='REMOTE'?' ('+s.pc+')':'')
  +(s.u!=0?(s.lent?' - 11 Hz':' - 60 Hz'):'');
 document.getElementById('msg').textContent=s.stop?'STOP activ – oprește modelul din Simulink pentru a relua':'';
 const rem=s.mod=='REMOTE';
 for(const [d,v] of [['sus',1],['jos',-1]]){const b=document.getElementById(d);
  b.className=s.u==v?'on':'off';b.disabled=rem||(s.u!=0&&s.u!=v);}
 document.getElementById('stop').disabled=false;}
function c(d){fetch('/cmd/'+d).then(x=>x.json()).then(r)}
setInterval(()=>fetch('/state').then(x=>x.json()).then(r).catch(()=>{}),300);
</script></body></html>"""


def stare():
    y, stale = citire()
    return {"y": y, "stale": stale, "u": st["u"], "lent": st["lent"], "mod": st["mod"],
            "pc": st["pc"], "rx": st["rx"], "stop": st["stop"]}


@app.route("/")
def index():
    return render_template_string(HTML, a=RIGLA_A, b=RIGLA_B)


@app.route("/cmd/<d>")
def cmd(d):
    with lock:
        if d == "stop":
            comanda(0)                      # STOP merge mereu, si in REMOTE
            if st["mod"] == "REMOTE":
                st["stop"] = True           # latched until Simulink stops sending
        elif st["mod"] == "MANUAL" and d in ("sus", "jos"):
            v = 1 if d == "sus" else -1
            if st["u"] == v:
                comanda(0)
            elif st["u"] == 0:              # schimbarea directiei cere intai oprire
                comanda(v)
    return jsonify(stare())


@app.route("/state")
def state():
    return jsonify(stare())


if __name__ == "__main__":
    for f in (cititor_serial, server_udp, paznic):
        threading.Thread(target=f, daemon=True).start()
    try:
        app.run(host="0.0.0.0", port=5000, threaded=True, use_reloader=False)
    finally:
        with lock:
            st["mod"] = "MANUAL"            # speed relay OFF as well
            comanda(0)
        GPIO.cleanup()
