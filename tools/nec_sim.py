# -*- coding: utf-8 -*-
"""Offline verification of the CH32V307_NEC_IR firmware logic.

No host C compiler is installed on this machine, so this script is a line-by-line
Python mirror of:
  * User/nec_ir.c  : 16-bit capture timestamping (uint16 wrap), sample FIFO, NEC state machine
  * User/main.c    : event handling, PC0 20 ms flash overlay, PC1 long-press, 150 ms release
Synthetic VS1838B waveforms (idle high, carrier = low) are generated and fed in.
"""
from dataclasses import dataclass, field

# ---- thresholds mirrored from User/nec_ir.h ----
GLITCH_US = 300
LEADER_LOW = (7500, 10500)
LEADER_HIGH = (3800, 5200)
REPEAT_HIGH = (1900, 2600)
BIT_LOW = (350, 800)
BIT0_HIGH = (350, 800)
BIT1_HIGH = (1300, 2000)
FIFO_SIZE = 32
FLASH_MS = 20
RELEASE_MS = 150
KEY_VOL_PLUS, KEY_VOL_MINUS, KEY_POWER = 0x46, 0x15, 0x45

ST_IDLE, ST_LEADER_HIGH, ST_BIT_LOW, ST_BIT_HIGH = "ST_IDLE", "ST_LEADER_HIGH", "ST_BIT_LOW", "ST_BIT_HIGH"


def in_range(v, lo, hi):
    return lo <= v <= hi


class Decoder:
    """Mirror of nec_ir.c (ISR side + main-loop state machine)."""

    def __init__(self):
        self.fifo = []
        self.overflow = 0
        self.samples = 0
        self.last_capture = 0  # uint16
        self.state = ST_IDLE
        self.raw = 0
        self.bit_idx = 0
        self.have_key = False
        self.last_addr = 0
        self.last_cmd = 0
        self.events = []
        self.glitch = 0
        self.frame_ok = 0
        self.repeat_ok = 0
        self.checksum_err = 0
        self.timing_err = 0

    # ---- ISR: NEC_IR_CaptureISR() ----
    def capture(self, now_us, level):
        now = now_us & 0xFFFF
        dt = (now - self.last_capture) & 0xFFFF
        self.last_capture = now
        if len(self.fifo) < FIFO_SIZE - 1:
            self.fifo.append((dt, level))
            self.samples += 1
        else:
            self.overflow += 1

    # ---- main loop: NEC_IR_Poll() ----
    def poll(self):
        while self.fifo:
            dt, level = self.fifo.pop(0)
            self.feed(dt, level)

    def emit(self, typ, addr=0, cmd=0):
        self.events.append((typ, addr, cmd))

    # ---- nec_feed_sample() ----
    def feed(self, dt, level):
        if dt < GLITCH_US:
            self.glitch += 1
            return
        if level == 1 and in_range(dt, *LEADER_LOW):
            self.state = ST_LEADER_HIGH
            return
        if self.state == ST_IDLE:
            return
        if self.state == ST_LEADER_HIGH:
            if level == 1:
                self.state = ST_IDLE
                return
            if in_range(dt, *LEADER_HIGH):
                self.raw = 0
                self.bit_idx = 0
                self.state = ST_BIT_LOW
            elif in_range(dt, *REPEAT_HIGH):
                if self.have_key:
                    self.repeat_ok += 1
                    self.emit("REPEAT", self.last_addr, self.last_cmd)
                self.state = ST_IDLE
            else:
                self.timing_err += 1
                self.state = ST_IDLE
            return
        if self.state == ST_BIT_LOW:
            if level != 1:
                self.timing_err += 1
                self.state = ST_IDLE
                return
            if in_range(dt, *BIT_LOW):
                self.state = ST_BIT_HIGH
            else:
                self.timing_err += 1
                self.state = ST_IDLE
            return
        if self.state == ST_BIT_HIGH:
            if level != 0:
                self.timing_err += 1
                self.state = ST_IDLE
                return
            if in_range(dt, *BIT0_HIGH):
                pass
            elif in_range(dt, *BIT1_HIGH):
                self.raw |= (1 << self.bit_idx)
            else:
                self.timing_err += 1
                self.state = ST_IDLE
                return
            self.bit_idx += 1
            if self.bit_idx >= 32:
                self.check_frame()
                self.state = ST_IDLE
            else:
                self.state = ST_BIT_LOW

    def check_frame(self):
        addr = self.raw & 0xFF
        addr_inv = (self.raw >> 8) & 0xFF
        cmd = (self.raw >> 16) & 0xFF
        cmd_inv = (self.raw >> 24) & 0xFF
        if (addr ^ addr_inv) == 0xFF and (cmd ^ cmd_inv) == 0xFF:
            self.last_addr, self.last_cmd = addr, cmd
            self.have_key = True
            self.frame_ok += 1
            self.emit("FRAME", addr, cmd)
        else:
            self.checksum_err += 1
            self.emit("INVALID", addr, cmd)


# ---------------- waveform generator (what VS1838B output pin does) ----------------
def nec_edges(addr, cmd, start_us, repeat=False, skew=1.0, bad_inv=False):
    """Return (edges, end_us).
    VS1838B output: idle high=1; carrier burst -> low=0; space -> high=1.
    `start_us` is the time of the first falling edge (line was idle high before it).
    Each edge = (time_us, new_level_after_edge). NEC sends every byte LSB first."""
    t = start_us
    edges = [(t, 0)]  # falling edge: 9 ms carrier starts now

    def seg(dur, level):
        nonlocal t
        t += int(round(dur * skew))
        edges.append((t, level))

    if repeat:
        seg(9000, 1)   # 9 ms carrier ends -> high
        seg(2250, 0)   # 2.25 ms space ends -> falling, 560 us stop burst starts
        seg(560, 1)    # stop burst ends -> idle high
        return edges, t

    seg(9000, 1)       # 9 ms carrier ends -> high
    seg(4500, 0)       # 4.5 ms space ends -> high->low, first bit low starts
    addr_inv = (~addr) & 0xFF
    cmd_inv = (~cmd) & 0xFF
    if bad_inv:
        addr_inv ^= 0xFF  # corrupt complement
    data = addr | (addr_inv << 8) | (cmd << 16) | (cmd_inv << 24)
    for i in range(32):
        bit = (data >> i) & 1
        seg(560, 1)                   # fixed 560 us low ends -> high
        seg(1690 if bit else 560, 0)  # high ends -> next low starts
    seg(560, 1)        # final stop mark (560 us low) ends -> idle high
    return edges, t


@dataclass
class App:
    """Mirror of main.c application layer."""
    volume_on: bool = False
    flash_active: bool = False
    flash_level: bool = False
    pc0_level: bool = False
    flash_start_ms: int = 0
    key_alive: bool = False
    long_press: bool = False
    have_last_key: bool = False
    last_cmd: int = 0
    last_rx_ms: int = 0
    log: list = field(default_factory=list)

    def pc0(self, now):
        if self.flash_active and (now - self.flash_start_ms) >= FLASH_MS:
            self.flash_active = False
        pc0 = self.flash_level if self.flash_active else self.volume_on
        self.pc0_level = pc0
        return pc0

    def pc1(self, now):
        return self.key_alive and self.long_press

    def on_event(self, typ, addr, cmd, now):
        if typ == "FRAME":
            self.last_rx_ms = now
            self.key_alive = True
            self.long_press = False
            self.have_last_key = True
            self.last_cmd = cmd
            self.flash_level = not self.pc0_level
            self.flash_active = True
            self.flash_start_ms = now
            if cmd == KEY_VOL_PLUS:
                self.volume_on = True
            elif cmd == KEY_VOL_MINUS:
                self.volume_on = False
            self.log.append((now, "[FRAME]", f"addr=0x{addr:02X} cmd=0x{cmd:02X}"))
        elif typ == "REPEAT":
            self.last_rx_ms = now
            if not self.have_last_key:
                return
            self.key_alive = True
            if not self.long_press:
                self.long_press = True
                self.log.append((now, "[HOLD]", f"cmd=0x{self.last_cmd:02X} PC1=ON"))
        elif typ == "INVALID":
            self.log.append((now, "[INVALID]", f"addr=0x{addr:02X} cmd=0x{cmd:02X}"))

    def tick(self, now):
        if self.key_alive and (now - self.last_rx_ms) > RELEASE_MS:
            self.key_alive = False
            self.have_last_key = False
            if self.long_press:
                self.long_press = False
                self.log.append((now, "[RELEASE]", "PC1=OFF"))
        return self.pc0(now), self.pc1(now)


# ---------------- tests ----------------
results = []


def check(name, cond, detail=""):
    results.append((name, bool(cond), detail))
    print(("PASS " if cond else "FAIL ") + name + (" | " + detail if detail else ""))


def run_decoder(edges, start_capture_us, poll_every=1):
    """Simulate: each edge triggers the ISR; the main loop polls the FIFO every `poll_every` edges."""
    dec = Decoder()
    dec.last_capture = start_capture_us & 0xFFFF
    n = 0
    for (t, lvl) in edges:
        dec.capture(t, lvl)
        n += 1
        if n % poll_every == 0:
            dec.poll()
    dec.poll()
    return dec


# T1: normal frame crossing the 16-bit wrap boundary; non-palindromic bytes catch LSB-first errors
START = 60000  # timer starts near the 65535 -> 0 wrap
edges, end = nec_edges(0x56, 0xA3, START + 50000)
dec = run_decoder(edges, START, poll_every=1)
check("T1 normal frame addr=0x56 cmd=0xA3 across 16-bit wrap", dec.events == [("FRAME", 0x56, 0xA3)],
      f"events={dec.events} samples={dec.samples} overflow={dec.overflow} timing_err={dec.timing_err} checksum_err={dec.checksum_err}")
check("T1b no FIFO overflow / no timing error", dec.overflow == 0 and dec.timing_err == 0 and dec.checksum_err == 0)
# same waveform, main loop slow: polls only every 8 edges -> FIFO occupancy max 8 < 31
dec = run_decoder(edges, START, poll_every=8)
check("T1c slow main loop (poll every 8 edges) still decodes, no overflow", dec.events == [("FRAME", 0x56, 0xA3)] and dec.overflow == 0,
      f"events={dec.events} overflow={dec.overflow}")

# T2: classic remote frame addr=0x00 cmd=0x46
edges, _ = nec_edges(0x00, 0x46, 1234)
dec = run_decoder(edges, 1000)
check("T2 addr=0x00 cmd=0x46 -> FRAME", dec.events == [("FRAME", 0x00, 0x46)], f"events={dec.events}")

# T3: bad complement -> INVALID only
edges, _ = nec_edges(0x00, 0x46, 1234, bad_inv=True)
dec = run_decoder(edges, 1000)
check("T3 corrupted inverse -> INVALID only", dec.events and dec.events[0][0] == "INVALID" and dec.frame_ok == 0 and dec.checksum_err == 1,
      f"events={dec.events} checksum_err={dec.checksum_err}")

# T4: repeat codes reuse the last key; then a new frame updates key
dec = Decoder()
dec.last_capture = 0
t = 1000
e1, t = nec_edges(0x00, 0x46, t + 20000)       # first frame
for e in e1:
    dec.capture(*e)
    dec.poll()
t += 40000
for i in range(3):                              # 3 repeat frames, ~108 ms apart
    er, t = nec_edges(0, 0, t + 5000, repeat=True)
    for e in er:
        dec.capture(*e)
        dec.poll()
    t += 100000
check("T4 frame + 3 repeats -> FRAME + 3xREPEAT with old key",
      dec.events == [("FRAME", 0x00, 0x46)] + [("REPEAT", 0x00, 0x46)] * 3,
      f"events={dec.events} timing_err={dec.timing_err}")

# T5: orphan repeat without any valid frame -> no event
dec = run_decoder(nec_edges(0, 0, 50000, repeat=True)[0], 0)
check("T5 orphan REPEAT ignored", dec.events == [] and dec.repeat_ok == 0, f"events={dec.events}")

# T6: glitch pulses before the frame are filtered / ignored and frame still decodes
edges, _ = nec_edges(0x00, 0x15, 200000)
glitch = [(1000, 0), (1080, 1), (3000, 0), (3020, 1), (9000, 0), (9150, 1)]
dec = run_decoder(glitch + edges, 500)
check("T6 glitches + valid frame -> only FRAME", dec.events == [("FRAME", 0x00, 0x15)] and dec.glitch >= 1 and dec.overflow == 0,
      f"events={dec.events} glitch={dec.glitch} timing_err={dec.timing_err}")

# T7: skewed timing (all pulses -12% / +12%) still inside windows
for skew in (0.88, 1.12):
    edges, _ = nec_edges(0x12, 0x34, 70000, skew=skew)
    dec = run_decoder(edges, 0)
    check(f"T7 skew x{skew} -> FRAME 0x12/0x34", dec.events == [("FRAME", 0x12, 0x34)], f"events={dec.events} timing_err={dec.timing_err}")

# T8: truncated frame (cut in the middle of data) followed by a valid frame -> resync
edges, _ = nec_edges(0x00, 0x46, 5000)
cut_time = 5000 + 9000 + 4500 + 20 * 1800
trunc = [(et, lv) for (et, lv) in edges if et <= cut_time]
if trunc[-1][1] == 0:
    trunc.append((cut_time + 4000, 1))  # line returns high before next frame
e2, _ = nec_edges(0x00, 0x45, trunc[-1][0] + 30000)
dec = run_decoder(trunc + e2, 0)
frames = [e for e in dec.events if e[0] == "FRAME"]
check("T8 truncated frame then valid frame -> valid FRAME decoded", frames == [("FRAME", 0x00, 0x45)],
      f"events={dec.events} timing_err={dec.timing_err}")

# T9: back-to-back frames with minimum gap
edges1, t = nec_edges(0x00, 0x46, 100000)
edges2, _ = nec_edges(0x00, 0x15, t + 15000)
dec = run_decoder(edges1 + edges2, 0)
check("T9 two consecutive frames", dec.events == [("FRAME", 0x00, 0x46), ("FRAME", 0x00, 0x15)], f"events={dec.events}")

# T10: leader followed by wrong high width (3 ms) -> timing_err, no event
bad = [(1000, 0), (10000, 1), (13000, 0), (13560, 1), (14000, 0)]
dec = run_decoder(bad, 0)
check("T10 leader high 3 ms rejected", dec.events == [] and dec.timing_err == 1, f"events={dec.events} timing_err={dec.timing_err}")

# T11: all-zero and all-one bytes edge cases
edges, _ = nec_edges(0x00, 0x00, 1000)
d1 = run_decoder(edges, 0)
edges, _ = nec_edges(0xFF, 0xFF, 1000)
d2 = run_decoder(edges, 0)
check("T11 0x00/0x00 and 0xFF/0xFF", d1.events == [("FRAME", 0, 0)] and d2.events == [("FRAME", 0xFF, 0xFF)], f"{d1.events} {d2.events}")

# T12: frame duration exceeding one 16-bit wrap is still decoded (0xFF/0xFF ~ 85 ms > 65.536 ms)
check("T12 long frame (0xFF/0xFF, >65.5 ms) decodes across timer wrap", d2.events == [("FRAME", 0xFF, 0xFF)] and d2.timing_err == 0,
      f"events={d2.events} timing_err={d2.timing_err}")

# ---------------- application-layer simulation ----------------
print("\n--- application layer: PC0 20 ms flash + volume state, PC1 long press + 150 ms release ---")
app = App()

# A1: VOL+ from OFF at t=100 ms: flash level = opposite of OFF = ON, coincides with volume ON -> ON from t=100, stays ON
app.on_event("FRAME", 0x00, KEY_VOL_PLUS, now=100)
trace = [(ms - 100, app.tick(ms)[0]) for ms in range(100, 130)]
check("A1 VOL+ from OFF: PC0 ON from t=0 and stays ON (flash coincides with volume ON)",
      all(v is True for dt, v in trace), f"trace={[(dt, int(v)) for dt, v in trace[:24]]}")

# A1b: VOL+ again while ON at t=200: flash level = OFF for 20 ms, then volume ON -> visible blink
app.on_event("FRAME", 0x00, KEY_VOL_PLUS, now=200)
trace = [(ms - 200, app.tick(ms)[0]) for ms in range(200, 230)]
check("A1b VOL+ while already ON: PC0 OFF for 20 ms then ON (visible blink)",
      all(v is False for dt, v in trace if dt < 20) and all(v is True for dt, v in trace if dt >= 20),
      f"trace={[(dt, int(v)) for dt, v in trace[:24]]}")

# A2: VOL- from ON at t=1000 -> flash level = OFF coincides with volume OFF -> OFF immediately and stays OFF
app.on_event("FRAME", 0x00, KEY_VOL_MINUS, now=1000)
trace = [(ms - 1000, app.tick(ms)[0]) for ms in range(1000, 1030)]
check("A2 VOL- from ON: PC0 OFF from t=0 and stays OFF (flash coincides with volume OFF)",
      all(v is False for dt, v in trace), f"trace={[(dt, int(v)) for dt, v in trace[:24]]}")

# A2b: VOL- again while OFF at t=1100: flash level = ON for 20 ms, then volume OFF -> visible blink
app.on_event("FRAME", 0x00, KEY_VOL_MINUS, now=1100)
trace = [(ms - 1100, app.tick(ms)[0]) for ms in range(1100, 1130)]
check("A2b VOL- while already OFF: PC0 ON for 20 ms then OFF (visible blink)",
      all(v is True for dt, v in trace if dt < 20) and all(v is False for dt, v in trace if dt >= 20),
      f"trace={[(dt, int(v)) for dt, v in trace[:24]]}")

# A3: POWER key does not change volume state; while volume ON PC0 flashes (off 20 ms) then returns ON
app.on_event("FRAME", 0x00, KEY_VOL_PLUS, now=2000)
for ms in range(2000, 2030):
    app.tick(ms)
app.on_event("FRAME", 0x00, KEY_POWER, now=3000)
trace = [(ms - 3000, app.tick(ms)[0]) for ms in range(3000, 3030)]
check("A3 POWER while volume ON: PC0 flashes (off 20 ms) then returns ON; volume unchanged",
      all(v is False for dt, v in trace if dt < 20) and all(v is True for dt, v in trace if dt >= 20) and app.volume_on)

# A4-A6: long press: repeats every ~108 ms -> PC1 ON, key stays 0x45; release after 150 ms idle
app2 = App()
app2.on_event("FRAME", 0x00, KEY_POWER, now=100)
p1 = [app2.tick(m)[1] for m in range(100, 130)]
check("A4 after single FRAME: PC1 still OFF (not long press yet)", not any(p1))
for r in (208, 316, 424, 532):
    app2.on_event("REPEAT", 0x00, KEY_POWER, now=r)
p1 = [app2.tick(m)[1] for m in range(209, 532)]
check("A5 repeats -> PC1 ON during hold, key remains 0x45", all(p1) and app2.last_cmd == 0x45,
      f"last_cmd=0x{app2.last_cmd:02X}")
alive_150 = app2.tick(532 + 150)[1]
alive_151 = app2.tick(532 + 151)[1]
check("A6 release boundary: last repeat +150 ms still ON, +151 ms OFF", alive_150 is True and alive_151 is False,
      f"+150={alive_150}, +151={alive_151}")
holds = [x for x in app2.log if x[1] == "[HOLD]"]
rels = [x for x in app2.log if x[1] == "[RELEASE]"]
check("A7 [HOLD] printed once per press, [RELEASE] once", len(holds) == 1 and len(rels) == 1,
      f"holds={len(holds)} releases={len(rels)}")

# A8: orphan repeat after release ignored
n_before = len(app2.log)
app2.on_event("REPEAT", 0x00, KEY_POWER, now=900)
check("A8 orphan REPEAT after release ignored", len(app2.log) == n_before and app2.key_alive is False)

# A9: a newly pressed key during long press resets PC1 until next repeat
app2.on_event("FRAME", 0x00, KEY_VOL_PLUS, now=1000)
check("A9 new FRAME resets long-press flag (PC1 off until repeat)", app2.tick(1000)[1] is False and app2.volume_on is True)

# A10/A11: INVALID frame: no flash, no volume change, no timeout refresh
app3 = App()
app3.on_event("FRAME", 0x00, KEY_VOL_PLUS, now=100)
for m in range(100, 140):
    app3.tick(m)
app3.on_event("INVALID", 0x00, 0x00, now=500)
vals = [app3.tick(m)[0] for m in range(500, 530)]
check("A10 INVALID frame does not flash PC0 / does not change volume", all(v is True for v in vals) and app3.volume_on is True)
app3.on_event("REPEAT", 0x00, KEY_VOL_PLUS, now=600)
app3.on_event("INVALID", 0x00, 0x00, now=700)
check("A11 INVALID does not refresh timeout (released at 600+151 even with invalid at 700)",
      app3.tick(600 + 151)[1] is False and app3.key_alive is False)

# ---------------- summary ----------------
passed = sum(1 for _, ok, _ in results if ok)
print(f"\nTOTAL: {passed}/{len(results)} passed")
if passed != len(results):
    raise SystemExit(1)