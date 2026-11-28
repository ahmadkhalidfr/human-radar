#!/usr/bin/env python3
"""
Human Radar v2 - TI IWR6843ISK  (PC / Jetson / Raspberry Pi)
=============================================================
Tracks a small, known number of people (default up to 3) in a small room and
shows them as human-sized boxes on a radar screen.

Main ideas that stop tracks being lost / IDs switching
------------------------------------------------------
1. Fixed ID slots (P1..P3). IDs are never thrown away and never grow past the
   maximum, so a person who briefly disappears gets their OWN ID back.
2. Point-by-point tracking. Every radar point inside a person's human-sized
   box keeps that person alive - even 1 point is enough. (Old version needed a
   full cluster of 3+ points, so sparse frames dropped people.)
3. Lost people are frozen at their last spot (shown faded) instead of deleted.
4. New people must be seen for several frames in a row before they get an ID,
   so one-off noise can't steal an ID.
5. STATIC MODE (--static): clutter removal is switched OFF on the sensor, so
   people standing/sitting still still reflect. The program records the EMPTY
   room once (walls, furniture) and ignores those spots - anything new is a
   person, moving or not.
6. Optional room limits (--room-width/--room-depth) ignore reflections that
   come from outside the room (ghosts behind walls).

Keys:  ESC/Q quit   R reset people   C re-scan empty room (static mode)
Test without sensor:  python3 human_radar.py --demo
"""
import argparse
import json
import math
import os
import random
import struct
import sys
import threading
import time
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))

# ==========================================================================
# 1. Sensor packet parsing
# ==========================================================================
MAGIC = b'\x02\x01\x04\x03\x06\x05\x08\x07'
HEADER_LEN = 40
TLV_POINTS = 1           # out-of-box demo: x, y, z, doppler (float32 each)
TLV_TARGETS = 1010       # TI people-tracking firmware: target list
TLV_COMP_POINTS = 1020   # TI people-tracking firmware: compressed points
TARGET_SIZE = 112


def parse_frame(data):
    """One UART frame -> (frame_no, points[(x,y,z,v)], targets[(id,x,y,z)])."""
    frame_no, num_tlv = struct.unpack_from('<I', data, 20)[0], struct.unpack_from('<I', data, 32)[0]
    off = HEADER_LEN
    points, targets = [], []
    for _ in range(num_tlv):
        if off + 8 > len(data):
            break
        ttype, tlen = struct.unpack_from('<2I', data, off)
        off += 8
        body = data[off:off + tlen]
        off += tlen
        if ttype == TLV_POINTS:
            for i in range(len(body) // 16):
                points.append(struct.unpack_from('<4f', body, i * 16))
        elif ttype == TLV_COMP_POINTS and len(body) >= 20:
            eu, au, du, ru, _su = struct.unpack_from('<5f', body, 0)
            for i in range((len(body) - 20) // 8):
                e, a, d, r, _s = struct.unpack_from('<bbhHH', body, 20 + i * 8)
                el, az, rng = e * eu, a * au, r * ru
                points.append((rng * math.cos(el) * math.sin(az),
                               rng * math.cos(el) * math.cos(az),
                               rng * math.sin(el), d * du))
        elif ttype == TLV_TARGETS:
            for i in range(len(body) // TARGET_SIZE):
                v = struct.unpack_from('<I3f', body, i * TARGET_SIZE)
                targets.append(v)
    return frame_no, points, targets


# ==========================================================================
# 2. Serial communication
# ==========================================================================
def find_ports():
    """Auto-detect the CP2105's two ports: Enhanced = config, Standard = data."""
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    cli = data = None
    for p in ports:
        desc = f"{p.description} {p.interface or ''}".lower()
        if 'enhanced' in desc:
            cli = p.device
        elif 'standard' in desc:
            data = p.device
    if cli and data:
        return cli, data
    cand = sorted(p.device for p in ports if p.vid == 0x10C4)
    if len(cand) < 2:
        cand = sorted(p.device for p in ports if 'usb' in p.device.lower())
    if len(cand) >= 2:
        return cand[0], cand[1]
    print("Could not find the sensor. Serial ports seen:")
    for p in ports:
        print(f"  {p.device}: {p.description}")
    sys.exit("Plug the sensor in, or give --cli-port and --data-port "
             "(Linux: /dev/ttyUSB0 /dev/ttyUSB1, Windows: COM3 COM4).")


def send_config(cli_port, cfg_path):
    """Send the .cfg to the sensor, waiting for each 'Done' / 'Error'."""
    import serial
    print(f"[cfg] Sending {os.path.basename(cfg_path)} to {cli_port}")
    ok = True
    with serial.Serial(cli_port, 115200, timeout=0.3) as cli, open(cfg_path) as f:
        cli.reset_input_buffer()
        for line in f:
            line = line.strip()
            if not line or line.startswith('%'):
                continue
            cli.write((line + '\n').encode())
            resp, t0 = '', time.time()
            while time.time() - t0 < 3:
                resp += cli.read(cli.in_waiting or 1).decode(errors='ignore')
                if 'Done' in resp or 'rror' in resp or 'Ignored' in resp:
                    time.sleep(0.05)
                    resp += cli.read(cli.in_waiting).decode(errors='ignore')
                    break
            status = ('ERROR' if 'rror' in resp else 'ok' if 'Done' in resp
                      else 'ignored' if 'Ignored' in resp else 'NO REPLY')
            print(f"  {line[:58]:<58} {status}")
            if status != 'ok':
                print("    -> sensor said:", ' '.join(resp.replace('mmwDemo:/>', '').split())[:200])
                if line.startswith('sensorStart'):
                    ok = False
    if not ok:
        print("\n!! The sensor did not start. Press its reset button and try again.\n")
    print("[cfg] Done")


class RadarReader(threading.Thread):
    """Background thread: reads the data port and keeps the newest frame."""
    def __init__(self, port, baud=921600):
        super().__init__(daemon=True)
        import serial
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.lock = threading.Lock()
        self.latest = None
        self.frames = 0

    def get(self):
        with self.lock:
            f, self.latest = self.latest, None
            return f

    def run(self):
        buf = bytearray()
        while True:
            try:
                buf += self.ser.read(self.ser.in_waiting or 1)
            except Exception as e:
                print("[serial] read error:", e)
                time.sleep(0.5)
                continue
            while True:
                i = buf.find(MAGIC)
                if i < 0:
                    del buf[:-7]
                    break
                if i:
                    del buf[:i]
                if len(buf) < HEADER_LEN:
                    break
                total = struct.unpack_from('<I', buf, 12)[0]
                if total < HEADER_LEN or total > 200000:
                    del buf[:8]
                    continue
                if len(buf) < total:
                    break
                frame = bytes(buf[:total])
                del buf[:total]
                try:
                    parsed = parse_frame(frame)
                except struct.error:
                    continue
                with self.lock:
                    self.latest = parsed
                    self.frames += 1


class DemoReader:
    """Simulated room with 3 people: they walk, stop, and sometimes vanish
    from the radar for a moment - to show the tracker coping."""
    def __init__(self):
        self.t0 = time.time()
        self.frames = 0
        self.last = 0

    def get(self):
        now = time.time()
        if now - self.last < 0.05:
            return None
        self.last = now
        t = now - self.t0
        sitting = int(t / 12) % 2 == 1                            # P2 sits down every 12 s
        lying = int(t / 15) % 2 == 1                              # P3 lies down every 15 s
        people = [   # x, y, moving?, body top (m), body length on floor (m)
            (1.2 * math.sin(t * 0.35), 2.5 + 0.9 * math.cos(t * 0.3), True, 1.75, 0.3),
            ((-1.0, 1.5) if sitting else (-1.0 + 0.5 * math.sin(t * 0.6), 1.5 + 0.4 * math.sin(t * 0.45)))
            + (not sitting or random.random() < 0.5, 1.2 if sitting else 1.65, 0.4),
            (1.0, 3.5, True, 0.45 if lying else 1.8, 1.7 if lying else 0.3),
        ]
        sensor_h = 1.0                                            # demo sensor height
        pts = []
        for x, y, moving, top, length in people:
            n = random.randint(3, 10) if moving else random.randint(0, 2)
            if random.random() < 0.08:
                n = 0                                             # dropout
            for _ in range(n):
                along = random.uniform(-length / 2, length / 2)
                pts.append((x + along + random.gauss(0, .1), y + random.gauss(0, .12),
                            random.uniform(0.1, top) - sensor_h, 0.3))
        if random.random() < 0.15:                                # noise blip
            pts.append((random.uniform(-2, 2), random.uniform(0.5, 4.5), 0.0, 0.2))
        self.frames += 1
        return self.frames, pts, []


# ==========================================================================
# 3. Geometry and point filtering
# ==========================================================================
def to_world(x, y, z, tilt_deg, height):
    """Undo the downward tilt of a sensor mounted high up.
    Returns floor coordinates: x = left/right, y = forward, z = height."""
    t = math.radians(tilt_deg)
    yw = y * math.cos(t) + z * math.sin(t)
    zw = height - y * math.sin(t) + z * math.cos(t)
    return x, yw, zw


class Background:
    """Empty-room map for static mode. The floor is split into cells; any cell
    that reflects in most empty-room frames is wall/furniture and ignored."""
    CELL = 0.25   # metres

    def __init__(self):
        self.cells = set()
        self.counts = {}
        self.n_frames = 0

    @staticmethod
    def key(x, y):
        return (int(math.floor(x / Background.CELL)), int(math.floor(y / Background.CELL)))

    def add_frame(self, pts):
        self.n_frames += 1
        for k in {self.key(x, y) for x, y in pts}:
            self.counts[k] = self.counts.get(k, 0) + 1

    def finish(self, min_fraction=0.10):
        core = {k for k, c in self.counts.items() if c >= min_fraction * self.n_frames}
        # grow by one cell: static echoes jitter a little
        self.cells = {(i + di, j + dj) for i, j in core for di in (-1, 0, 1) for dj in (-1, 0, 1)}

    def contains(self, x, y):
        return self.key(x, y) in self.cells

    def save(self, path):
        with open(path, 'w') as f:
            json.dump({'cell': self.CELL, 'cells': sorted(self.cells)}, f)

    @classmethod
    def load(cls, path):
        b = cls()
        with open(path) as f:
            b.cells = {tuple(c) for c in json.load(f)['cells']}
        return b


def cluster_points(points, eps, min_pts):
    """Group points closer than eps into blobs; return blob centres."""
    remaining = list(points)
    centres = []
    while remaining:
        group = [remaining.pop()]
        i = 0
        while i < len(group):
            gx, gy = group[i]
            near = [p for p in remaining if (p[0] - gx) ** 2 + (p[1] - gy) ** 2 < eps * eps]
            for p in near:
                remaining.remove(p)
            group += near
            i += 1
        if len(group) >= min_pts:
            centres.append((sum(g[0] for g in group) / len(group),
                            sum(g[1] for g in group) / len(group), len(group)))
    return centres


# ==========================================================================
# 4. Room tracker - fixed ID slots, human-sized boxes
# ==========================================================================
class Person:
    def __init__(self, pid, x, y, now, trail_len):
        self.id = pid
        self.x, self.y = x, y              # position (filtered)
        self.vx = self.vy = 0.0            # walking velocity (m/s)
        self.t = now                       # time of x, y
        self.hits = 0
        self.born = self.last_seen = now
        self.trail = deque([(x, y)], maxlen=trail_len)
        self.n_points = 0
        self.crowded = False               # overlapping another person
        # body shape: this person's recent radar points (dx, dy, height, time)
        self.cloud = deque(maxlen=300)
        self.posture = 'standing'
        self.height = 1.7
        self._pending = (None, now)

    def missing_for(self, now):
        return now - self.last_seen

    def body_points(self, now, window=1.5):
        return [(dx, dy, z) for dx, dy, z, t in self.cloud if now - t < window]

    def is_low(self, now):
        """True if this person's points from the last 0.5 s are all near the
        floor (lying down / getting down) - reacts faster than the posture."""
        zs = sorted(p[2] for p in self.body_points(now, 0.5))
        return len(zs) >= 3 and zs[int(0.9 * (len(zs) - 1))] < 0.8

    def update_posture(self, now):
        """Guess standing / sitting / lying from the HEIGHT of this person's
        radar points (needs --height set correctly). Rough: the sensor only
        gives a handful of points per person."""
        pts = self.body_points(now)
        if len(pts) < 6:
            return
        zs = sorted(p[2] for p in pts)
        top = zs[int(0.9 * (len(zs) - 1))]             # ~ top of the body
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        spread = max(math.hypot(p[0] - cx, p[1] - cy) for p in pts)
        if top >= 1.2:
            guess = 'standing'
        elif top >= 0.65 and spread < 0.9:
            guess = 'sitting'
        else:
            guess = 'lying'
        # only switch after the new posture has held for 1 s (no flicker)
        if guess == self.posture:
            self._pending = (None, now)
        elif self._pending[0] != guess:
            self._pending = (guess, now)
        elif now - self._pending[1] > 1.0:
            self.posture = guess
            self._pending = (None, now)
        self.height = 0.8 * self.height + 0.2 * min(max(top + 0.1, 0.3), 2.2)

    def predicted(self, now):
        """Position now, carried forward along the walking direction."""
        dt = min(now - self.t, 0.2)
        return self.x + self.vx * dt, self.y + self.vy * dt


class RoomTracker:
    """
    max_people : number of ID slots (P1..Pn). IDs are reused, never grow.
    box        : human footprint size in metres (side of the square drawn and
                 used to decide which radar points belong to a person).
    confirm    : frames in a row a new blob must be seen before it gets an ID.
    smoothing  : 0..1, how fast the box follows new measurements.
    forget     : seconds after which a missing person is removed (0 = never).
    """
    def __init__(self, max_people=3, box=0.8, cluster=0.6, min_pts=2, confirm=4,
                 smoothing=0.45, forget=0.0, trail_len=60):
        self.max_people, self.box, self.cluster = max_people, box, cluster
        self.min_pts, self.confirm, self.alpha = min_pts, confirm, smoothing
        self.forget, self.trail_len = forget, trail_len
        self.people = {}
        self.cands = []     # [x, y, frames_seen, last_seen]
        self.beta = 0.03            # how quickly walking direction is learned
        self.crowd_alpha = None     # trust in measurements while two people overlap
        self.coast = 0.5            # seconds a hidden person keeps walking

    def reset(self):
        self.people.clear()
        self.cands.clear()

    # ---- one radar frame ------------------------------------------------
    def update(self, pts, now):
        """pts = [(x, y), ...] radar points on the floor plane."""
        # (a) PREDICT: move everyone along their walking direction to 'now'.
        #     Someone missing for a while is assumed to have stopped.
        for p in self.people.values():
            dt = now - p.t
            if p.missing_for(now) < self.coast:
                p.x += p.vx * dt
                p.y += p.vy * dt
            if p.missing_for(now) > 0.3:
                p.vx *= 0.85
                p.vy *= 0.85
            p.t = now
        # people closer than one box to each other are 'crowded' (crossing)
        plist = list(self.people.values())
        for p in plist:
            p.crowded = any(q is not p and math.hypot(p.x - q.x, p.y - q.y) < self.box
                            for q in plist)

        # (b) ASSOCIATE: each radar point goes to the person whose PREDICTED
        #     position (where they should be, given their walking direction)
        #     is nearest, if it falls within their human-sized box + margin.
        #     Using predictions keeps two people apart when they pass closely.
        owned = {pid: [] for pid in self.people}
        leftover = []
        for q in pts:
            x, y = q[0], q[1]
            best, best_d = None, None
            for pid, p in self.people.items():
                reach = self.box * 0.75 + (0.15 if p.missing_for(now) < 0.5 else 0.0)
                if p.posture == 'lying' or p.is_low(now):
                    reach = max(reach, 1.0)          # a lying body is ~1.7 m long
                d = math.hypot(x - p.x, y - p.y)
                if d < reach and (best_d is None or d < best_d):
                    best, best_d = pid, d
            (owned[best] if best is not None else leftover).append(q)

        # (c) CORRECT each person with the median of their own points
        #     (one point is enough to stay tracked)
        for pid, mine in owned.items():
            if self.people[pid].missing_for(now) > 0.5 and len(mine) < self.min_pts:
                continue        # a lone noise point can't 'find' a missing person
            if mine:
                mx = sorted(q[0] for q in mine)[len(mine) // 2]
                my = sorted(q[1] for q in mine)[len(mine) // 2]
                p = self.people[pid]
                self._move(p, mx, my, now, len(mine))
                for q in mine:                       # remember body shape
                    if len(q) > 2:
                        p.cloud.append((q[0] - p.x, q[1] - p.y, q[2], now))
                p.update_posture(now)

        # (c2) NO DOUBLE IDs: two IDs that stay on the same human for ~1 s
        #      (on the same spot, or both on one lying-down body) are merged:
        #      the newer / weaker ID is removed, the older one keeps going.
        if not hasattr(self, 'pair_time'):
            self.pair_time = {}
        seen_pairs = set()
        for p in plist:
            for q in plist:
                if p.id >= q.id or p.id not in self.people or q.id not in self.people:
                    continue
                d = math.hypot(p.x - q.x, p.y - q.y)
                low = lambda r: r.posture == 'lying' or r.is_low(now)
                if d < 0.35 or (d < 1.3 and low(p) and low(q)):
                    key = (p.id, q.id)
                    seen_pairs.add(key)
                    first = self.pair_time.setdefault(key, now)
                    if now - first > 1.0:
                        weak = q if (q.hits, -q.born) < (p.hits, -p.born) else p
                        del self.people[weak.id]
                        self.pair_time.pop(key, None)
        self.pair_time = {k: v for k, v in self.pair_time.items() if k in seen_pairs}

        # (d) points nobody owns -> blobs -> candidates (lone points ignored)
        for bx, by, _n in cluster_points([(q[0], q[1]) for q in leftover], self.cluster, self.min_pts):
            self._candidate(bx, by, now)
        self.cands = [c for c in self.cands if now - c[3] < 0.35]

        # (d) confirmed candidates get an ID
        for c in sorted(self.cands, key=lambda c: -c[2]):
            if c[2] < self.confirm:
                continue
            self._assign_candidate(c, now)

        # (e) housekeeping
        for pid, p in list(self.people.items()):
            m = p.missing_for(now)
            if p.hits < 10 and m > 3.0:                # short-lived ghost
                del self.people[pid]
            elif m > 2.0 and p.posture == 'lying' and any(
                    q is not p and q.missing_for(now) < 0.4
                    and math.hypot(q.x - p.x, q.y - p.y) < 1.0 for q in self.people.values()):
                del self.people[pid]                   # leftover 'other end' of a lying-down person
            elif self.forget and m > self.forget:
                del self.people[pid]

    def _move(self, p, mx, my, now, n):
        """Alpha-beta filter correction. While two people overlap, their
        measurements are mixed up, so we trust the prediction more and keep
        their walking direction - this carries each person through a crossing."""
        gap = max(now - p.last_seen, 0.05)
        rx, ry = mx - p.x, my - p.y                     # how far off the prediction was
        if gap > 0.5:                                   # re-found after a gap: jump there
            a, b = 0.8, 0.0
        elif p.crowded and self.crowd_alpha is not None:
            a, b = self.crowd_alpha, 0.0
        else:
            a, b = self.alpha, self.beta
        p.x += a * rx
        p.y += a * ry
        p.vx += b * rx / gap
        p.vy += b * ry / gap
        sp = math.hypot(p.vx, p.vy)
        if sp > 1.8:                                    # nobody walks faster indoors
            p.vx, p.vy = p.vx * 1.8 / sp, p.vy * 1.8 / sp
        if gap > 0.5:
            p.vx = p.vy = 0.0
        p.trail.append((p.x, p.y))
        p.hits += 1
        p.n_points = n
        p.last_seen = now

    def _candidate(self, x, y, now):
        near = [c for c in self.cands if math.hypot(c[0] - x, c[1] - y) < self.box]
        if near:
            c = min(near, key=lambda c: math.hypot(c[0] - x, c[1] - y))
            c[0] += 0.5 * (x - c[0])
            c[1] += 0.5 * (y - c[1])
            if c[3] != now:
                c[2] += 1
            c[3] = now
        else:
            self.cands.append([x, y, 1, now])

    def _assign_candidate(self, c, now):
        # the other end of someone lying on the floor is not a new person
        for p in self.people.values():
            if (p.missing_for(now) < 0.4 and math.hypot(p.x - c[0], p.y - c[1]) < 1.3
                    and (p.posture == 'lying' or p.is_low(now))):
                self.cands.remove(c)
                return
        lost = [p for p in self.people.values() if p.missing_for(now) > 0.4]
        free = [i for i in range(1, self.max_people + 1) if i not in self.people]
        # Someone missing? Then this blob is them - give their ID back, so IDs
        # never multiply. A brand-new ID is only made when nobody is missing.
        if lost:
            # someone is missing -> this is (most likely) them. Prefer the
            # nearest missing person, and long-lived tracks over short ghosts.
            p = min(lost, key=lambda p: math.hypot(p.x - c[0], p.y - c[1])
                    - (0.5 if p.hits > 30 else 0))
            p.x, p.y, p.vx, p.vy, p.t = c[0], c[1], 0.0, 0.0, now
            p.last_seen = now
            p.hits += 1
            p.trail.clear()
            p.trail.append((p.x, p.y))
        else:
            if not free:
                return                                  # room full, nobody missing
            p = Person(free[0], c[0], c[1], now, self.trail_len)
            p.hits = self.confirm
            self.people[free[0]] = p
        self.cands.remove(c)


# ==========================================================================
# 5. Display
# ==========================================================================
GREEN = (40, 255, 120)
DIM = (20, 90, 45)
BG = (4, 14, 8)
COLORS = [(255, 80, 80), (80, 180, 255), (255, 210, 60), (200, 100, 255),
          (255, 140, 40), (60, 255, 220)]


class RadarDisplay:
    def draw_figure(self, cx, cy, H, posture, col, phase, walking):
        """Side-view human figure, feet at (cx, cy), H pixels tall.
        posture: 'standing' (legs/arms swing when walking), 'sitting', 'lying'."""
        pg, s = self.pg, self.screen
        lw = max(2, H // 18)
        r = max(3, H // 9)                                   # head radius

        def seg(a, b):
            pg.draw.line(s, col, (int(a[0]), int(a[1])), (int(b[0]), int(b[1])), lw)

        if posture == 'lying':
            L = H * 0.95                                     # body length
            head = (cx - L / 2 + r, cy - r)
            neck = (cx - L / 2 + 2 * r, cy - r * 0.8)
            hip = (cx + L * 0.1, cy - r * 0.6)
            pg.draw.circle(s, col, (int(head[0]), int(head[1])), r, 0)
            seg(neck, hip)
            seg(hip, (cx + L / 2, cy - r * 0.3))             # legs
            seg(hip, (cx + L / 2 - r, cy - r * 0.1))
            seg((neck[0] + r, neck[1]), (neck[0] + L * 0.3, cy - r * 0.2))   # arm
            return
        if posture == 'sitting':
            hip = (cx - H * 0.12, cy - H * 0.32)
            sh = (hip[0], hip[1] - H * 0.36)
            knee = (hip[0] + H * 0.28, hip[1])
            foot = (knee[0], cy)
            pg.draw.circle(s, col, (int(sh[0]), int(sh[1] - r * 1.4)), r, 0)
            seg(sh, hip)
            seg(hip, knee)
            seg(knee, foot)
            seg((sh[0], sh[1] + H * 0.05), (knee[0] - H * 0.05, hip[1] - H * 0.08))   # arm on lap
            chair = tuple(c // 2 for c in col)                # a hint of a chair
            pg.draw.line(s, chair, (int(hip[0] - H * 0.08), int(hip[1] + lw)),
                         (int(knee[0]), int(hip[1] + lw)), max(1, lw // 2))
            pg.draw.line(s, chair, (int(hip[0] - H * 0.08), int(hip[1] + lw)),
                         (int(hip[0] - H * 0.08), int(cy)), max(1, lw // 2))
            return
        # standing / walking
        swing = math.sin(phase) * H * 0.14 if walking else 0.0
        hip = (cx, cy - H * 0.47)
        sh = (cx, cy - H * 0.78)
        pg.draw.circle(s, col, (int(cx), int(sh[1] - r * 1.4)), r, 0)
        seg(sh, hip)
        seg(hip, (cx + swing, cy))                           # legs
        seg(hip, (cx - swing, cy))
        seg(sh, (cx - swing * 0.8 - H * 0.04, cy - H * 0.47))  # arms
        seg(sh, (cx + swing * 0.8 + H * 0.04, cy - H * 0.47))

    def draw_body_view(self, tracker, now):
        """Panels on the right: each person's own radar points seen from the
        side (left-right vs height) - the 'shape' the sensor detected."""
        pg = self.pg
        pw, ph = 190, 230
        x0 = self.w - pw - 15
        people = sorted(tracker.people.values(), key=lambda p: p.id)[:3]
        for i, p in enumerate(people):
            y0 = 15 + i * (ph + 12)
            col = COLORS[(p.id - 1) % len(COLORS)]
            panel = pg.Rect(x0, y0, pw, ph)
            pg.draw.rect(self.screen, (8, 24, 14), panel)
            pg.draw.rect(self.screen, DIM, panel, 1)
            # 2.2 m tall, 2 m wide view; floor at the bottom
            k = (ph - 50) / 2.2
            gx, gy = x0 + pw // 2, y0 + ph - 18
            pg.draw.line(self.screen, DIM, (x0 + 8, gy), (x0 + pw - 8, gy), 1)
            for hm in (1, 2):
                yy = int(gy - hm * k)
                pg.draw.line(self.screen, (15, 50, 28), (x0 + 8, yy), (x0 + pw - 8, yy), 1)
                self.screen.blit(self.font.render(f"{hm}m", True, (30, 80, 45)), (x0 + 4, yy - 18))
            # faint silhouette of the guessed posture at the estimated height
            fig_h = int(p.height * k) if p.posture == 'standing' else int(1.75 * k)
            self.draw_figure(gx, gy, fig_h, p.posture, tuple(c // 4 for c in col), 0.0, False)
            # the actual radar points belonging to this person
            for dx, _dy, z in p.body_points(now):
                px, py = int(gx + dx * k), int(gy - z * k)
                if x0 < px < x0 + pw and y0 + 24 < py < gy + 2:
                    pg.draw.circle(self.screen, col, (px, py), 3)
            lost = p.missing_for(now) > 0.6
            txt = f"P{p.id} {'not seen' if lost else p.posture} ~{p.height:.1f}m"
            self.screen.blit(self.font.render(txt, True, col), (x0 + 6, y0 + 4))

    def __init__(self, max_range, fov, fullscreen, size, room=None, style='box', body_view=False):
        import pygame
        self.style, self.body_view = style, body_view
        self.phase = {}
        self.pg = pygame
        pygame.init()
        pygame.display.set_caption("Human Radar v2 - IWR6843ISK")
        flags = pygame.FULLSCREEN if fullscreen else 0
        self.screen = pygame.display.set_mode((0, 0) if fullscreen else size, flags)
        pygame.mouse.set_visible(not fullscreen)
        self.w, self.h = self.screen.get_size()
        self.max_range, self.fov, self.room = max_range, fov, room
        self.origin = (self.w // 2, self.h - 40)
        half = math.radians(fov / 2)
        self.scale = min((self.h - 110) / max_range,
                         (self.w / 2 - 30) / (max_range * math.sin(half)))
        self.font = pygame.font.SysFont('monospace', 18, bold=True)
        self.big = pygame.font.SysFont('monospace', 30, bold=True)
        self.huge = pygame.font.SysFont('monospace', 44, bold=True)
        self.sweep = 0.0
        self.grid = self._make_grid()

    def xy(self, x, y):
        return (int(self.origin[0] + x * self.scale), int(self.origin[1] - y * self.scale))

    def _make_grid(self):
        pg = self.pg
        surf = pg.Surface((self.w, self.h))
        surf.fill(BG)
        half = self.fov / 2
        ox, oy = self.origin
        for r in range(1, int(self.max_range) + 1):
            rad = r * self.scale
            rect = pg.Rect(ox - rad, oy - rad, 2 * rad, 2 * rad)
            pg.draw.arc(surf, DIM, rect, math.radians(90 - half), math.radians(90 + half), 1)
            lx, ly = self.xy(r * math.sin(math.radians(half)), r * math.cos(math.radians(half)))
            surf.blit(self.font.render(f"{r}m", True, DIM), (lx + 4, ly - 10))
        for a in range(-int(half), int(half) + 1, 15):
            ar = math.radians(a)
            pg.draw.line(surf, DIM, self.origin,
                         self.xy(self.max_range * math.sin(ar), self.max_range * math.cos(ar)), 1)
        if self.room:
            rw, rd = self.room
            x0, y0 = self.xy(-rw / 2, rd)
            x1, y1 = self.xy(rw / 2, 0)
            pg.draw.rect(surf, (60, 140, 90), pg.Rect(x0, y0, x1 - x0, y1 - y0), 2)
            surf.blit(self.font.render("room", True, (60, 140, 90)), (x0 + 4, y0 + 4))
        pg.draw.circle(surf, GREEN, self.origin, 6)
        return surf

    def draw(self, tracker, raw_pts, info, now, banner=None, bg_cells=None):
        pg = self.pg
        self.screen.blit(self.grid, (0, 0))

        if bg_cells:
            cs = Background.CELL * self.scale
            for i, j in bg_cells:
                x0, y0 = self.xy(i * Background.CELL, (j + 1) * Background.CELL)
                pg.draw.rect(self.screen, (25, 45, 30), pg.Rect(x0, y0, cs + 1, cs + 1))

        for x, y in raw_pts:
            pg.draw.circle(self.screen, (90, 140, 100), self.xy(x, y), 2)

        side = max(8, int(tracker.box * self.scale))
        active = 0
        for p in sorted(tracker.people.values(), key=lambda p: p.id):
            col = COLORS[(p.id - 1) % len(COLORS)]
            lost = p.missing_for(now) > 0.6
            shade = tuple(c // 3 for c in col) if lost else col
            trail = [self.xy(x, y) for x, y in p.trail]
            if len(trail) > 1:
                pg.draw.lines(self.screen, tuple(c // 2 for c in shade), False, trail, 2)
            cx, cy = self.xy(*p.predicted(now))
            box = pg.Rect(cx - side // 2, cy - side // 2, side, side)
            if not lost:
                active += 1
            if self.style in ('box', 'both'):
                if lost:
                    pg.draw.rect(self.screen, shade, box, 2)
                else:
                    fill = pg.Surface((side, side), pg.SRCALPHA)
                    fill.fill((*col, 60))
                    self.screen.blit(fill, box.topleft)
                    pg.draw.rect(self.screen, col, box, 3)
                    pg.draw.circle(self.screen, col, (cx, cy), 5)
            if self.style in ('figure', 'both'):
                # walking animation: legs/arms swing with distance walked
                speed = math.hypot(p.vx, p.vy) if not lost else 0.0
                self.phase[p.id] = self.phase.get(p.id, 0.0) + speed * 0.4
                fig_h = int(side * 2.0 * min(max(p.height / 1.75, 0.6), 1.2))
                # floor shadow at the person's spot, figure stands on it
                pg.draw.ellipse(self.screen, tuple(c // 3 for c in shade),
                                pg.Rect(cx - side // 2, cy - side // 6, side, side // 3), 0 if not lost else 1)
                self.draw_figure(cx, cy, fig_h, p.posture, shade, self.phase[p.id], speed > 0.15)
            if lost:
                label = f"P{p.id} still?"
            else:
                label = f"P{p.id} {math.hypot(p.x, p.y):.1f}m"
                if self.style != 'box':
                    label += f" {p.posture}"
            self.screen.blit(self.font.render(label, True, shade), (box.right + 6, box.top))

        if self.body_view:
            self.draw_body_view(tracker, now)

        n = len(tracker.people)
        self.screen.blit(self.big.render(f"PEOPLE: {n}", True, GREEN), (20, 15))
        if n:
            self.screen.blit(self.font.render(f"moving/seen: {active}   still/hidden: {n - active}",
                                              True, GREEN), (20, 52))
        self.screen.blit(self.font.render(info, True, DIM), (20, 76))
        if banner:
            t = self.huge.render(banner, True, (255, 220, 80))
            self.screen.blit(t, (self.w // 2 - t.get_width() // 2, self.h // 3))
        pg.display.flip()

    def keys(self):
        out = set()
        for e in self.pg.event.get():
            if e.type == self.pg.QUIT:
                out.add('quit')
            elif e.type == self.pg.KEYDOWN:
                if e.key in (self.pg.K_ESCAPE, self.pg.K_q):
                    out.add('quit')
                elif e.key == self.pg.K_r:
                    out.add('reset')
                elif e.key == self.pg.K_c:
                    out.add('calibrate')
        return out


# ==========================================================================
# 6. Main program
# ==========================================================================
def main():
    ap = argparse.ArgumentParser(description="Human radar v2 for IWR6843ISK")
    g = ap.add_argument_group('sensor')
    g.add_argument('--cli-port', help='config port (auto if omitted)')
    g.add_argument('--data-port', help='data port (auto if omitted)')
    g.add_argument('--cfg', help='sensor config (default radar.cfg, or radar_static.cfg with --static)')
    g.add_argument('--no-config', action='store_true', help="don't send config (already running)")
    g.add_argument('--demo', action='store_true', help='simulated people, no sensor needed')
    g = ap.add_argument_group('mounting / room')
    g.add_argument('--height', type=float, default=1.0, help='sensor height above floor (m)')
    g.add_argument('--tilt', type=float, default=0.0, help='downward tilt in degrees')
    g.add_argument('--room-width', type=float, help='room width (m), sensor centred on one wall')
    g.add_argument('--room-depth', type=float, help='room depth (m) in front of the sensor')
    g = ap.add_argument_group('tracking')
    g.add_argument('--max-people', type=int, default=100, help='ID slots P1..Pn (default 3)')
    g.add_argument('--box', type=float, default=0.8, help='human box size in metres (default 0.8)')
    g.add_argument('--cluster-size', type=float, default=0.6, help='max gap between points of one person')
    g.add_argument('--min-pts', type=int, default=2, help='points needed to start a NEW person')
    g.add_argument('--confirm', type=int, default=4, help='frames a new person must be seen first')
    g.add_argument('--forget', type=float, default=0.0,
                   help='remove a missing person after N seconds (0 = never, default)')
    g = ap.add_argument_group('static mode (people standing still)')
    g.add_argument('--static', action='store_true',
                   help='detect still people: clutter removal OFF + empty-room background')
    g.add_argument('--calibrate', action='store_true', help='re-scan the empty room now')
    g.add_argument('--calib-seconds', type=float, default=10.0)
    g = ap.add_argument_group('display')
    g.add_argument('--range', type=float, default=6.0)
    g.add_argument('--fov', type=float, default=120.0)
    g.add_argument('--show-points', action='store_true', help='draw raw radar points')
    g.add_argument('--show-background', action='store_true', help='draw the empty-room map')
    g.add_argument('--style', choices=['box', 'figure', 'both'], default='box',
                   help='how people are drawn: box, human figure (standing/sitting/lying), or both')
    g.add_argument('--body-view', action='store_true',
                   help="side panels showing each person's radar points by height")
    g.add_argument('--fullscreen', action='store_true')
    g.add_argument('--size', default='1200x800')
    args = ap.parse_args()

    cfg = args.cfg or os.path.join(HERE, 'radar_static.cfg' if args.static else 'radar.cfg')
    bg_path = os.path.join(HERE, 'background.json')

    # --- sensor -----------------------------------------------------------
    if args.demo:
        reader = DemoReader()
    else:
        if not (args.cli_port and args.data_port):
            args.cli_port, args.data_port = find_ports()
        print(f"[ports] config={args.cli_port}  data={args.data_port}")
        if not args.no_config:
            if not os.path.exists(cfg):
                sys.exit(f"Config file not found: {cfg}")
            send_config(args.cli_port, cfg)
        reader = RadarReader(args.data_port)
        reader.start()

    # --- static-mode background ------------------------------------------
    background = None
    calib = None                    # active calibration: [Background, end_time]
    if args.static and not args.demo:
        if args.calibrate or not os.path.exists(bg_path):
            calib = [Background(), None]
        else:
            background = Background.load(bg_path)
            print(f"[static] loaded empty-room map ({len(background.cells)} cells). Press C to re-scan.")

    room = (args.room_width, args.room_depth) if args.room_width and args.room_depth else None
    w, h = (int(v) for v in args.size.lower().split('x'))
    disp = RadarDisplay(args.range, args.fov, args.fullscreen, (w, h), room,
                        style=args.style, body_view=args.body_view)
    tracker = RoomTracker(max_people=args.max_people, box=args.box, cluster=args.cluster_size,
                          min_pts=args.min_pts, confirm=args.confirm, forget=args.forget)
    clock = disp.pg.time.Clock()
    raw_xy, mode = [], 'waiting for data...'

    while True:
        now = time.time()
        k = disp.keys()
        if 'quit' in k:
            break
        if 'reset' in k:
            tracker.reset()
        if 'calibrate' in k and args.static:
            calib = [Background(), None]

        frame = reader.get()
        if frame:
            _fn, points, targets = frame
            pts = []
            for x, y, z, v in points:
                wx, wy, wz = to_world(x, y, z, args.tilt, args.height)
                if room and not (abs(wx) <= room[0] / 2 and 0.2 <= wy <= room[1]):
                    continue                       # outside the room -> ghost
                pts.append((wx, wy, wz, v))

            if calib is not None:                  # scanning the empty room
                if calib[1] is None:
                    calib[1] = now + 3 + args.calib_seconds   # 3 s to leave
                if now > calib[1] - args.calib_seconds:
                    calib[0].add_frame([(p[0], p[1]) for p in pts])
                if now >= calib[1]:
                    calib[0].finish()
                    background = calib[0]
                    background.save(bg_path)
                    print(f"[static] empty-room map saved ({len(background.cells)} cells)")
                    calib = None
                    tracker.reset()
            else:
                if background is not None:
                    # keep moving points, and still points that aren't furniture
                    pts = [p for p in pts if abs(p[3]) > 0.05 or not background.contains(p[0], p[1])]
                if targets:                         # TI people-tracking firmware
                    mode = 'sensor tracking'
                    xy = [to_world(t[1], t[2], t[3], args.tilt, args.height)[:2] for t in targets]
                    xy += [p[:3] for p in pts]
                else:
                    mode = 'static mode' if background is not None else 'motion mode'
                    xy = [p[:3] for p in pts]
                tracker.update(xy, now)
            raw_xy = [(p[0], p[1]) for p in pts]

        banner = None
        if calib is not None:
            left = (calib[1] or now + 3 + args.calib_seconds) - now
            banner = (f"LEAVE THE ROOM... {left - args.calib_seconds:.0f}"
                      if left > args.calib_seconds else f"SCANNING EMPTY ROOM {left:.0f}s")
        info = f"{mode} | frames {reader.frames} | {clock.get_fps():.0f} fps | R reset  C rescan  ESC quit"
        disp.draw(tracker, raw_xy if args.show_points else [], info, now, banner,
                  background.cells if (background and args.show_background) else None)
        clock.tick(30)

    disp.pg.quit()


if __name__ == '__main__':
    main()
