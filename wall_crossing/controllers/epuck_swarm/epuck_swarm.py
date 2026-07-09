"""Decentralized e-puck controller for the Wall Crossing Challenge.

Uses ONLY onboard sensing: 8 IR proximity sensors, 8 light sensors, wheel
odometry (proprioception) and a short-range radio (Emitter range = 1.0 m).
No global positions, no supervisor data.

Finite state machine:
  SEEK      phototaxis toward the light (east) + dispersion + avoidance
  FOLLOW    wall-following along the dividing wall, hole search + queueing
  ALIGN     rotate to put the wall on the chosen side
  CONFIRM   advance half a hole width to centre on a detected gap
  TRAVERSE  pass through the one-robot-wide hole
  CLEAR     move away from the exit, broadcast recruitment beacons
  PARK      approach the light and stop out of the way
  DONE      motors off
  MANEUVER  generic open-loop rotate/backup primitives (U-turns, escapes)

Algorithm variants (WC_ALGO):
  A -- radio disabled entirely: pure emergent coordination through
       phototaxis, wall-following and physical interference (baseline).
  B -- DEFAULT. Dispersion / congestion avoidance (negative feedback
       only): mutual repulsion spreads robots along the wall, and a robot
       whose way is blocked by another robot (radio ping ahead) U-turns
       away after a short wait and searches elsewhere, with an inhibition
       memory. An "in-hole" broadcast acts as a local mutex so robots do
       not pile into an occupied hole. The swarm spreads itself over all
       k holes although k is unknown (response-threshold task allocation).
  C -- B plus recruitment (positive feedback): robots that cross a hole
       broadcast beacons and neighbours steer toward them (ant-pheromone /
       bee-dance analogue). Evaluated and found SLOWER than B: attraction
       re-crowds the bottleneck that dispersion is trying to relieve.
"""

import math
import os
import random
import struct

from controller import Robot

# ----------------------------------------------------------------- messages
MSG_PING = 1      # "I am here" heartbeat
MSG_INHOLE = 2    # "I am inside a hole right now"
MSG_HOLE = 3      # "a hole is here" recruitment beacon (sent while at/near it)

# --------------------------------------------------------------- parameters
P = {
    "TIME_STEP": 64,          # controller period [ms]
    "MAX_SPEED": 6.28,        # rad/s
    "CRUISE": 6.28,
    "FOLLOW_SPEED": 6.0,
    "TRAVERSE_SPEED": 4.5,

    # proximity sensor thresholds (raw e-puck values; lookupTable:
    # 4095 at contact, ~600 @1.5cm, ~235 @3cm, ~67 @7cm, 0 beyond 7cm)
    "PS_DETECT": 100.0,       # something within ~5 cm
    "PS_NEAR": 250.0,         # within ~3 cm
    "PS_SIDE_SET": 350.0,     # wall-follow lateral set-point (~2 cm)
    "PS_GAP": 75.0,           # side sensor below this -> gap candidate
    "PS_CORRIDOR": 300.0,     # both side sensors above this -> inside a hole

    # light  (raw ls: 4095 = dark, 0 = saturated; usable irradiance [1,2])
    "LS_DARK": 4095.0,
    "ARRIVE_BRIGHT": 4060.0,  # brightness=LS_DARK-min(ls); saturation zone
                              # is only reachable on the right side (see .wbt)
    "PARK_BRIGHT": 3950.0,    # required to switch off after parking; above
                              # the maximum brightness on the left side

    # geometry / odometry
    "WHEEL_RADIUS": 0.0205,
    "AXLE": 0.052,
    "HOLE_HALF": 0.053,       # ~half hole width, advance after gap edge
    "TRAVERSE_DIST": 0.16,    # odometric distance to clear the wall
    "CLEAR_DIST": 0.35,

    # radio / swarm
    "PING_PERIOD": 0.4,       # s
    "BEACON_PERIOD": 0.2,
    "NEIGHBOR_TTL": 1.5,      # s
    "RECRUIT_TTL": 1.5,
    "RECRUIT_TIME": 5.0,      # s of HOLE beacons after crossing
    "ROBOT_FRONT_DIST": 0.13, # m: ping closer than this in front = queue ahead
    "ROBOT_FRONT_ANG": 1.2,   # rad half-angle of "in front" sector
    "CROWD_DIST": 0.40,       # m: neighbours counted as crowd
    "QUEUE_BASE_WAIT": 5.0,   # C: s before considering abandoning
    "QUEUE_WAIT_PER_ROBOT": 3.0,
    "B_QUEUE_WAIT": 1.2,      # B: s blocked by a robot before U-turning away
                              # (overridable via WC_BQW for tuning)
    "INHIBIT_TIME": 8.0,      # s of ignoring recruitment after abandoning
    "DISPERSE_DIST": 0.25,    # m mutual repulsion range during SEEK

    # watchdog
    "STUCK_TIME": 6.0,        # s without progress
    "STUCK_DIST": 0.025,      # m
}

# e-puck sensor bearings [rad], index = sensor number (ps/ls share layout)
SENSOR_ANGLE = [-0.30, -0.80, -1.57, -2.64, 2.64, 1.57, 0.80, 0.30]

P["B_QUEUE_WAIT"] = float(os.environ.get("WC_BQW", P["B_QUEUE_WAIT"]))

ALGO = os.environ.get("WC_ALGO", "B").upper()
RADIO = ALGO in ("B", "C")   # A runs with the radio fully disabled
DEBUG = os.environ.get("WC_DEBUG", "0") == "1"


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def ang_norm(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class SwarmEpuck:
    def __init__(self):
        self.robot = Robot()
        self.name = self.robot.getName()
        self.id = int(self.name[1:]) if self.name[1:].isdigit() else 0
        self.rng = random.Random(self.id * 7919 + 13)
        self.dt = P["TIME_STEP"] / 1000.0

        self.left = self.robot.getDevice("left wheel motor")
        self.right = self.robot.getDevice("right wheel motor")
        for m in (self.left, self.right):
            m.setPosition(float("inf"))
            m.setVelocity(0)

        self.ps = [self.robot.getDevice(f"ps{i}") for i in range(8)]
        self.ls = [self.robot.getDevice(f"ls{i}") for i in range(8)]
        for s in self.ps + self.ls:
            s.enable(P["TIME_STEP"])

        self.enc_l = self.robot.getDevice("left wheel sensor")
        self.enc_r = self.robot.getDevice("right wheel sensor")
        self.enc_l.enable(P["TIME_STEP"])
        self.enc_r.enable(P["TIME_STEP"])

        self.tx = self.robot.getDevice("rtx")
        self.rx = self.robot.getDevice("rrx")
        self.rx.enable(P["TIME_STEP"])

        # local (relative) odometry -- proprioception only
        self.ox = self.oy = self.oth = 0.0
        self.prev_el = self.prev_er = None

        # neighbour table: id -> dict(time, type, bearing, dist)
        self.neighbors = {}
        self.last_ping = -1.0
        self.last_beacon = -1.0

        self.state = "SEEK"
        self.follow_side = None        # "R" or "L" (side the wall is on)
        self.queue_wait = 0.0
        self.inhibit_until = -1.0
        self.recruit_until = -1.0      # while > t, broadcast HOLE beacons
        self.maneuver = []             # list of ("rot",dtheta)/("fwd",d,spd)
        self.maneuver_ref = None
        self.after_maneuver = "SEEK"
        self.confirm_start = None
        self.confirm_hold = 0.0
        self.traverse_start = None
        self.traverse_block = 0.0
        self.corridor_seen = False
        self.corridor_l = False
        self.corridor_r = False
        self.clear_start = None
        self.park_start = None
        self.wall_lost = 0.0
        self.wrong_way = 0.0

        # stuck watchdog
        self.wd_pos = (0.0, 0.0)
        self.wd_time = 0.0

    # ------------------------------------------------------------- low level
    def t(self):
        return self.robot.getTime()

    def drive(self, l, r):
        self.left.setVelocity(clamp(l, -P["MAX_SPEED"], P["MAX_SPEED"]))
        self.right.setVelocity(clamp(r, -P["MAX_SPEED"], P["MAX_SPEED"]))

    def update_odometry(self):
        el, er = self.enc_l.getValue(), self.enc_r.getValue()
        if self.prev_el is None:
            self.prev_el, self.prev_er = el, er
            return
        dl = (el - self.prev_el) * P["WHEEL_RADIUS"]
        dr = (er - self.prev_er) * P["WHEEL_RADIUS"]
        self.prev_el, self.prev_er = el, er
        d = (dl + dr) / 2.0
        self.oth = ang_norm(self.oth + (dr - dl) / P["AXLE"])
        self.ox += d * math.cos(self.oth)
        self.oy += d * math.sin(self.oth)

    def read_radio(self):
        now = self.t()
        while self.rx.getQueueLength() > 0:
            data = self.rx.getBytes()
            if len(data) == 2:
                typ, rid = struct.unpack("<Bb", data)
                d = self.rx.getEmitterDirection()
                bearing = math.atan2(d[1], d[0])
                s = self.rx.getSignalStrength()
                dist = 1.0 / math.sqrt(s) if s > 0 else 1.0
                self.neighbors[rid] = {
                    "time": now, "type": typ, "bearing": bearing, "dist": dist}
            self.rx.nextPacket()
        # drop stale entries
        self.neighbors = {k: v for k, v in self.neighbors.items()
                          if now - v["time"] < P["NEIGHBOR_TTL"]}

    def send(self, typ):
        self.tx.send(struct.pack("<Bb", typ, self.id))

    def heartbeat(self):
        """Periodic broadcasts, depending on state."""
        if not RADIO:
            return
        now = self.t()
        if self.state == "TRAVERSE":
            if now - self.last_beacon > P["BEACON_PERIOD"]:
                self.send(MSG_INHOLE)
                self.last_beacon = now
        elif now < self.recruit_until:
            if now - self.last_beacon > P["BEACON_PERIOD"]:
                self.send(MSG_HOLE)
                self.last_beacon = now
        elif self.state in ("SEEK", "FOLLOW", "ALIGN", "CONFIRM"):
            if now - self.last_ping > P["PING_PERIOD"]:
                self.send(MSG_PING)
                self.last_ping = now

    # ------------------------------------------------------------ perception
    def light_info(self):
        """Return (bearing_to_light, brightness) from the 8 light sensors."""
        vx = vy = 0.0
        best = 0.0
        for i in range(8):
            b = max(0.0, P["LS_DARK"] - self.ls[i].getValue())
            best = max(best, b)
            vx += b * math.cos(SENSOR_ANGLE[i])
            vy += b * math.sin(SENSOR_ANGLE[i])
        bearing = math.atan2(vy, vx) if (vx or vy) else 0.0
        return bearing, best

    def prox(self):
        return [s.getValue() for s in self.ps]

    def robot_in_front(self):
        """A neighbour's radio ping very close in the front sector?"""
        if not RADIO:
            return False
        now = self.t()
        for nb in self.neighbors.values():
            if (now - nb["time"] < P["NEIGHBOR_TTL"]
                    and nb["dist"] < P["ROBOT_FRONT_DIST"]
                    and abs(nb["bearing"]) < P["ROBOT_FRONT_ANG"]):
                return True
        return False

    def recruit_signal(self):
        """Freshest HOLE/INHOLE beacon => (bearing, dist), else None.

        Only algorithm C steers toward holes (attraction); B uses the radio
        exclusively for dispersion and mutual exclusion."""
        if ALGO != "C" or self.t() < self.inhibit_until:
            return None
        best = None
        now = self.t()
        for nb in self.neighbors.values():
            if nb["type"] in (MSG_HOLE, MSG_INHOLE) \
                    and now - nb["time"] < P["RECRUIT_TTL"]:
                if best is None or nb["time"] > best["time"]:
                    best = nb
        if best:
            return best["bearing"], best["dist"]
        return None

    def crowd_size(self):
        return sum(1 for nb in self.neighbors.values()
                   if nb["dist"] < P["CROWD_DIST"])

    # ------------------------------------------------------------- maneuvers
    def start_maneuver(self, steps, after):
        self.maneuver = list(steps)
        self.maneuver_ref = None
        self.after_maneuver = after
        self.set_state("MANEUVER")

    def run_maneuver(self):
        if not self.maneuver:
            self.set_state(self.after_maneuver)
            self.drive(0, 0)
            return
        kind = self.maneuver[0][0]
        if self.maneuver_ref is None:
            self.maneuver_ref = (self.ox, self.oy, self.oth)
        rx, ry, rth = self.maneuver_ref
        if kind == "rot":
            target = self.maneuver[0][1]
            turned = ang_norm(self.oth - rth)
            rem = ang_norm(target - turned)
            if abs(rem) < 0.04:
                self.maneuver.pop(0)
                self.maneuver_ref = None
                return
            # proportional speed avoids overshoot-oscillation at the target
            s = clamp(4.0 * rem, -3.0, 3.0)
            if abs(s) < 0.4:
                s = 0.4 if s > 0 else -0.4
            self.drive(-s, s)
        elif kind == "fwd":
            dist, spd = self.maneuver[0][1], self.maneuver[0][2]
            gone = math.hypot(self.ox - rx, self.oy - ry)
            if gone >= abs(dist):
                self.maneuver.pop(0)
                self.maneuver_ref = None
                return
            v = spd if dist > 0 else -spd
            self.drive(v, v)

    # ----------------------------------------------------------------- state
    def set_state(self, s):
        if DEBUG and s != self.state:
            print(f"[{self.name}] t={self.t():7.2f} {self.state} -> {s}",
                  flush=True)
        if s == "FOLLOW":
            self.queue_wait = 0.0
        if s == "CONFIRM":
            self.confirm_hold = 0.0
        self.state = s

    def side_ps(self):
        """(side sensor, front-side sensor) values for the follow side."""
        if self.follow_side == "R":
            return self.ps[2].getValue(), self.ps[1].getValue()
        return self.ps[5].getValue(), self.ps[6].getValue()

    # -------------------------------------------------------------- behaviors
    def do_seek(self, ps, light_bearing, brightness):
        if brightness > P["ARRIVE_BRIGHT"]:
            self.set_state("PARK")
            return
        # already inside a hole by lucky alignment? (walls on both sides)
        if (ps[2] > P["PS_CORRIDOR"] and ps[5] > P["PS_CORRIDOR"]
                and max(ps[0], ps[7]) < P["PS_NEAR"]):
            self.follow_side = self.follow_side or self.rng.choice(["R", "L"])
            self.traverse_start = None
            self.set_state("TRAVERSE")
            # the entry condition IS corridor evidence -- record it now,
            # the thin wall slab may already be behind the side sensors
            # by the next control step
            self.do_traverse(ps, light_bearing, brightness)
            self.corridor_l = self.corridor_r = True
            return
        target = light_bearing
        if brightness <= 0.0:
            # dark zone (far west corners): biased random walk until the
            # light gradient becomes readable
            target = self.rng.uniform(-0.5, 0.5)
        rec = self.recruit_signal()
        if rec:
            target = rec[0]
        # dispersion: repulsion from very close neighbours (spreads the swarm
        # along the wall so several holes are searched in parallel)
        if RADIO and not rec:
            rvx = math.cos(target)
            rvy = math.sin(target)
            for nb in self.neighbors.values():
                if nb["dist"] < P["DISPERSE_DIST"]:
                    w = 0.8 * (1.0 - nb["dist"] / P["DISPERSE_DIST"])
                    rvx -= w * math.cos(nb["bearing"])
                    rvy -= w * math.sin(nb["bearing"])
            target = math.atan2(rvy, rvx)

        front = max(ps[0], ps[7])
        front_side = max(ps[1], ps[6])
        if front > P["PS_NEAR"]:
            if self.robot_in_front():
                # traffic: creep and steer slightly around
                self.drive(1.5, 0.5)
                return
            if brightness <= 0.0 or abs(light_bearing) > 2.2:
                # no light cue / light behind us: this is the west or a side
                # wall, not the dividing wall -- turn away and keep seeking
                self.start_maneuver(
                    [("rot", self.rng.choice([-1, 1])
                      * self.rng.uniform(2.2, 3.1))], "SEEK")
                return
            # the dividing wall: start following it; pick the direction
            # toward the recruitment beacon if any, else random
            if rec:
                self.follow_side = "R" if rec[0] < 0 else "L"
            else:
                self.follow_side = self.rng.choice(["R", "L"])
            self.set_state("ALIGN")
            return
        # steer toward target bearing, Braitenberg-avoid on the way
        turn = clamp(2.5 * target, -3.5, 3.5)
        avoid = 0.004 * (ps[0] + ps[1] - ps[7] - ps[6])
        base = P["CRUISE"] - 0.004 * front_side
        self.drive(base + turn + avoid * 3, base - turn - avoid * 3)

    def do_align(self, ps):
        """Rotate in place until the wall sits on the follow side."""
        side, _ = self.side_ps()
        front = max(ps[0], ps[7])
        if front < P["PS_DETECT"] and side > P["PS_DETECT"]:
            self.set_state("FOLLOW")
            return
        s = 2.5 if self.follow_side == "R" else -2.5
        self.drive(-s, s)   # R: rotate left so the wall ends up on the right

    def do_follow(self, ps, brightness, light_bearing):
        if brightness > P["ARRIVE_BRIGHT"]:
            self.set_state("PARK")
            return
        side, front_side = self.side_ps()
        front = max(ps[0], ps[7])

        # wall lost for much longer than a gap transit -> re-seek
        if side < P["PS_GAP"]:
            self.wall_lost += self.dt
            if self.wall_lost > 2.5:
                self.wall_lost = 0.0
                self.set_state("SEEK")
                return
        else:
            self.wall_lost = 0.0

        # moving away from the light (e.g. along the north/south arena wall
        # toward the west): U-turn, flip the follow side
        if brightness > 0 and abs(light_bearing) > 2.4:
            self.wrong_way += self.dt
            if self.wrong_way > 0.8:
                self.wrong_way = 0.0
                self.follow_side = "L" if self.follow_side == "R" else "R"
                self.start_maneuver([("rot", math.pi)], "FOLLOW")
                return
        else:
            self.wrong_way = 0.0

        # queueing: another robot directly ahead (radio ping, not a wall)
        if self.robot_in_front():
            self.drive(0, 0)
            self.queue_wait += self.dt
            if ALGO == "C":
                # C waits patiently near an advertised hole
                limit = (P["QUEUE_BASE_WAIT"]
                         + P["QUEUE_WAIT_PER_ROBOT"]
                         * max(0, self.crowd_size() - 1)
                         + self.rng.uniform(0, 2))
            else:
                # B: informed U-turn -- the blocked spot is being served,
                # so quickly go search elsewhere (negative feedback)
                limit = P["B_QUEUE_WAIT"] + self.rng.uniform(0, 0.8)
            if RADIO and self.queue_wait > limit:
                # negative feedback: abandon the crowded hole
                self.inhibit_until = self.t() + P["INHIBIT_TIME"]
                self.follow_side = "L" if self.follow_side == "R" else "R"
                self.start_maneuver([("rot", math.pi)], "FOLLOW")
            return
        self.queue_wait = max(0.0, self.queue_wait - self.dt)

        # recruitment: hole beacon behind us -> turn around
        rec = self.recruit_signal()
        if rec and abs(rec[0]) > 1.9 and rec[1] > 0.15:
            self.follow_side = "L" if self.follow_side == "R" else "R"
            self.start_maneuver([("rot", math.pi)], "FOLLOW")
            return

        # inside corner: turn ~90 deg away from the blocking wall, keeping
        # the same follow side -- this hands the robot over from an arena
        # wall onto the dividing wall (and vice versa) like classic
        # wall-following
        if front > P["PS_NEAR"]:
            turn = math.pi / 2 if self.follow_side == "R" else -math.pi / 2
            self.start_maneuver([("rot", turn)], "FOLLOW")
            return

        # gap in the wall?
        if side < P["PS_GAP"] and front_side < P["PS_GAP"]:
            self.confirm_start = (self.ox, self.oy)
            self.set_state("CONFIRM")
            return

        # lateral P-control on the side distance
        err = (P["PS_SIDE_SET"] - side) / P["PS_SIDE_SET"]  # >0: too far
        steer = clamp(1.8 * err, -1.6, 1.6)
        if self.follow_side == "R":
            self.drive(P["FOLLOW_SPEED"] + steer, P["FOLLOW_SPEED"] - steer)
        else:
            self.drive(P["FOLLOW_SPEED"] - steer, P["FOLLOW_SPEED"] + steer)

    def do_confirm(self, ps):
        """Advance ~half a hole width past the gap edge, then turn in."""
        # entry mutex: while a neighbour reports being inside a hole right
        # here, hold instead of entering (holes fit one robot at a time);
        # bounded hold so a stale signal cannot pin us forever
        now = self.t()
        if self.confirm_hold < 4.0:
            for nb in self.neighbors.values():
                if (nb["type"] == MSG_INHOLE and now - nb["time"] < 0.8
                        and nb["dist"] < 0.30 and abs(nb["bearing"]) < 1.4):
                    self.confirm_hold += self.dt
                    self.drive(0, 0)
                    return
        side, _ = self.side_ps()
        gone = math.hypot(self.ox - self.confirm_start[0],
                          self.oy - self.confirm_start[1])
        if side > P["PS_NEAR"]:
            self.confirm_hold = 0.0
            self.set_state("FOLLOW")     # false alarm, wall came back
            return
        if gone >= P["HOLE_HALF"]:
            turn = -math.pi / 2 if self.follow_side == "R" else math.pi / 2
            self.traverse_start = None
            self.start_maneuver([("rot", turn)], "TRAVERSE")
            return
        self.drive(P["FOLLOW_SPEED"], P["FOLLOW_SPEED"])

    def do_traverse(self, ps, light_bearing, brightness):
        if self.traverse_start is None:
            self.traverse_start = (self.ox, self.oy, self.oth)
            self.traverse_block = 0.0
            self.traverse_wrongway = 0.0
            self.entry_brightness = brightness
            self.corridor_seen = False
            self.corridor_l = False
            self.corridor_r = False
        sx, sy, sth = self.traverse_start
        # displacement PROJECTED on the entry heading: pivoting or drifting
        # sideways/backwards must not count as progress
        gone = ((self.ox - sx) * math.cos(sth)
                + (self.oy - sy) * math.sin(sth))
        # evidence of walls on BOTH sides = a real hole. Each side may fire
        # in a different step (diagonal passes let one side ray escape
        # through the opening). Vetoed while a radio ping shows a robot at
        # touching distance BESIDE us (squeezing between queued robots must
        # not count -- a queue follower BEHIND us is fine).
        robot_beside = any(
            nb["dist"] < 0.12
            and abs(abs(nb["bearing"]) - math.pi / 2) < 0.7
            for nb in self.neighbors.values())
        if not robot_beside:
            if ps[2] > P["PS_GAP"]:
                self.corridor_r = True
            if ps[5] > P["PS_GAP"]:
                self.corridor_l = True
        self.corridor_seen = self.corridor_l and self.corridor_r
        # a real crossing moves TOWARD the light; sustained light-behind
        # means we got turned around -- abort without signalling
        if brightness > 0 and abs(light_bearing) > 1.9:
            self.traverse_wrongway += self.dt
            if self.traverse_wrongway > 0.6:
                if DEBUG:
                    print(f"[{self.name}] t={self.t():7.2f} traverse abort: "
                          f"wrong way", flush=True)
                self.set_state("SEEK")
                return
        else:
            self.traverse_wrongway = 0.0
        front = max(ps[0], ps[7])
        if front > P["PS_NEAR"] * 1.5:
            self.traverse_block += self.dt
            if self.traverse_block > 3.0:
                # persistently blocked (mis-detected gap or robot): back out
                back = math.pi / 2 if self.follow_side == "R" else -math.pi / 2
                self.start_maneuver(
                    [("fwd", -0.06, 3.0), ("rot", back)], "FOLLOW")
                return
            # clipped a gap edge: pivot away from the closer side to
            # re-centre instead of freezing
            s = 1.2 if (ps[0] + ps[1]) > (ps[7] + ps[6]) else -1.2
            self.drive(-s, s)
            return
        self.traverse_block = 0.0
        if gone >= P["TRAVERSE_DIST"]:
            # accept only with corridor evidence AND a brightness gain
            # (the light gradient must increase across an eastward crossing);
            # final validation happens at the end of CLEAR
            if (not self.corridor_seen
                    or brightness < self.entry_brightness + 100):
                if DEBUG:
                    print(f"[{self.name}] t={self.t():7.2f} traverse "
                          f"rejected: corridor={self.corridor_seen} "
                          f"gain={brightness - self.entry_brightness:.0f}",
                          flush=True)
                self.set_state("SEEK")
                return
            self.clear_start = (self.ox, self.oy)
            self.set_state("CLEAR")
            return
        # centre in the gap: steer away from whichever edge is closer
        err = clamp(0.0015 * ((ps[0] + ps[1]) - (ps[7] + ps[6])), -1.5, 1.5)
        v = P["TRAVERSE_SPEED"]
        self.drive(v - err, v + err)

    def do_clear(self, ps, light_bearing, brightness):
        gone = math.hypot(self.ox - self.clear_start[0],
                          self.oy - self.clear_start[1])
        if gone >= P["CLEAR_DIST"]:
            # final crossing validation: a real crossing + 35 cm toward the
            # light always ends in near-saturation, which is unreachable on
            # the left side. Only now start recruiting others to the hole.
            if brightness < P["ARRIVE_BRIGHT"]:
                self.set_state("SEEK")
                return
            self.recruit_until = self.t() + P["RECRUIT_TIME"]
            self.park_start = self.t()
            self.set_state("PARK")
            return
        turn = clamp(2.0 * light_bearing, -2.5, 2.5)
        avoid = 0.004 * (ps[0] + ps[1] - ps[7] - ps[6])
        self.drive(P["CRUISE"] + turn + avoid * 3,
                   P["CRUISE"] - turn - avoid * 3)

    def do_park(self, ps, light_bearing, brightness):
        if self.park_start is None:
            self.park_start = self.t()
        near_robot = self.robot_in_front()
        front = max(ps[0], ps[7])
        stop = (front > P["PS_NEAR"] or near_robot
                or self.t() - self.park_start > 15.0)
        if stop:
            # switch off ONLY when provably near the light (right side);
            # this brightness level is geometrically unreachable on the left
            if brightness >= P["PARK_BRIGHT"]:
                self.drive(0, 0)
                self.set_state("DONE")
                return
            if front > P["PS_NEAR"]:
                # blocked but not near the light: we are NOT on the target
                # side after all -- resume the mission
                self.park_start = None
                self.set_state("SEEK")
                return
            self.park_start = self.t()   # robot jam far from light: retry
        turn = clamp(2.0 * light_bearing, -2.5, 2.5)
        avoid = 0.004 * (ps[0] + ps[1] - ps[7] - ps[6])
        self.drive(P["CRUISE"] + turn + avoid * 3,
                   P["CRUISE"] - turn - avoid * 3)

    # -------------------------------------------------------------- watchdog
    def check_stuck(self):
        if self.state in ("DONE", "MANEUVER"):
            self.wd_pos = (self.ox, self.oy)
            self.wd_time = self.t()
            return
        if self.t() - self.wd_time > P["STUCK_TIME"]:
            moved = math.hypot(self.ox - self.wd_pos[0],
                               self.oy - self.wd_pos[1])
            if moved < P["STUCK_DIST"]:
                if DEBUG:
                    print(f"[{self.name}] t={self.t():7.2f} STUCK -> escape",
                          flush=True)
                ang = self.rng.uniform(-2.4, 2.4)
                self.start_maneuver(
                    [("fwd", -0.05, 3.0), ("rot", ang)], "SEEK")
            self.wd_pos = (self.ox, self.oy)
            self.wd_time = self.t()

    # ------------------------------------------------------------------ main
    def run(self):
        while self.robot.step(P["TIME_STEP"]) != -1:
            self.update_odometry()
            self.read_radio()
            self.heartbeat()
            ps = self.prox()
            light_bearing, brightness = self.light_info()

            if self.state == "MANEUVER":
                self.run_maneuver()
            elif self.state == "SEEK":
                self.do_seek(ps, light_bearing, brightness)
            elif self.state == "ALIGN":
                self.do_align(ps)
            elif self.state == "FOLLOW":
                self.do_follow(ps, brightness, light_bearing)
            elif self.state == "CONFIRM":
                self.do_confirm(ps)
            elif self.state == "TRAVERSE":
                self.do_traverse(ps, light_bearing, brightness)
            elif self.state == "CLEAR":
                self.do_clear(ps, light_bearing, brightness)
            elif self.state == "PARK":
                self.do_park(ps, light_bearing, brightness)
            elif self.state == "DONE":
                self.drive(0, 0)

            self.check_stuck()


if __name__ == "__main__":
    SwarmEpuck().run()
