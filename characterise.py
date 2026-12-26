"""Characterises the stage with the microscope picture as the ruler: the encoders are what is checked.
MOVES THE STAGE, except with --sim and for `report`.

    ./characterise.sh all                      every test, about 25 min (Ctrl-C, any key or BOOT stops)
    ./characterise.sh accuracy --range 1.0     one test; see --help for the settings
    ./characterise.sh all --sim                simulated stage and picture with known errors; nothing moves
    ./characterise.sh report logs/char_...     makes the report of a run again

Tests, after the PI / ISO 230-2 and ISO 9283 procedures (static: move, settle, then average the picture):
    noise     standing still: picture noise floor, encoder noise, drift
    scale     +-d steps in x and y: picture px per encoder um -> camera rotation, x/y scale error, squareness
    accuracy  targets along x and along y, forward and back, several cycles: M, B, R, A, linearity, straightness
    repeat    one point approached many times from each side: ISO 9283 repeatability RP, backlash
    steps     staircases of 0.05 .. 2 um: the smallest step that really happens
    settle    steps of 5 .. 100 um, picture at 30 fps: settling time and overshoot
    path      a square and a circle at constant speed: how far the picture path is from the asked path

Each run writes logs/char_<time>/: stream.csv (every encoder line and every picture position), points.csv
(one row per static measurement), run.json, and then report.md with plots. The picture only sees x and y.
"""
import argparse
import bisect
import csv
import json
import math
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np  # noqa: E402

from arrows import Track  # noqa: E402

LOGS = os.path.join(HERE, "logs")
SCALE_FILE = os.path.join(HERE, "scale.json")  # um per px, from a bond pad (Set scale in the arrows window)
CALIBRATION_FILE = os.path.join(HERE, "char_calibration.json")  # written by the scale test, used by the others
FRAME_SIZE = (1920, 1080)
DEADBAND_UM = (0.52, 1.31)  # firmware REST_IN / REST_OUT (0.002 / 0.005 deg) at 3.82 deg per mm
CYCLES_MM = (1.885, 3.04)  # one motor electrical cycle (7.2 deg) and one encoder pattern (11.6 deg) at the stage
TESTS = ("noise", "scale", "accuracy", "repeat", "steps", "settle", "path")


class Stopped(Exception):
    pass


# ---------------------------------------------------------------- recording

class Recorder:
    """Everything that is measured, with times on one clock (s)."""

    def __init__(self):
        self.enc = []  # t, moving, goal x y z, measured x y z (mm)
        self.opt = []  # t, x, y (px of the full frame, how far the picture has moved), response
        self.opt_t = []
        self.enc_t = []
        self.points = []
        self.segments = []  # test, label, t0, t1, extra

    def add_enc(self, t, place):
        self.enc.append([t, int(place.moving), *place.goal, *place.measured])
        self.enc_t.append(t)

    def add_opt(self, t, x, y, response):
        self.opt.append([t, x, y, response])
        self.opt_t.append(t)

    def window(self, t0, t1):
        e = np.array(self.enc[bisect.bisect_left(self.enc_t, t0):bisect.bisect_right(self.enc_t, t1)]).reshape(-1, 8)
        o = np.array(self.opt[bisect.bisect_left(self.opt_t, t0):bisect.bisect_right(self.opt_t, t1)]).reshape(-1, 4)
        return e, o

    def save(self, folder):
        with open(os.path.join(folder, "stream.csv"), "w", newline="") as file:
            w = csv.writer(file)
            w.writerow(["kind", "t", "a", "b", "c", "d", "e", "f", "g"])
            rows = [["E", *r] for r in self.enc] + [["O", *r] for r in self.opt]
            rows.sort(key=lambda r: r[1])
            w.writerows(rows)
        with open(os.path.join(folder, "points.csv"), "w", newline="") as file:
            w = csv.DictWriter(file, fieldnames=list(POINT_FIELDS))
            w.writeheader()
            w.writerows(self.points)
        with open(os.path.join(folder, "segments.json"), "w") as file:
            json.dump(self.segments, file)


POINT_FIELDS = ("test", "label", "axis", "cycle", "index", "direction", "tx", "ty", "tz", "t0", "t1",
                "ex", "ey", "ez", "ex_sd", "ey_sd", "ox", "oy", "ox_sd", "oy_sd", "frames", "response")


def load_run(folder):
    enc, opt = [], []
    with open(os.path.join(folder, "stream.csv")) as file:
        for row in csv.DictReader(file):
            if row["kind"] == "E":
                enc.append([float(row[k]) for k in ("t", "a", "b", "c", "d", "e", "f", "g")])
            else:
                opt.append([float(row[k]) for k in ("t", "a", "b", "c")])
    with open(os.path.join(folder, "points.csv")) as file:
        points = [{k: (v if k in ("test", "label", "axis", "direction") else float(v or "nan")) for k, v in r.items()}
                  for r in csv.DictReader(file)]
    with open(os.path.join(folder, "segments.json")) as file:
        segments = json.load(file)
    with open(os.path.join(folder, "run.json")) as file:
        run = json.load(file)
    return np.array(enc).reshape(-1, 8), np.array(opt).reshape(-1, 4), points, segments, run


# ---------------------------------------------------------------- the real stage

class RealRig:
    """The stage over USB and the microscope; the stage is read all the time so the keep-alive goes out."""

    def __init__(self, rec, box):
        from micromanipulator.manipulator import Manipulator

        self.rec, self.box = rec, box
        self.stage = Manipulator()
        self.keyboard = None
        self.lock = threading.Lock()
        self.new_opt = []
        self.running = True
        self.camera_error = None

    def now(self):
        return time.monotonic()

    def _film(self):
        try:
            from microscope import Microscope

            track = Track()
            with Microscope(waiting=5) as microscope:
                while self.running:
                    stamp, image = microscope.read(10)
                    x, y = track.add(image)
                    with self.lock:
                        self.new_opt.append((stamp, x, y, track.response))
        except Exception as error:  # noqa: BLE001 - reported where the run stops
            self.camera_error = error

    def open(self):
        from micromanipulator.board import MOTORS, BoardError
        from micromanipulator.console import Keyboard, ask, require_encoders
        from micromanipulator.scripts.stage import look, start_centred

        threading.Thread(target=self._film, daemon=True).start()
        self.stage.connect()
        if not look(self.stage):
            require_encoders(self.stage.status.encoder_mask, MOTORS)
            raise BoardError("This board has no saved calibration. Stop here and ask; do not calibrate")
        deadline = time.monotonic() + 10
        while not self.new_opt:
            if self.camera_error or time.monotonic() > deadline:
                raise RuntimeError(f"no microscope picture: {self.camera_error or 'nothing came in 10 s'}")
            time.sleep(0.05)
        print(f"\nThe stage moves, within +-{self.box * 1000:.0f} um of the middle. Sample in focus, nothing in the way.")
        ask("Press ENTER to start (any key, Ctrl-C or the BOOT button stops) ")
        self.keyboard = Keyboard().__enter__()
        start_centred(self.stage, self.keyboard)
        self.stage.set_box(self.box)

    def send_goal(self, target, speed):
        self.stage.board.send(f"g,{target[0]:.5f},{target[1]:.5f},{target[2]:.5f},{speed:.5f}")

    def step(self):
        if self.keyboard and self.keyboard.key():
            raise Stopped
        if self.camera_error:
            raise RuntimeError(f"microscope stopped: {self.camera_error}")
        place = self.stage.read()
        now = time.monotonic()
        if place:
            self.rec.add_enc(now, place)
        with self.lock:
            fresh, self.new_opt = self.new_opt, []
        for sample in fresh:
            self.rec.add_opt(*sample)
        return place

    def close(self):
        self.running = False
        try:
            if self.stage.board.serial:
                self.stage.board.send("x")
        finally:
            self.stage.disconnect()
            if self.keyboard:
                self.keyboard.__exit__(None, None, None)


# ---------------------------------------------------------------- the simulated stage

class SimPlace:
    def __init__(self, moving, goal, measured):
        self.moving, self.goal, self.measured = moving, goal, measured


class SimRig:
    """A made-up stage with known faults, seen through the real tracker, on a clock that runs as fast as it can.
    The report of a --sim run should find these numbers again."""

    TRUTH = dict(um_per_px=0.40, camera_deg=3.0, scale_x=1.02, scale_y=0.99, squareness_deg=0.5,
                 backlash_um=(1.5, 0.8), stick_um=0.3, cyclic_um=0.6, cyclic_mm=0.47, enc_noise_um=0.02,
                 drift_um_per_min=(0.3, -0.2), pixel_noise=0.05)

    def __init__(self, rec, box, seed=1):
        import cv2

        self.cv2, self.rec, self.box, self.t = cv2, rec, box, 0.0
        self.rng = np.random.default_rng(seed)
        self.track = Track()
        T = self.TRUTH
        reach = int((box * 1000 * 1.1) / T["um_per_px"]) + 50
        h, w = FRAME_SIZE[1] + 2 * reach, FRAME_SIZE[0] + 2 * reach
        tex = cv2.GaussianBlur((self.rng.random((h, w)) * 255).astype(np.uint8), (0, 0), 3)
        self.texture, self.reach = cv2.normalize(tex, None, 0, 255, cv2.NORM_MINMAX), reach
        self.goal, self.start, self.target, self.speed, self.gone, self.v = np.zeros(3), np.zeros(3), np.zeros(3), 0.1, 0.0, 0.0
        self.enc = np.zeros(3)
        self.contact = np.zeros(2)  # where the stage really is after the play, um
        self.next_frame, self.next_enc = 0.0, 0.0
        a, q = math.radians(T["camera_deg"]), math.radians(T["squareness_deg"])
        self.cam = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        self.mech = np.array([[T["scale_x"], -math.sin(q) * T["scale_y"]], [0.0, math.cos(q) * T["scale_y"]]])

    def open(self):
        print("SIMULATION: nothing moves. Known faults:", json.dumps(self.TRUTH))

    def now(self):
        return self.t

    def send_goal(self, target, speed):
        if max(map(abs, target)) > self.box + 1e-9:
            raise RuntimeError(f"outside the box: {target}")
        self.start, self.target, self.speed, self.gone, self.v = self.goal.copy(), np.array(target, float), speed, 0.0, 0.0

    def true_um(self):
        """Where the stage really is in x, y (um): mechanism errors after the encoder."""
        T = self.TRUTH
        motor = self.enc[:2] * 1000
        for i in range(2):  # play between the motor and the stage
            half = T["backlash_um"][i] / 2
            self.contact[i] = min(max(self.contact[i], motor[i] - half), motor[i] + half)
        cyc = T["cyclic_um"] * np.sin(2 * np.pi * self.enc[:2] / T["cyclic_mm"])
        drift = np.array(T["drift_um_per_min"]) * self.t / 60
        return self.mech @ (self.contact + cyc) + drift

    def step(self):
        import kinematics

        dt = 0.01
        self.t += dt
        length = float(np.linalg.norm(self.target - self.start))
        moving = False
        if self.gone < length:
            self.gone, self.v = kinematics.smooth_step(self.gone, self.v, length, self.speed, 5.0, dt)
            moving = self.gone < length
        self.goal = self.start + (self.target - self.start) * (min(1.0, self.gone / length) if length else 1.0)
        T = self.TRUTH
        err = self.goal - self.enc  # the horn sticks until the field pulls it more than stick_um
        stuck = np.abs(err) * 1000 < T["stick_um"]
        self.enc = np.where(stuck, self.enc, self.goal - np.sign(err) * T["stick_um"] / 2000 * (0 if moving else 1))
        measured = self.enc + self.rng.normal(0, T["enc_noise_um"] / 1000, 3)
        place = SimPlace(moving, list(self.goal), list(measured))
        self.rec.add_enc(self.t, place)
        if self.t >= self.next_frame:
            self.next_frame += 1 / 30
            px = self.cam @ self.true_um() / T["um_per_px"]
            x0, y0 = self.reach - px[0], self.reach - px[1]
            m = np.float32([[1, 0, -x0], [0, 1, -y0]])
            frame = self.cv2.warpAffine(self.texture, m, FRAME_SIZE, flags=self.cv2.INTER_LINEAR)
            frame = np.clip(frame + self.rng.normal(0, T["pixel_noise"] * 40, frame.shape), 0, 255).astype(np.uint8)
            x, y = self.track.add(self.cv2.cvtColor(frame, self.cv2.COLOR_GRAY2BGR))
            self.rec.add_opt(self.t, x, y, self.track.response)
        return place

    def close(self):
        pass


# ---------------------------------------------------------------- moving and measuring

def goto(rig, target, speed, settle):
    """One straight move, then `settle` s standing still."""
    target = [float(v) for v in target]
    rig.send_goal(target, speed)
    start = rig.now()
    deadline = start + 20 + 3 * max(map(abs, target)) / speed
    while True:
        place = rig.step()
        if rig.now() > deadline:
            raise RuntimeError("the move did not finish")
        if place and not place.moving and max(abs(a - b) for a, b in zip(place.goal, target)) < 2e-4 and rig.now() > start + 0.05:
            break
    t = rig.now()
    while rig.now() - t < settle:
        rig.step()


def measure(rig, rec, seconds, **info):
    """Averages encoders and picture over `seconds` while standing still; stores one point."""
    t0 = rig.now()
    while rig.now() - t0 < seconds:
        rig.step()
    e, o = rec.window(t0, rig.now())
    target = info.pop("target")
    row = dict(info, tx=target[0], ty=target[1], tz=target[2], t0=t0, t1=rig.now(), frames=len(o))
    if len(e):
        row.update(ex=e[:, 5].mean(), ey=e[:, 6].mean(), ez=e[:, 7].mean(), ex_sd=e[:, 5].std(), ey_sd=e[:, 6].std())
    if len(o):
        row.update(ox=o[:, 1].mean(), oy=o[:, 2].mean(), ox_sd=o[:, 1].std(), oy_sd=o[:, 2].std(), response=o[:, 3].min())
    rec.points.append(row)
    return row


def run_tests(rig, rec, args):
    mm = 1e-3
    s, hold, sp = args.settle, args.hold, args.speed

    def at(axis, value):
        p = [0.0, 0.0, 0.0]
        p[axis] = value
        return p

    def segment(test, label, t0, **extra):
        rec.segments.append(dict(test=test, label=label, t0=t0, t1=rig.now(), **extra))

    goto(rig, [0, 0, 0], sp, s)
    for test in args.tests:
        print(f"\n{test} ...", flush=True)
        t_test = rig.now()
        if test == "noise":
            goto(rig, [0, 0, 0], sp, 1.0)
            t0 = rig.now()
            while rig.now() - t0 < args.noise_s:
                rig.step()
            segment("noise", "still", t0)
        elif test == "scale":
            d = args.scale_um * mm
            for cycle in range(3):
                for axis in (0, 1):
                    for index, value in enumerate((0, d, 0, -d)):
                        goto(rig, at(axis, value), sp, s)
                        measure(rig, rec, hold, test="scale", label=f"{'xy'[axis]}{value * 1000:+.0f}", axis="xy"[axis],
                                cycle=cycle, index=index, direction="", target=at(axis, value))
        elif test == "accuracy":
            r, over = args.range, args.over_um * mm
            targets = np.linspace(-r, r, args.targets)
            for axis in args.axes:
                for cycle in range(args.cycles):
                    goto(rig, at(axis, -r - over), sp, s)
                    for i, v in enumerate(targets):
                        goto(rig, at(axis, v), sp, s)
                        measure(rig, rec, hold, test="accuracy", label="", axis="xy"[axis], cycle=cycle, index=i, direction="up", target=at(axis, v))
                    goto(rig, at(axis, r + over), sp, s)
                    for i in reversed(range(len(targets))):
                        goto(rig, at(axis, targets[i]), sp, s)
                        measure(rig, rec, hold, test="accuracy", label="", axis="xy"[axis], cycle=cycle, index=i, direction="down", target=at(axis, targets[i]))
                    print(f"   {'xy'[axis]} cycle {cycle + 1}/{args.cycles}", flush=True)
                goto(rig, [0, 0, 0], sp, s)
        elif test == "repeat":
            d = args.repeat_um * mm
            for axis in args.axes:
                for j in range(args.repeats):
                    for direction, side in (("up", -1), ("down", 1)):
                        goto(rig, at(axis, side * d), sp, 0.1)
                        goto(rig, [0, 0, 0], sp, s)
                        measure(rig, rec, hold, test="repeat", label="", axis="xy"[axis], cycle=j, index=0, direction=direction, target=[0, 0, 0])
        elif test == "steps":
            for axis in args.axes:
                goto(rig, at(axis, -50 * mm), sp, 0.1)
                pos = 0.0
                goto(rig, at(axis, pos), sp, s)
                for direction, sign in (("up", 1), ("down", -1)):
                    if sign < 0:  # take up the backlash before stepping down
                        goto(rig, at(axis, pos + 50 * mm), sp, 0.1)
                        goto(rig, at(axis, pos), sp, s)
                    for size in args.step_sizes:
                        measure(rig, rec, hold, test="steps", label=f"{size}", axis="xy"[axis], cycle=0, index=0, direction=direction, target=at(axis, pos))
                        for k in range(1, args.step_count + 1):
                            pos += sign * size * mm
                            goto(rig, at(axis, pos), 0.01, s)
                            measure(rig, rec, hold, test="steps", label=f"{size}", axis="xy"[axis], cycle=0, index=k, direction=direction, target=at(axis, pos))
                goto(rig, [0, 0, 0], sp, s)
        elif test == "settle":
            for axis in args.axes:
                for size in args.settle_um:
                    for j in range(3):
                        for sign in (1, -1):
                            goto(rig, at(axis, (size if sign < 0 else 0) * mm), sp, 0.6)
                            t0 = rig.now()
                            goto(rig, at(axis, (size if sign > 0 else 0) * mm), sp, 1.2)
                            segment("settle", f"{size}", t0, axis="xy"[axis], sign=sign, size_um=size)
                goto(rig, [0, 0, 0], sp, s)
        elif test == "path":
            r = args.path_um * mm
            square = [(-r, -r), (r, -r), (r, r), (-r, r), (-r, -r)]
            circle = [(r * math.cos(a), r * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 73)]
            for name, corners in (("square", square), ("circle", circle)):
                goto(rig, [*corners[0], 0], sp, s)
                measure(rig, rec, hold, test="path", label=name, axis="", cycle=0, index=0, direction="", target=[*corners[0], 0])
                t0 = rig.now()
                for x, y in corners[1:]:
                    goto(rig, [x, y, 0], args.path_speed, 0.0)
                segment("path", name, t0, corners=[list(c) for c in corners])
                goto(rig, [*corners[0], 0], sp, s)
            goto(rig, [0, 0, 0], sp, s)
        print(f"   {test} done in {rig.now() - t_test:.0f} s", flush=True)


# ---------------------------------------------------------------- analysis

def calibration(points, umpx):
    """Picture px per encoder um from the scale test: M (2x2) with px = M @ um + c."""
    rows = [p for p in points if p["test"] == "scale" and not math.isnan(p["ox"])]
    if len(rows) < 6:
        return None
    um = np.array([[p["ex"], p["ey"]] for p in rows]) * 1000
    px = np.array([[p["ox"], p["oy"]] for p in rows])
    a = np.hstack([um, np.ones((len(um), 1))])
    sol, *_ = np.linalg.lstsq(a, px, rcond=None)
    m = sol[:2].T
    resid = px - a @ sol
    u, _, vt = np.linalg.svd(m)
    rot = u @ vt  # the nearest rotation (or mirror) from stage axes to picture axes
    k_enc = 1 / np.mean(np.linalg.norm(m, axis=0))  # um per px if the encoders were right
    k = umpx or k_enc
    cx, cy = m[:, 0], m[:, 1]
    square = math.degrees(math.acos(abs(cx @ cy) / np.linalg.norm(cx) / np.linalg.norm(cy)))
    return dict(M=m.tolist(), rot=rot.tolist(), um_per_px=k, um_per_px_from_encoders=k_enc, pad_scale=bool(umpx),
                camera_deg=math.degrees(math.atan2(cx[1], cx[0])), mirrored=bool(np.linalg.det(m) < 0),
                scale_x=float(np.linalg.norm(cx) * k), scale_y=float(np.linalg.norm(cy) * k),
                squareness_deg=float(90 - square), resid_um=float(np.sqrt((resid ** 2).sum(1).mean()) * k), n=len(rows))


def to_stage_um(cal, px):
    """Picture movement (px) -> stage x, y movement (um), using only a rotation and the pad scale."""
    return (np.array(cal["rot"]).T @ np.asarray(px, float).T).T * cal["um_per_px"]


def iso_axis(dev, idx, direction, cycles):
    """PI / ISO 230-2 numbers from deviations dev (um) at target index idx, direction 'up'/'down'."""
    m = int(idx.max()) + 1
    up = [dev[(idx == i) & (direction == "up")] for i in range(m)]
    dn = [dev[(idx == i) & (direction == "down")] for i in range(m)]
    mu, md = np.array([a.mean() for a in up]), np.array([a.mean() for a in dn])
    su = np.array([a.std(ddof=1) if len(a) > 1 else np.nan for a in up])
    sd = np.array([a.std(ddof=1) if len(a) > 1 else np.nan for a in dn])
    mean = (mu + md) / 2
    b = mu - md
    r_i = np.nanmax(np.vstack([su + sd + np.abs(b), 2 * su, 2 * sd]), axis=0)
    return dict(mean_up=mu, mean_down=md, s_up=su, s_down=sd, mean=mean,
                M=float(mean.max() - mean.min()), B=float(np.abs(b).max()), B_mean=float(abs(b.mean())),
                R=float(np.nanmax(r_i)), R_uni=float(np.nanmax(np.r_[su, sd])), R_uni_mean=float((np.nanmean(su) + np.nanmean(sd)) / 2),
                A=float(np.nanmax(np.r_[mu + su, md + sd]) - np.nanmin(np.r_[mu - su, md - sd])))


def report(folder):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    enc, opt, points, segments, run = load_run(folder)
    umpx = run.get("umpx") or 0.0
    lines = [f"# Stage characterisation, {run['started']}", "",
             f"{'SIMULATION with known faults: ' + json.dumps(run['truth']) if run.get('sim') else 'Real stage.'}  "
             f"Tests: {', '.join(run['tests'])}. Settle {run['settle']} s, then {run['hold']} s averaged per point.", ""]
    notes = []
    cal = calibration(points, umpx)
    if cal:
        with open(os.path.join(folder, "calibration.json"), "w") as file:
            json.dump(cal, file)
    elif os.path.exists(CALIBRATION_FILE):
        with open(CALIBRATION_FILE) as file:
            cal = json.load(file)
        if umpx:
            cal["um_per_px"], cal["pad_scale"] = umpx, True
        lines += ["Calibration taken from the last scale test (`char_calibration.json`).", ""]
    if not cal:
        lines += ["**No scale test in this run and none saved: picture distances are not converted. Run `scale` first.**"]
        with open(os.path.join(folder, "report.md"), "w") as file:
            file.write("\n".join(lines) + "\n")
        return os.path.join(folder, "report.md")
    k = cal["um_per_px"]

    def fig(name):
        path = os.path.join(folder, name)
        plt.tight_layout()
        plt.savefig(path, dpi=110)
        plt.close("all")
        return name

    # noise ----------------------------------------------------------------
    seg = [s for s in segments if s["test"] == "noise"]
    noise_um = None
    if seg:
        s = seg[0]
        o = opt[(opt[:, 0] >= s["t0"]) & (opt[:, 0] <= s["t1"])]
        e = enc[(enc[:, 0] >= s["t0"]) & (enc[:, 0] <= s["t1"])]
        st = to_stage_um(cal, o[:, 1:3] - o[0, 1:3])
        t = o[:, 0] - o[0, 0]
        slope = np.polyfit(t, st, 1)[0] * 60
        detr = st - np.outer(t, np.polyfit(t, st, 1)[0])
        frames_per_hold = max(1, int(run["hold"] * 30))
        n = len(detr) // frames_per_hold
        held = detr[: n * frames_per_hold].reshape(n, frames_per_hold, 2).mean(1) if n > 2 else detr
        noise_um = float(np.linalg.norm(held.std(0)))
        es = e[:, 5:7].std(0) * 1000
        lines += ["## Noise floor and drift (standing still)", "",
                  "| | x | y |", "|---|---|---|",
                  f"| picture, one frame (um, 1 sd) | {detr[:, 0].std():.3f} | {detr[:, 1].std():.3f} |",
                  f"| picture, {run['hold']} s average (um, 1 sd) | {held[:, 0].std():.3f} | {held[:, 1].std():.3f} |",
                  f"| encoders (um, 1 sd) | {es[0]:.3f} | {es[1]:.3f} |",
                  f"| drift (um per min) | {slope[0]:+.3f} | {slope[1]:+.3f} |", "",
                  f"Lowest response of the tracker: {o[:, 3].min():.2f} (below 0.1 means little to lock on to).", ""]
        notes.append(f"Measurement floor: one averaged point is good to about {noise_um:.3f} um (1 sd); numbers below "
                     f"about 3x that ({3 * noise_um:.2f} um) are at the limit of this setup.")
        if np.abs(slope).max() > 0.5:
            notes.append(f"Drift of {np.abs(slope).max():.2f} um/min: warm up 20-30 min (motors on, holding) before the "
                         "accuracy test, and keep the room steady; the accuracy numbers are drift-corrected.")
        plt.figure(figsize=(8, 3))
        plt.plot(t, st[:, 0], lw=0.7, label="x")
        plt.plot(t, st[:, 1], lw=0.7, label="y")
        plt.xlabel("s")
        plt.ylabel("picture, um")
        plt.legend()
        plt.title("Standing still")
        lines += [f"![noise]({fig('noise.png')})", ""]

    # scale ----------------------------------------------------------------
    lines += ["## Scale and orientation", "",
              f"From {cal['n']} points. Picture scale {k:.4f} um/px "
              f"({'from a bond pad, Set scale in the arrows window' if cal['pad_scale'] else 'NOT from a pad: taken from the encoders, so scale errors cannot be seen'}).", "",
              "| | |", "|---|---|",
              f"| camera rotation against stage x | {cal['camera_deg']:+.2f} deg{' (mirrored)' if cal['mirrored'] else ''} |",
              f"| stage x: picture um per encoder um | {cal['scale_x']:.4f} ({(cal['scale_x'] - 1) * 100:+.2f} %) |",
              f"| stage y: picture um per encoder um | {cal['scale_y']:.4f} ({(cal['scale_y'] - 1) * 100:+.2f} %) |",
              f"| squareness of x to y | {cal['squareness_deg']:+.3f} deg |",
              f"| scale the encoders imply | {cal['um_per_px_from_encoders']:.4f} um/px |",
              f"| fit residual | {cal['resid_um']:.3f} um rms |", ""]
    if cal["pad_scale"]:
        worst = max(abs(cal["scale_x"] - 1), abs(cal["scale_y"] - 1))
        notes.append(f"Scale: the encoders are off by {(cal['scale_x'] - 1) * 100:+.2f} % in x and {(cal['scale_y'] - 1) * 100:+.2f} % "
                     f"in y against the pad. A click on a pad edge is good to about 1 px in ~{100 / k:.0f} px, i.e. "
                     f"+-{100 * k / 100:.1f} %: {'well above' if worst > 2 * k / 100 else 'within'} that. For a better absolute "
                     "scale, measure across several pads (pitch) or use a stage micrometer slide.")
    if abs(cal["squareness_deg"]) > 0.1:
        notes.append(f"x and y are {abs(cal['squareness_deg']):.2f} deg out of square: over 1 mm that is "
                     f"{math.radians(abs(cal['squareness_deg'])) * 1000:.1f} um. It comes from the delta geometry "
                     "(arm lengths, ball seats), not the camera; it can be corrected in software with the matrix in calibration.json.")

    # accuracy -------------------------------------------------------------
    rows = [p for p in points if p["test"] == "accuracy" and not math.isnan(p["ox"])]
    if rows:
        lines += ["## Accuracy along each axis (PI / ISO 230-2, static, drift-corrected)", ""]
        table = ["| axis | M um | B um | R um | R uni (+-) um | A um | linearity L um | scale slope % | straightness um | encoder A um |",
                 "|---|---|---|---|---|---|---|---|---|---|"]
        plt.figure(figsize=(10, 3.6 * 2))
        for n_ax, axis in enumerate(("x", "y")):
            r = [p for p in rows if p["axis"] == axis]
            if not r:
                continue
            a = "xy".index(axis)
            tgt = np.array([[p["tx"], p["ty"]][a] for p in r]) * 1000
            st = to_stage_um(cal, [[p["ox"], p["oy"]] for p in r])
            enc_um = np.array([[p["ex"], p["ey"]][a] for p in r]) * 1000
            t = np.array([(p["t0"] + p["t1"]) / 2 for p in r])
            idx = np.array([int(p["index"]) for p in r])
            dirs = np.array([p["direction"] for p in r])
            cyc = np.array([int(p["cycle"]) for p in r])
            first = [np.where((cyc == c) & (idx == 0) & (dirs == "up"))[0][0] for c in sorted(set(cyc))]
            if len(first) > 1:  # PI 3.3.2: a line through the first point of every cycle is the drift
                for comp in range(2):
                    st[:, comp] -= np.polyval(np.polyfit(t[first], st[first, comp], 1), t) - st[first[0], comp]
            pos, lat = st[:, a], st[:, 1 - a]
            dev = pos - tgt
            dev -= dev.mean()
            fit = np.polyfit(tgt, dev, 1)
            lin_dev = dev - np.polyval(fit, tgt)
            iso = iso_axis(dev, idx, dirs, cyc)
            ends = np.unique(tgt)
            mean_t = np.array([tgt[idx == i][0] for i in range(idx.max() + 1)])
            line = np.interp(mean_t, [ends[0], ends[-1]], [iso["mean"][0], iso["mean"][-1]])
            lin = float(np.abs(iso["mean"] - line).max())
            lat_fit = lat - np.polyval(np.polyfit(tgt, lat, 1), tgt)
            lat_mean = np.array([lat_fit[idx == i].mean() for i in range(idx.max() + 1)])
            edev = enc_um - tgt
            eiso = iso_axis(edev - edev.mean(), idx, dirs, cyc)
            table.append(f"| {axis} | {iso['M']:.2f} | {iso['B']:.2f} | {iso['R']:.2f} | {iso['R_uni']:.2f} | {iso['A']:.2f} | {lin:.2f} | "
                         f"{fit[0] * 100:+.2f} | {lat_mean.max() - lat_mean.min():.2f} | {eiso['A']:.2f} |")
            if cal["pad_scale"]:
                notes.append(f"{axis}: over the whole accuracy range the encoder scale is off by {fit[0] * 100:+.2f} % against the pad "
                             "(slope of the deviation). This is a better scale estimate than the short scale test, which a repeating error can tilt.")
            notes.append(f"{axis}: positioning accuracy A = {iso['A']:.1f} um over {mean_t[-1] - mean_t[0]:.0f} um "
                         f"(the encoders alone claim {eiso['A']:.2f} um). Backlash B = {iso['B']:.2f} um where the encoders see "
                         f"{eiso['B']:.2f} um: {'the play is after the encoder (horn, ball joints, rods)' if iso['B'] > 3 * max(eiso['B'], noise_um or 0.05) else 'no backlash beyond the noise'}.")
            resid_mean = iso["mean"] - np.polyval(fit, mean_t)
            if len(mean_t) > 6:
                spec = np.abs(np.fft.rfft(resid_mean - resid_mean.mean()))
                freqs = np.fft.rfftfreq(len(mean_t), d=(mean_t[1] - mean_t[0]))
                j = int(np.argmax(spec[1:]) + 1)
                notes.append(f"{axis}: the largest repeating part of the error after the straight-line fit has a period of about "
                             f"{1 / freqs[j]:.0f} um. Expected from the motor: {CYCLES_MM[0] * 1000:.0f} um and its halves/quarters "
                             f"({CYCLES_MM[0] * 500:.0f}, {CYCLES_MM[0] * 250:.0f} um); from the encoder pattern {CYCLES_MM[1] * 1000:.0f} um. "
                             "A match points to the encoder table or the motor field; such an error is repeatable and can go in a lookup table.")
            ax = plt.subplot(2, 1, n_ax + 1)
            for d, c in (("up", "tab:blue"), ("down", "tab:red")):
                sel = dirs == d
                ax.plot(tgt[sel], dev[sel], ".", color=c, alpha=0.5, ms=4)
                ax.plot(mean_t, iso["mean_up" if d == "up" else "mean_down"], "-", color=c, label=f"picture, {'forward' if d == 'up' else 'back'}")
            ax.plot(mean_t, eiso["mean"], "k--", lw=1, label="encoders")
            ax.plot(mean_t, lat_mean, "-", color="tab:green", lw=1, label=f"sideways ({'y' if axis == 'x' else 'x'}), straightness")
            ax.set_xlabel(f"target {axis}, um")
            ax.set_ylabel("deviation, um")
            ax.legend(fontsize=8)
            ax.grid(alpha=0.3)
        lines += table + ["", "M: spread of the mean error. B: largest forward/back difference (backlash). R: bidirectional "
                          "repeatability. A: accuracy, everything together. L: worst distance from the line through the end points. "
                          "Scale slope: the straight-line part, i.e. a scale error. Straightness: sideways wander, peak to peak.", "",
                          f"![accuracy]({fig('accuracy.png')})", ""]

    # repeat ---------------------------------------------------------------
    rows = [p for p in points if p["test"] == "repeat" and not math.isnan(p["ox"])]
    if rows:
        lines += ["## Repeatability at one point (ISO 9283)", "",
                  "| approach | n | RP = l + 3S, um | 1 sd along the axis, um | encoders 1 sd, um |", "|---|---|---|---|---|"]
        plt.figure(figsize=(9, 4.2))
        for n_ax, axis in enumerate(("x", "y")):
            a = "xy".index(axis)
            r = [p for p in rows if p["axis"] == axis]
            if not r:
                continue
            st = to_stage_um(cal, [[p["ox"], p["oy"]] for p in r])
            dirs = np.array([p["direction"] for p in r])
            t = np.array([p["t0"] for p in r])
            st -= np.outer(t - t[0], np.polyfit(t - t[0], st, 1)[0])  # drift
            ax = plt.subplot(1, 2, n_ax + 1)
            means = {}
            for d, c in (("up", "tab:blue"), ("down", "tab:red")):
                p = st[dirs == d]
                bary = p.mean(0)
                l = np.linalg.norm(p - bary, axis=1)
                rp = l.mean() + 3 * l.std(ddof=1)
                e = np.array([[q["ex"], q["ey"]][a] for q, dd in zip(r, dirs) if dd == d]) * 1000
                lines.append(f"| {axis} from {'below' if d == 'up' else 'above'} | {len(p)} | {rp:.2f} | {p[:, a].std(ddof=1):.3f} | {e.std(ddof=1):.3f} |")
                means[d] = bary
                ax.plot(p[:, 0] - st[:, 0].mean(), p[:, 1] - st[:, 1].mean(), ".", color=c, label=f"from {'below' if d == 'up' else 'above'}")
            gap = means["up"][a] - means["down"][a]
            lines.append(f"| {axis}: gap between the two sides (backlash) | | {abs(gap):.2f} | | |")
            ax.set_aspect("equal")
            ax.set_title(f"returning to 0 along {axis}")
            ax.set_xlabel("x, um")
            ax.set_ylabel("y, um")
            ax.legend(fontsize=8)
            ax.grid(alpha=0.3)
        lines += ["", f"![repeat]({fig('repeat.png')})", ""]

    # steps ----------------------------------------------------------------
    rows = [p for p in points if p["test"] == "steps" and not math.isnan(p["ox"])]
    if rows:
        lines += ["## Smallest step (minimum incremental motion)", "",
                  f"Firmware dead band: the servo stops correcting inside {DEADBAND_UM[0]} um and starts again past {DEADBAND_UM[1]} um.", "",
                  "| axis | step um | direction | picture step mean um | sd um | seen (> 3 sd of noise) | encoder step mean um |",
                  "|---|---|---|---|---|---|---|"]
        plt.figure(figsize=(10, 4.5))
        floor = 3 * (noise_um or 0.05)
        smallest = {}
        for n_ax, axis in enumerate(("x", "y")):
            a = "xy".index(axis)
            r = [p for p in rows if p["axis"] == axis]
            if not r:
                continue
            ax = plt.subplot(1, 2, n_ax + 1)
            offset = 0
            for size in sorted({p["label"] for p in r}, key=float):
                for d in ("up", "down"):
                    seq = sorted([p for p in r if p["label"] == size and p["direction"] == d], key=lambda p: p["index"])
                    if len(seq) < 2:
                        continue
                    st = to_stage_um(cal, [[p["ox"], p["oy"]] for p in seq])[:, a]
                    en = np.array([[p["ex"], p["ey"]][a] for p in seq]) * 1000
                    steps, esteps = np.diff(st), np.diff(en)
                    sign = 1 if d == "up" else -1
                    seen = float(np.mean(sign * steps > floor))
                    lines.append(f"| {axis} | {size} | {'+' if d == 'up' else '-'} | {sign * steps.mean():.3f} | {steps.std(ddof=1):.3f} | {seen * 100:.0f} % | {sign * esteps.mean():.3f} |")
                    ok = abs(sign * steps.mean() / float(size) - 1) < 0.3 and seen >= 0.8
                    if ok:
                        smallest[(axis, d)] = min(smallest.get((axis, d), 1e9), float(size))
                    ax.plot(np.arange(len(st)) + offset, sign * (st - st[0]), ".-", ms=3, lw=0.7)
                    ax.plot(np.arange(len(st)) + offset, float(size) * np.arange(len(st)), "k:", lw=0.6)
                    offset += len(st) + 2
            ax.set_title(f"staircases along {axis} (dotted: asked)")
            ax.set_xlabel("step number")
            ax.set_ylabel("um from the first point")
            ax.grid(alpha=0.3)
        for (axis, d), v in sorted(smallest.items()):
            notes.append(f"{axis} {'+' if d == 'up' else '-'}: steps of {v} um and up happen as asked (within 30 %, seen 80 % of the time).")
        if not smallest:
            notes.append("No step size was reproduced reliably: look at the staircase plot; the noise floor may be too high.")
        lines += ["", f"![steps]({fig('steps.png')})", ""]

    # settle ---------------------------------------------------------------
    seg = [s for s in segments if s["test"] == "settle"]
    if seg:
        band = max(0.3, 3 * (noise_um or 0.05))
        lines += ["## Settling after a step", "", f"Settled = stays within +-{band:.2f} um of the final place. The picture comes at about 30 frames/s, so times are good to about 35 ms.", "",
                  "| axis | step um | move time s (encoders) | settled after s (picture) | overshoot um |", "|---|---|---|---|---|"]
        plt.figure(figsize=(10, 4))
        groups = {}
        for s in seg:
            a = "xy".index(s["axis"])
            o = opt[(opt[:, 0] >= s["t0"]) & (opt[:, 0] <= s["t1"])]
            e = enc[(enc[:, 0] >= s["t0"]) & (enc[:, 0] <= s["t1"])]
            if len(o) < 10 or not len(e):
                continue
            p = to_stage_um(cal, o[:, 1:3])[:, a] * s["sign"]
            t = o[:, 0] - s["t0"]
            final = p[t > t[-1] - 0.5].mean()
            start = p[:2].mean()
            out = np.where(np.abs(p - final) > band)[0]
            settled = t[out[-1] + 1] if len(out) and out[-1] + 1 < len(t) else (t[0] if not len(out) else np.nan)
            arrive = e[(e[:, 1] == 0) & (np.abs(e[:, 2 + a] - e[-1, 2 + a]) < 2e-4), 0]
            move = (arrive[0] - s["t0"]) if len(arrive) else np.nan
            over = max(0.0, float((p - final).max()))
            groups.setdefault((s["axis"], s["size_um"]), []).append((move, settled, over))
            plt.plot(t, (p - start) / max(final - start, 1e-9), lw=0.6, alpha=0.6, color="tab:blue" if s["axis"] == "x" else "tab:orange")
        for (axis, size), v in sorted(groups.items()):
            v = np.array(v)
            lines.append(f"| {axis} | {size:g} | {np.nanmean(v[:, 0]):.2f} | {np.nanmean(v[:, 1]):.2f} (worst {np.nanmax(v[:, 1]):.2f}) | {v[:, 2].mean():.2f} |")
        plt.xlabel("s after the command")
        plt.ylabel("fraction of the step")
        plt.title("step responses (blue x, orange y)")
        plt.grid(alpha=0.3)
        lines += ["", f"![settle]({fig('settle.png')})", ""]

    # path -----------------------------------------------------------------
    seg = [s for s in segments if s["test"] == "path"]
    if seg:
        lines += ["## Following a path", "", "| path | picture: rms / worst distance from the asked path, um | encoders: rms / worst, um |", "|---|---|---|"]
        plt.figure(figsize=(10, 4.8))
        for n_ax, s in enumerate(seg):
            anchor = next(p for p in points if p["test"] == "path" and p["label"] == s["label"])
            o = opt[(opt[:, 0] >= s["t0"]) & (opt[:, 0] <= s["t1"])]
            e = enc[(enc[:, 0] >= s["t0"]) & (enc[:, 0] <= s["t1"])]
            st = to_stage_um(cal, o[:, 1:3] - [anchor["ox"], anchor["oy"]]) + np.array([anchor["ex"], anchor["ey"]]) * 1000
            corners = np.array(s["corners"]) * 1000

            def dist(points_um):
                best = np.full(len(points_um), np.inf)
                for p0, p1 in zip(corners[:-1], corners[1:]):
                    d = p1 - p0
                    u = np.clip(((points_um - p0) @ d) / (d @ d), 0, 1)
                    best = np.minimum(best, np.linalg.norm(points_um - (p0 + np.outer(u, d)), axis=1))
                return best

            dp, de = dist(st), dist(e[:, 5:7] * 1000)
            lines.append(f"| {s['label']} | {np.sqrt((dp ** 2).mean()):.2f} / {dp.max():.2f} | {np.sqrt((de ** 2).mean()):.2f} / {de.max():.2f} |")
            ax = plt.subplot(1, len(seg), n_ax + 1)
            ax.plot(corners[:, 0], corners[:, 1], "k:", lw=1, label="asked")
            ax.plot(st[:, 0], st[:, 1], "-", lw=0.8, label="picture")
            ax.plot(e[:, 5] * 1000, e[:, 6] * 1000, "-", lw=0.6, alpha=0.7, label="encoders")
            ax.set_aspect("equal")
            ax.set_title(s["label"])
            ax.legend(fontsize=8)
            ax.grid(alpha=0.3)
        lines += ["", f"![path]({fig('path.png')})", "",
                  "The picture path includes the scale and squareness errors above; the encoder path does not."]

    lines += ["", "## What the numbers say", ""] + [f"- {n}" for n in notes]
    lines += ["", "Limits of this method: the picture sees only x and y; the scale is only as good as the pad click; "
              "a move that leaves the textured part of the die loses the reference; z moves change the focus and are not tested."]
    path = os.path.join(folder, "report.md")
    with open(path, "w") as file:
        file.write("\n".join(lines) + "\n")
    return path


# ---------------------------------------------------------------- main

def parse_args():
    p = argparse.ArgumentParser(prog="./characterise.sh", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("what", choices=TESTS + ("all", "report"))
    p.add_argument("folder", nargs="?", help="for report: the logs/char_... folder")
    p.add_argument("--sim", action="store_true", help="simulated stage and picture; nothing moves")
    p.add_argument("--axes", default="xy", help="x, y or xy")
    p.add_argument("--speed", type=float, default=0.1, help="mm/s between points")
    p.add_argument("--settle", type=float, default=0.5, help="s still before each point")
    p.add_argument("--hold", type=float, default=0.5, help="s averaged for each point")
    p.add_argument("--noise-s", type=float, default=60)
    p.add_argument("--scale-um", type=float, default=250, help="step for the scale test")
    p.add_argument("--range", type=float, default=1.0, help="accuracy: +- mm along each axis")
    p.add_argument("--targets", type=int, default=21, help="accuracy: targets along the range")
    p.add_argument("--cycles", type=int, default=5, help="accuracy: forward-and-back cycles")
    p.add_argument("--over-um", type=float, default=30, help="accuracy: overshoot before each pass")
    p.add_argument("--repeat-um", type=float, default=100, help="repeat: how far to go away each time")
    p.add_argument("--repeats", type=int, default=20)
    p.add_argument("--step-sizes", default="0.05,0.1,0.2,0.5,1,2", help="steps: um")
    p.add_argument("--step-count", type=int, default=8)
    p.add_argument("--settle-um", default="5,20,100")
    p.add_argument("--path-um", type=float, default=100, help="path: half side of the square, radius of the circle")
    p.add_argument("--path-speed", type=float, default=0.02, help="path: mm/s")
    a = p.parse_args()
    if a.what == "report":
        if not a.folder:
            p.error("report needs the folder, for example logs/char_20261226_1300")
        return a
    a.tests = list(TESTS) if a.what == "all" else [a.what]
    a.axes = ["xy".index(c) for c in a.axes]
    a.step_sizes = [float(v) for v in a.step_sizes.split(",")]
    a.settle_um = [float(v) for v in a.settle_um.split(",")]
    reach = max(a.range + a.over_um / 1000 if "accuracy" in a.tests else 0, a.scale_um / 1000, a.repeat_um / 1000,
                0.05 + a.step_count * sum(a.step_sizes) / 1000, max(a.settle_um) / 1000, a.path_um / 1000 * math.sqrt(2))
    a.box = round(reach + 0.05, 3)
    if a.box > 5.0:
        p.error("that goes beyond the tested +-5 mm")
    if not 0 < a.speed <= 0.5 or not 0 < a.path_speed <= 0.2:
        p.error("speed at most 0.5 mm/s, path speed at most 0.2 mm/s")
    return a


def main():
    args = parse_args()
    if args.what == "report":
        print(report(args.folder))
        return
    try:
        with open(SCALE_FILE) as file:
            umpx = float(json.load(file)["um_per_px"])
    except (OSError, ValueError, KeyError):
        umpx = 0.0
    rec = Recorder()
    rig = SimRig(rec, args.box) if args.sim else RealRig(rec, args.box)
    if args.sim:
        umpx = SimRig.TRUTH["um_per_px"] * 1.0  # as if a pad had been clicked perfectly
    elif not umpx:
        print("No pad scale yet (scale.json): distances are in encoder um. Set it in the arrows window first for absolute numbers.")
    folder = os.path.join(LOGS, time.strftime("char_%Y%m%d_%H%M%S") + ("_sim" if args.sim else ""))
    os.makedirs(folder)
    run = dict(started=time.strftime("%Y-%m-%d %H:%M"), sim=args.sim, tests=args.tests, umpx=umpx, box=args.box,
               settings={k: v for k, v in vars(args).items() if k not in ("what", "folder", "tests")},
               settle=args.settle, hold=args.hold, truth=SimRig.TRUTH if args.sim else None)
    with open(os.path.join(folder, "run.json"), "w") as file:
        json.dump(run, file, indent=1)
    finished = False
    try:
        rig.open()
        run_tests(rig, rec, args)
        finished = True
    except Stopped:
        print("\nSTOPPED: you pressed a key.")
    except KeyboardInterrupt:
        print("\nSTOPPED: Ctrl-C.")
    except (RuntimeError, OSError) as error:
        print(f"\nSTOPPED: {error}")
    finally:
        rig.close()
        print("The motors are off." if not args.sim else "Simulation over.")
        rec.save(folder)
    if rec.points or rec.segments:
        path = report(folder)
        if finished and "scale" in args.tests and not args.sim and os.path.exists(os.path.join(folder, "calibration.json")):
            with open(os.path.join(folder, "calibration.json")) as src, open(CALIBRATION_FILE, "w") as dst:
                dst.write(src.read())
        print(f"Report: {path}" + ("" if finished else " (partial run)"))
    if not finished:
        sys.exit(1)


if __name__ == "__main__":
    main()
