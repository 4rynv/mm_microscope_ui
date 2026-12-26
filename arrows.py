"""Arrow keys move x and y, W and S move z, very slowly, with the live microscope picture in the same window.  MOVES THE STAGE after Start.

    ./arrows.sh

Motors go off with Esc, the button, Ctrl-C, or when the window is closed.
X = crosshair, C = characterisation mode (scale from a bond pad, traced path, optical vs encoder distance)."""
import json
import math
import os
import secrets
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cv2  # noqa: E402
import numpy as np  # noqa: E402

from micromanipulator.board import MOTORS, BoardError  # noqa: E402
from micromanipulator.console import require_encoders  # noqa: E402
from micromanipulator.manipulator import Manipulator  # noqa: E402
from micromanipulator.scripts.stage import CLEARLY_OFF, look  # noqa: E402

BOX = 5.0  # mm on every axis, tested on 26 Dec
SLOWEST, FASTEST = 0.002, 0.2  # mm/s
ZERO_SPEED = 0.5  # mm/s, for going to the middle
ACCEL = 5.0  # mm/s2, as in the firmware
BETWEEN = 0.012  # s from the end of one piece to the start of the next
SCALE_FILE = os.path.join(HERE, "scale.json")  # microscope um per px, set from a bond pad in the window
SQUARE_UM, SQUARE_SPEED = 100.0, 0.005  # the square test: side, mm/s
SQUARE_SETTLE, SQUARE_HOLD = 1.0, 1.5  # s still before each corner, s averaged at each corner
LOGS = os.path.join(HERE, "logs")
KEYS_OLD, WINDOW_GONE = 0.3, 5.0  # s without news from the window: stop moving, motors off


class Shared:
    """What the window asks for, and what it is told."""

    def __init__(self):
        self.keys, self.speed, self.heard, self.press = (0, 0, 0), 0.02, None, None
        self.state, self.text, self.place = "ready", "Press Start. The stage goes to the middle first.", [0, 0, 0]
        self.picture, self.picture_text = None, "waiting for the microscope"
        self.track = [0.0, 0.0]  # how far the picture has moved since the window opened, px of the 1920 x 1080 frame
        self.log_opt, self.log_enc = None, None  # lists while the square test records: (t, x px, y px), (t, x, y, z mm)
        self.result = ""
        self.goal = [0.0, 0.0, 0.0]  # the last place asked for
        try:
            with open(SCALE_FILE) as file:
                self.umpx = float(json.load(file)["um_per_px"])
        except (OSError, ValueError, KeyError, TypeError):
            self.umpx = 0.0
        self.running = True

    def direction(self):
        fresh = self.heard and time.monotonic() - self.heard < KEYS_OLD
        return self.keys if fresh else (0, 0, 0)

    def take(self):
        press, self.press = self.press, None
        return press

    def window_gone(self):
        return self.heard is not None and time.monotonic() - self.heard > WINDOW_GONE


def piece(speed):
    """A held key sends short moves, so letting go stops at once. Returns the length of one, mm, and the speed to ask for
    so that starting, stopping and waiting are made up for."""
    seconds = 0.1 if speed <= 0.05 else 0.2
    length, whole = speed * seconds, (seconds - BETWEEN) * ACCEL
    return length, (whole - math.sqrt(max(0.0, whole * whole - 4 * length * ACCEL))) / 2


class Track:
    """How far the picture has moved, in px of the full frame, by phase correlation against a reference frame.
    The reference is renewed after a large shift, so the error does not grow frame by frame."""
    SCALE, RENEW, WEAK = 0.5, 200, 0.03  # work at half size; new reference after 200 px there; below WEAK: nothing to lock on

    def __init__(self):
        self.ref, self.window, self.base, self.at = None, None, np.zeros(2), [0.0, 0.0]
        self.response = 0.0  # how well the last frame matched, 0..1

    def add(self, image):
        small = cv2.resize(image, None, fx=self.SCALE, fy=self.SCALE, interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY).astype(np.float32)
        if self.ref is None:
            self.ref, self.window = gray, cv2.createHanningWindow(gray.shape[::-1], cv2.CV_32F)
            self.response = 1.0
            return self.at
        (dx, dy), response = cv2.phaseCorrelate(self.ref, gray, self.window)
        self.response = float(response)
        if response < self.WEAK:
            return self.at
        shift = np.array([dx, dy]) / self.SCALE
        self.at = [round(float(v), 2) for v in self.base + shift]
        if math.hypot(dx, dy) > self.RENEW:
            self.ref, self.base = gray, self.base + shift
        return self.at


def film(shared):
    try:
        from microscope import Microscope

        track = Track()
        with Microscope(waiting=2) as microscope:
            while shared.running:
                stamp, image = microscope.read(10)
                shared.track = track.add(image)
                if shared.log_opt is not None:
                    shared.log_opt.append((stamp, *shared.track))
                small = cv2.resize(image, (1280, 720), interpolation=cv2.INTER_AREA)
                shared.picture = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()
    except Exception as error:  # the arrows also work without the picture
        shared.picture, shared.picture_text = None, f"no microscope picture: {error}"


def serve(shared):
    secret = secrets.token_urlsafe(16)  # so that no other web page can move the stage

    class Handler(BaseHTTPRequestHandler):
        def answer(self, body, kind, code=200):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def allowed(self):
            return self.path.startswith(f"/{secret}/") and self.headers.get("Host", "").startswith("127.0.0.1:")

        def do_GET(self):
            if not self.allowed():
                return self.answer(b"no", "text/plain", 404)
            if self.path.split("?")[0].endswith("/picture"):
                picture = shared.picture
                return self.answer(picture or b"", "image/jpeg", 200 if picture else 503)
            with open(os.path.join(HERE, "arrows.html"), "rb") as file:
                self.answer(file.read(), "text/html; charset=utf-8")

        def do_POST(self):
            if not self.allowed():
                return self.answer(b"no", "text/plain", 404)
            try:
                news = json.loads(self.rfile.read(min(1000, int(self.headers.get("Content-Length", 0)))))
                keys, speed = tuple(int(news[axis]) for axis in "xyz"), float(news["speed"])
                if not (max(map(abs, keys)) <= 1 and math.isfinite(speed)):
                    raise ValueError
            except (ValueError, KeyError, TypeError):
                return self.answer(b"?", "text/plain", 400)
            shared.keys, shared.speed = keys, max(SLOWEST, min(FASTEST, speed))
            shared.heard = time.monotonic()
            if news.get("press") in ("start", "yes", "zero", "off", "square"):
                shared.press = news["press"]
            umpx = news.get("umpx")
            if isinstance(umpx, (int, float)) and math.isfinite(umpx) and 0 < umpx < 1000 and umpx != shared.umpx:
                shared.umpx = float(umpx)
                with open(SCALE_FILE, "w") as file:
                    json.dump({"um_per_px": shared.umpx, "set": time.strftime("%Y-%m-%d %H:%M")}, file)
            state = dict(state=shared.state, text=shared.text, place=shared.place, picture=shared.picture is not None,
                         picture_text=shared.picture_text, track=shared.track, umpx=shared.umpx, result=shared.result)
            self.answer(json.dumps(state).encode(), "application/json")

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return f"http://127.0.0.1:{server.server_port}/{secret}/"


def open_window(url):
    chrome = "/Applications/Google Chrome.app"
    command = ["open", "-na", chrome, "--args", f"--app={url}", "--window-size=1320,960"] if os.path.exists(chrome) else ["open", url]
    subprocess.run(command, check=False)


def off(shared):
    if shared.window_gone():
        shared.press = "off"
    return shared.press == "off"


def move(stage, shared, target, speed):
    """One straight move; True when it got there, False when switched off."""
    stage.board.send(f"g,{target[0]:.5f},{target[1]:.5f},{target[2]:.5f},{speed:.5f}")
    deadline = time.monotonic() + 30 + 2 * math.dist(target, shared.goal) / speed
    shared.goal = list(target)
    while time.monotonic() < deadline:
        place = stage.read()
        if off(shared):
            return False
        if place:
            shared.place = [round(v, 4) for v in place.measured]
            if shared.log_enc is not None:
                shared.log_enc.append((time.monotonic(), *place.measured))
            if not place.moving and math.dist(place.goal, target) < 2e-4:
                return True
    raise BoardError("the move did not finish")


def hold(stage, shared, seconds):
    """Stands still for `seconds`, reading the stage; False when switched off."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        place = stage.read()
        if off(shared):
            return False
        if place:
            shared.place = [round(v, 4) for v in place.measured]
            if shared.log_enc is not None:
                shared.log_enc.append((time.monotonic(), *place.measured))
    return True


def square(stage, shared, at):
    """Traces a SQUARE_UM square slowly from `at` (+x, +y, -x, -y) and measures every corner with the encoders and the
    picture. Returns True when done, False when switched off. The result goes to shared.result and logs/."""
    side = SQUARE_UM / 1000
    corners = [list(at), [at[0] + side, at[1], at[2]], [at[0] + side, at[1] + side, at[2]], [at[0], at[1] + side, at[2]], list(at)]
    if any(abs(v) > BOX for c in corners for v in c):
        shared.result = f"Square refused: it would leave the +-{BOX:g} mm range. Move nearer the middle first."
        return True
    shared.log_opt, shared.log_enc = [], []
    points = []
    try:
        for n, corner in enumerate(corners):
            shared.state = "square"
            if n:
                shared.text = f"Square: side {n} of 4, {SQUARE_UM:g} um at {SQUARE_SPEED * 1000:g} um/s. Esc stops."
                if not move(stage, shared, corner, SQUARE_SPEED):
                    return False
            shared.text = f"Square: measuring corner {n} of 4 (standing still)."
            if not hold(stage, shared, SQUARE_SETTLE):
                return False
            t0 = time.monotonic()
            if not hold(stage, shared, SQUARE_HOLD):
                return False
            t1 = time.monotonic()
            opt = [o for o in shared.log_opt if t0 <= o[0] <= t1]
            enc = [e for e in shared.log_enc if t0 <= e[0] <= t1]
            points.append(dict(asked=corner, enc=np.mean([e[1:] for e in enc], 0).tolist() if enc else None,
                               pic=np.mean([o[1:] for o in opt], 0).tolist() if opt else None,
                               pic_sd=np.std([o[1:] for o in opt], 0).tolist() if opt else None, frames=len(opt), t0=t0, t1=t1))
        shared.result = verify_square(points, shared.log_opt, shared.log_enc, shared.umpx)
    finally:
        log_opt, log_enc = shared.log_opt, shared.log_enc
        shared.log_opt = shared.log_enc = None
        save_square(points, log_opt, log_enc, shared.result)
    return True


def verify_square(points, log_opt, log_enc, umpx):
    """Compares the picture with the asked square and with the encoders. Distances in the picture are px; um only
    through a scale: the encoders' (fitted) or the saved pad/hair scale."""
    if any(p["pic"] is None or p["enc"] is None for p in points):
        return "No picture at some corner: cannot verify. Is the microscope on and the sample textured?"
    asked = np.array([p["asked"][:2] for p in points]) * 1000
    enc = np.array([p["enc"][:2] for p in points]) * 1000
    pic = np.array([p["pic"] for p in points])
    asked_side, enc_side, pic_vec = np.diff(asked, axis=0), np.diff(enc, axis=0), np.diff(pic, axis=0)
    pic_len, enc_len = np.linalg.norm(pic_vec, axis=1), np.linalg.norm(enc_side, axis=1)
    k_enc = enc_len.sum() / pic_len.sum()  # encoder um per picture px
    angles = []
    for i in range(4):
        a, b = pic_vec[i], pic_vec[(i + 1) % 4]
        angles.append(math.degrees(math.atan2(a[0] * b[1] - a[1] * b[0], a @ b)))
    turn = np.sign(np.mean(angles))
    corner = [abs(x) for x in angles]  # turn at each corner; 90 for a square
    x_px, y_px = (pic_len[0] + pic_len[2]) / 2, (pic_len[1] + pic_len[3]) / 2
    close_px = np.linalg.norm(pic[-1] - pic[0])
    close_enc = np.linalg.norm(enc[-1] - enc[0])
    # best-fit square to the picture corners (scale, rotation, shift) and the picture path's distance from it
    src, dst = pic[:4] - pic[:4].mean(0), asked[:4] - asked[:4].mean(0)
    u, sv, vt = np.linalg.svd(dst.T @ src)
    d = np.diag([1, np.sign(np.linalg.det(u @ vt))])
    rot = u @ d @ vt
    scale = (sv * np.diag(d)).sum() / (src ** 2).sum()
    fitted = (rot @ (np.array([o[1:] for o in log_opt]) - pic[:4].mean(0)).T).T * scale + asked[:4].mean(0)
    sq = asked[:5]
    dist = np.full(len(fitted), np.inf)
    for p0, p1 in zip(sq[:-1], sq[1:]):
        v = p1 - p0
        tt = np.clip(((fitted - p0) @ v) / (v @ v), 0, 1)
        dist = np.minimum(dist, np.linalg.norm(fitted - (p0 + np.outer(tt, v)), axis=1))
    noise = np.mean([np.linalg.norm(p["pic_sd"]) for p in points])
    k = umpx or 0
    lines = [f"SQUARE {SQUARE_UM:g} um, {SQUARE_SPEED * 1000:g} um/s  (+x, +y, -x, -y)",
             "side       asked um   encoders um   picture px" + ("   picture um (saved scale)" if k else "")]
    for i, name in enumerate(("1 +x", "2 +y", "3 -x", "4 -y")):
        lines.append(f"{name:8} {np.linalg.norm(asked_side[i]):9.1f} {enc_len[i]:12.2f} {pic_len[i]:12.2f}" + (f" {pic_len[i] * k:14.2f}" if k else ""))
    lines += [f"picture corners: {', '.join(f'{c:.2f}' for c in corner)} deg (square = 90)",
              f"picture x sides / y sides: {x_px / y_px:.4f}   (1 = the stage moves x and y equally)",
              f"encoder um per picture px: {k_enc:.4f}" + (f"   saved scale {k:.4f} um/px -> encoders read {(k_enc / k - 1) * 100:+.1f} %" if k else ""),
              f"back at the start: picture {close_px:.2f} px = {close_px * (k or k_enc):.2f} um, encoders {close_enc:.2f} um",
              f"picture path from a perfect square: {np.sqrt((dist ** 2).mean()):.2f} um rms, worst {dist.max():.2f} um (square fitted to the corners)",
              f"picture noise at a corner: {noise:.2f} px per frame, {noise / math.sqrt(max(1, points[0]['frames'])):.2f} px averaged",
              f"turn direction in the picture: {'counter-clockwise' if turn > 0 else 'clockwise'} (image y points down)"]
    return "\n".join(lines)


def save_square(points, log_opt, log_enc, result):
    os.makedirs(LOGS, exist_ok=True)
    name = os.path.join(LOGS, time.strftime("square_%Y%m%d_%H%M%S"))
    with open(name + ".json", "w") as file:
        json.dump(dict(points=points, result=result, side_um=SQUARE_UM, speed=SQUARE_SPEED), file, indent=1)
    rows = [("O", t, x, y, "") for t, x, y in (log_opt or [])] + [("E", t, x, y, z) for t, x, y, z in (log_enc or [])]
    with open(name + ".csv", "w") as file:
        file.write("kind,t,a,b,c\n")
        for r in sorted(rows, key=lambda r: r[1]):
            file.write(",".join(str(v) for v in r) + "\n")
    print(f"square test saved: {name}.csv / .json", flush=True)


def go_to_zero(stage, shared, at):
    """In pieces, so that it can be stopped."""
    shared.state, shared.text = "zeroing", "Going to the middle."
    while any(at):
        left = math.hypot(*at)
        part = max(0.0, 1 - 0.25 / left)
        at = [v * part for v in at] if part else [0.0] * 3
        if not move(stage, shared, at, ZERO_SPEED):
            return False
    return True


def drive(stage, shared):
    while not off(shared):
        stage.read()
        if shared.take() == "start":
            break
    if off(shared):
        return
    shared.state, shared.text = "starting", "Finding the horns. Each one moves about 1 deg."
    horns, _, _ = stage.start()
    for _ in range(20):
        stage.read()  # raises here if a horn was not found
    far = [str(motor) for motor, horn in zip(MOTORS, horns) if abs(horn) > CLEARLY_OFF]
    if far:
        shared.state = "ask"
        shared.text = "Look at the machine: " + ", ".join(
            f"is horn {m} about {abs(horns[int(m) - 1]):.0f} deg {'right' if horns[int(m) - 1] > 0 else 'left'} of the middle?" for m in far)
        while not off(shared):
            stage.read()
            if shared.take() == "yes":
                break
    if off(shared):
        return
    stage.set_box(BOX)
    shared.state, shared.text = "zeroing", "Going to the middle."
    stage.move_to(0, 0, 0, ZERO_SPEED, on_place=lambda place: off(shared) and stop())
    at = [0.0] * 3
    while not off(shared):
        press = shared.take()
        if press == "zero":
            if not go_to_zero(stage, shared, at):
                return
            at = [0.0] * 3
        elif press == "square":
            shared.result = ""
            if not square(stage, shared, at):
                return
        shared.state, shared.text = "moving", "Hold a key to move."
        keys = shared.direction()
        if any(keys):
            (length, speed), many = piece(shared.speed), math.hypot(*keys)
            wanted = [max(-BOX, min(BOX, v + d / many * length)) for v, d in zip(at, keys)]
            if math.dist(wanted, at) > 5e-5:
                if not move(stage, shared, wanted, speed):
                    return
                at = wanted
                continue
            shared.text = f"This is the end of the range, {BOX:g} mm."
        if place := stage.read():
            shared.place = [round(v, 4) for v in place.measured]


class SwitchedOff(Exception):
    pass


def stop():
    raise SwitchedOff


def main():
    shared, stage, why = Shared(), Manipulator(), "The motors are off. You can close this window."
    try:
        stage.connect()
        if not look(stage):
            require_encoders(stage.status.encoder_mask, MOTORS)
            raise BoardError("not calibrated")
        threading.Thread(target=film, args=(shared,), daemon=True).start()
        url = serve(shared)
        if "--no-window" in sys.argv:
            print(url, flush=True)
        else:
            open_window(url)
        print("\nThe window is open. Nothing moves until you press Start there. Ctrl-C here also switches the motors off.", flush=True)
        drive(stage, shared)
    except SwitchedOff:
        pass
    except KeyboardInterrupt:
        print()
    except (RuntimeError, OSError) as error:
        why = f"STOPPED: {error}. The motors are off."
    finally:
        try:
            stage.disconnect()
        except (RuntimeError, OSError):
            why = "The USB connection was lost. The motors switch off by themselves within 1 s."
        shared.state, shared.text = "off", why
        print(why, flush=True)
        time.sleep(1)  # the window still reads the last words
        shared.running = False
        time.sleep(0.3)


if __name__ == "__main__":
    main()
