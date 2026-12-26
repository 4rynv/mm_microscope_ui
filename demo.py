"""Move the stage through points: first simulated, then for real.

    ./demo.sh                                                                  asks for 5 points, shows them, then moves
    .venv/bin/python demo.py sim "1 0 0, 1 1 0, 0 0 0"     nothing moves; opens the simulation
    .venv/bin/python demo.py real                          MOVES THE STAGE through the points last simulated

Points are x y z in mm from the middle. Both start and end at 0 0 0. Any key stops the real one."""
import argparse
import json
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import kinematics  # noqa: E402

PLAN = os.path.join(HERE, "plan.json")
PAGE = os.path.join(HERE, "simulation.html")
BOX = 5.0  # mm, tested with the rods on, 26 Dec
HORN_MAX, TILT_MAX = 35.0, 45.0  # deg, as in the firmware
ACCEL = 5.0  # mm/s2, as in the firmware
REST = 1.0  # s at every point
STEP = 0.001  # s, as in the firmware


def read_points(text):
    points = []
    for part in text.replace(";", ",").replace("\n", ",").split(","):
        if part.strip():
            point = [float(v) for v in part.split()]
            if len(point) != 3 or not all(map(math.isfinite, point)):
                raise SystemExit(f'"{part.strip()}" is not a point: write x y z, with a comma between points')
            points.append(point)
    if not points:
        raise SystemExit("no points given")
    zero = [0.0, 0.0, 0.0]
    return points if points[-1] == zero else points + [zero]


def simulate(points, speed):
    at, now, frames, arrivals = [0.0] * 3, 0.0, [], []
    most_horn = most_tilt = 0.0
    for number, point in enumerate(points, 1):
        if max(map(abs, point)) > BOX:
            raise SystemExit(f"point {number} {point} is outside the tested +-{BOX:g} mm")
        start, length = at, math.dist(at, point)
        gone, velocity, ticks = 0.0, 0.0, 0
        rest = int(REST / STEP)
        while rest:
            if gone < length:
                gone, velocity = kinematics.smooth_step(gone, velocity, length, speed, ACCEL, STEP)
            else:
                rest -= 1
            part = min(1.0, gone / length) if length else 1.0
            at = [a + part * (b - a) for a, b in zip(start, point)]
            if ticks % 20 == 0:
                horn = kinematics.horns(at)
                if horn is None:
                    raise SystemExit(f"point {number} {point} cannot be reached")
                tilt = kinematics.tilt(at, horn)
                most_horn, most_tilt = max(most_horn, *map(abs, horn)), max(most_tilt, tilt)
                if most_horn > HORN_MAX or most_tilt > TILT_MAX:
                    raise SystemExit(f"point {number} {point} would swing a horn or rod too far")
                frames.append([round(now, 3), *(round(v, 4) for v in at), *(round(v, 3) for v in horn)])
            ticks += 1
            now += STEP
        at = list(point)
        arrivals.append(round(now - REST, 2))
    return dict(points=points, speed=speed, frames=frames, arrivals=arrivals, most_horn=round(most_horn, 1), most_tilt=round(most_tilt, 1))


def save(plan):
    with open(PLAN, "w") as file:
        json.dump(plan, file)
    write_page(plan)
    print()
    for number, (point, when) in enumerate(zip(plan["points"], plan["arrivals"]), 1):
        print(f"   {number:2}   x {point[0]:+.3f}   y {point[1]:+.3f}   z {point[2]:+.3f} mm   there after {when:5.1f} s")
    print(f"   OK. Largest horn swing {plan['most_horn']} deg (limit {HORN_MAX:g}), rod tilt {plan['most_tilt']} deg (limit {TILT_MAX:g}). Nothing moved.")


def write_page(plan, real=None):
    with open(os.path.join(HERE, "page.html")) as file:
        page = file.read()
    with open(PAGE, "w") as file:
        file.write(page.replace("/*DATA*/null", json.dumps(dict(plan, real=real))))


def show():
    subprocess.run(["open", PAGE], check=False)


def ask_number(axis):
    while True:
        text = input(f"   {axis} (-{BOX:g} to {BOX:g} mm): ").strip().replace(",", ".")
        try:
            value = float(text)
        except ValueError:
            print("      type a number, for example 1.5")
            continue
        if abs(value) <= BOX:  # also refuses nan
            return value
        print(f"      too far: between -{BOX:g} and {BOX:g}")


def ask_points(count):
    print(f"{count} points, in mm from the middle. Each number from -{BOX:g} to {BOX:g}. The stage starts and ends at 0 0 0.")
    points = []
    for number in range(1, count + 1):
        print(f"\nPoint {number} of {count}")
        points.append([ask_number(axis) for axis in "xyz"])
    return points if points[-1] == [0.0] * 3 else points + [[0.0] * 3]


def guided(count, speed, opens):
    """Asks for the points, shows the simulation, and moves the stage only after a clear yes."""
    while True:
        plan = simulate(ask_points(count), speed)
        save(plan)
        if opens:
            show()
        print("\nThis is the simulation, in your browser. Nothing has moved yet.")
        while (answer := input("   go = do it on the real stage, n = new points, q = quit: ").strip().lower()) not in ("go", "n", "q"):
            pass
        if answer == "q":
            return False
        if answer == "go":
            return move_for_real(plan)


def move_for_real(plan):
    from micromanipulator.board import MOTORS, BoardError
    from micromanipulator.console import Keyboard, ask, require_encoders
    from micromanipulator.manipulator import Manipulator
    from micromanipulator.scripts.stage import Stopped, look, start_centred, stop_on_key

    stage, real, ok = Manipulator(), [], False
    try:
        stage.connect()
        if not look(stage):
            require_encoders(stage.status.encoder_mask, MOTORS)
            raise BoardError("not calibrated")
        print(f"\nThe stage will go through {len(plan['points'])} points at {plan['speed']:g} mm/s, about {plan['frames'][-1][0]:.0f} s.")
        ask("Press ENTER to start (any key, Ctrl-C or the BOOT button stops) ")
        with Keyboard() as keyboard:
            start_centred(stage, keyboard)
            stage.set_box(BOX)
            stage.move_to(0, 0, 0, 0.5, hold=1, on_place=stop_on_key(keyboard))
            stop, first = stop_on_key(keyboard), None

            def on_place(place):
                nonlocal first
                first = place.ms if first is None else first
                real.append([round((place.ms - first) / 1000, 3), *(round(v, 4) for v in place.measured)])
                stop(place)

            print("\n        asked, mm                 encoders say, mm")
            for number, point in enumerate(plan["points"], 1):
                place = stage.move_to(*point, plan["speed"], hold=REST, on_place=on_place)[-1]
                print(f"\r   {number:2}   " + " ".join(f"{v:+7.3f}" for v in point) + "   " + " ".join(f"{v:+7.3f}" for v in place.measured) + " " * 12)
            ok = True
    except Stopped:
        print("\n\nSTOPPED: you pressed a key.")
    except (KeyboardInterrupt, RuntimeError, OSError) as error:
        print(f"\n\nSTOPPED: {str(error) or 'Ctrl-C'}")
    finally:
        if stage.board:
            try:
                stage.board.send("x")
            except (RuntimeError, OSError):
                pass
        stage.disconnect()
    print("\nThe motors are off." + (" Done: every point reached." if ok else ""))
    if real:
        write_page(plan, real[::2])
    return ok


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("what", choices=["ask", "sim", "real"])
    parser.add_argument("points", nargs="?")
    parser.add_argument("--speed", type=float, default=1.0, help="mm/s, at most 2")
    parser.add_argument("--no-open", action="store_true")
    args = parser.parse_args()
    if not 0 < args.speed <= 2:
        raise SystemExit("the speed must be above 0 and at most 2 mm/s")
    if args.what == "ask":
        try:
            ok = guided(5, args.speed, not args.no_open)
        except (KeyboardInterrupt, EOFError):
            raise SystemExit("\nStopped. Nothing moved.") from None
        if not ok:
            sys.exit(1)
    elif args.what == "sim":
        if not args.points:
            raise SystemExit('give the points, for example: demo.py sim "1 0 0, 1 1 0"')
        if os.path.exists(PLAN):
            os.remove(PLAN)  # a refused list must not leave an older one for `real`
        plan = simulate(read_points(args.points), args.speed)
        save(plan)
        ok = True
    else:
        if args.points or not os.path.exists(PLAN):
            raise SystemExit("simulate the points first: demo.py sim \"...\"; `real` then does exactly those")
        with open(PLAN) as file:
            ok = move_for_real(json.load(file))
    if not args.no_open:
        show()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
