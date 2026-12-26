"""Live picture with a focus bar. Click = put the box there, r = forget the best, s = save a picture, q = close."""
import os
import time

import cv2
import numpy as np

from microscope import Microscope

HERE = os.path.dirname(os.path.abspath(__file__))
WINDOW = "Microscope focus"
SHOW = 1280 / 1920
HALF = 220  # half the box, px
GREEN, YELLOW, RED, WHITE = (80, 220, 80), (0, 210, 255), (70, 70, 255), (255, 255, 255)


def sharpness(image, centre):
    """Fine detail in the box, whatever the brightness. Higher = better focus."""
    x, y = centre
    gray = cv2.cvtColor(image[max(0, y - HALF):y + HALF, max(0, x - HALF):x + HALF], cv2.COLOR_BGR2GRAY)
    smooth = cv2.GaussianBlur(gray, (0, 0), 2).astype(np.float32)
    return 1e4 * float(cv2.Laplacian(smooth, cv2.CV_32F).var()) / max(1.0, float(gray.mean())) ** 2


def main():
    box = [960, 540]
    best, value, saved = 0.0, None, 0.0
    cv2.namedWindow(WINDOW)

    def click(event, x, y, *_):
        nonlocal best, value
        if event == cv2.EVENT_LBUTTONDOWN:
            box[:] = int(np.clip(x / SHOW, HALF, 1920 - HALF)), int(np.clip(y / SHOW, HALF, 1080 - HALF))
            best, value = 0.0, None

    cv2.setMouseCallback(WINDOW, click)
    with Microscope(waiting=3) as microscope:
        while True:
            _, image = microscope.read(10)
            now = sharpness(image, box)
            value = now if value is None else value + 0.3 * (now - value)
            best = max(best, value)
            part = value / best if best else 0
            colour = GREEN if part > 0.9 else YELLOW if part > 0.5 else RED
            view = cv2.resize(image, None, fx=SHOW, fy=SHOW, interpolation=cv2.INTER_AREA)
            x, y, half = (int(v * SHOW) for v in (*box, HALF))
            cv2.rectangle(view, (x - half, y - half), (x + half, y + half), colour, 2)
            cv2.rectangle(view, (0, 0), (1280, 64), (0, 0, 0), -1)
            cv2.rectangle(view, (20, 38), (20 + int(1240 * part), 54), colour, -1)
            cv2.putText(view, f"sharpness {value:.1f}   best {best:.1f}   now {part * 100:.0f} % of best",
                        (20, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2, cv2.LINE_AA)
            cv2.putText(view, "click = box on the stage   r = forget best   s = save   q = close",
                        (20, 706), cv2.FONT_HERSHEY_SIMPLEX, 0.6, WHITE, 1, cv2.LINE_AA)
            cv2.imshow(WINDOW, view)
            if time.monotonic() - saved > 1:
                saved = time.monotonic()
                cv2.imwrite(os.path.join(HERE, "latest.jpg"), image)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q") or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key == ord("r"):
                best = 0.0
            if key == ord("s"):
                name = time.strftime("picture_%Y%m%d_%H%M%S.png")
                cv2.imwrite(os.path.join(HERE, name), image)
                print("saved", name, flush=True)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
