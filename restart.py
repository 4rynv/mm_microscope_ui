"""Restarts the ESP32 over USB and waits until its firmware answers. The motors stay off. Used by flash.sh."""
import sys
import time

import serial

usb = serial.Serial()
usb.port, usb.baudrate, usb.timeout = sys.argv[1], 115200, 0.2
usb.dtr = usb.rts = False
usb.open()
usb.rts = True
usb.dtr = False  # on a Mac the new RTS is only sent together with DTR
time.sleep(0.2)
usb.rts = False
usb.dtr = False
end = time.time() + 6
while time.time() < end:
    try:
        if usb.readline().startswith(b"A,"):  # only the stage firmware sends this
            sys.exit(0)
    except serial.SerialException:
        break
print("The ESP32 does not answer. Unplug the USB cable, plug it in again, then: bash stage.sh look")
sys.exit(1)
