"""The HAYEAR microscope (HY-5130) over USB. Every frame comes with the time it was taken, on the clock of time.monotonic()."""
import queue
import threading
import time

import AVFoundation as av
import CoreMedia as cm
import libdispatch
import numpy as np
import objc
import Quartz
from Foundation import NSObject

NAME = "HY-5130"  # only ever this one, never the MacBook or iPhone camera
WIDTH, HEIGHT = 1920, 1080


class _Receiver(NSObject, protocols=[objc.protocolNamed("AVCaptureVideoDataOutputSampleBufferDelegate")]):
    def captureOutput_didOutputSampleBuffer_fromConnection_(self, output, sample, connection):
        self.owner._frame(sample)

    def captureOutput_didDropSampleBuffer_fromConnection_(self, output, sample, connection):
        self.owner.dropped += 1


class Microscope:
    def __init__(self, waiting=90):
        self.frames = queue.Queue(waiting)
        self.dropped = 0
        self.session = None

    def __enter__(self):
        allow()
        device = next((d for d in av.AVCaptureDevice.devicesWithMediaType_(av.AVMediaTypeVideo)
                       if d.localizedName() == NAME), None)
        if device is None:
            raise RuntimeError("microscope not found: check its USB cable and that it is on")
        self.session = av.AVCaptureSession.alloc().init()
        source, error = av.AVCaptureDeviceInput.deviceInputWithDevice_error_(device, None)
        if source is None:
            raise RuntimeError(f"microscope: {error}")
        output = av.AVCaptureVideoDataOutput.alloc().init()
        output.setVideoSettings_({str(Quartz.kCVPixelBufferPixelFormatTypeKey): Quartz.kCVPixelFormatType_32BGRA})
        self.receiver = _Receiver.alloc().init()
        self.receiver.owner = self
        output.setSampleBufferDelegate_queue_(self.receiver, libdispatch.dispatch_queue_create(b"microscope", None))
        self.session.addInput_(source)
        self.session.addOutput_(output)
        best = [f for f in device.formats()
                if (s := cm.CMVideoFormatDescriptionGetDimensions(f.formatDescription())).width == WIDTH and s.height == HEIGHT]
        self.session.startRunning()
        if best and device.lockForConfiguration_(None)[0]:
            device.setActiveFormat_(best[0])
            device.unlockForConfiguration()
        return self

    def __exit__(self, *error):
        self.session.stopRunning()

    def _frame(self, sample):
        with objc.autorelease_pool():
            stamp = cm.CMTimeGetSeconds(cm.CMSampleBufferGetPresentationTimeStamp(sample))
            buffer = cm.CMSampleBufferGetImageBuffer(sample)
            Quartz.CVPixelBufferLockBaseAddress(buffer, 1)
            rows, stride = Quartz.CVPixelBufferGetHeight(buffer), Quartz.CVPixelBufferGetBytesPerRow(buffer)
            columns = Quartz.CVPixelBufferGetWidth(buffer)
            data = Quartz.CVPixelBufferGetBaseAddress(buffer).as_buffer(rows * stride)
            image = np.frombuffer(data, np.uint8).reshape(rows, stride)[:, :columns * 4].reshape(rows, columns, 4)[:, :, :3].copy()
            Quartz.CVPixelBufferUnlockBaseAddress(buffer, 1)
        try:
            self.frames.put_nowait((stamp, image))
        except queue.Full:
            self.dropped += 1

    def read(self, timeout=5):
        """The next frame: (time, image)."""
        try:
            return self.frames.get(timeout=timeout)
        except queue.Empty:
            raise RuntimeError("no picture from the microscope") from None

    def fresh(self):
        """A frame that is taken from now on."""
        now = time.monotonic()
        while True:
            stamp, image = self.read()
            if stamp >= now:
                return stamp, image


def allow():
    status = av.AVCaptureDevice.authorizationStatusForMediaType_(av.AVMediaTypeVideo)
    if status == 0:
        done = threading.Event()
        av.AVCaptureDevice.requestAccessForMediaType_completionHandler_(av.AVMediaTypeVideo, lambda ok: done.set())
        done.wait(50)
        status = av.AVCaptureDevice.authorizationStatusForMediaType_(av.AVMediaTypeVideo)
    if status != 3:
        raise RuntimeError("camera access is off: System Settings > Privacy & Security > Camera, allow your terminal app")

