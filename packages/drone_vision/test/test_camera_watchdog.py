"""The stream watchdog added to picamera2's null preview for birdie.

The patched file is scripts/picamera2_null_preview.py. It runs inside the
driver-camera container, so this drives it with a stand-in for Picamera2.
"""

import importlib.util
import os
import threading
import time
from pathlib import Path

import pytest

PATCHED = Path(__file__).resolve().parents[3] / "scripts" / "picamera2_null_preview.py"
spec = importlib.util.spec_from_file_location("birdie_null_preview", PATCHED)
null_preview = importlib.util.module_from_spec(spec)
spec.loader.exec_module(null_preview)


class Camera:
    """What the preview thread touches on a Picamera2."""

    def __init__(self, heal_on_start=True, start_fails=False):
        self.notifyme_r, self.notifyme_w = os.pipe2(os.O_NONBLOCK)
        self.notifymeread = os.fdopen(self.notifyme_r, "rb")
        self.lock = threading.Lock()
        self.frames = 0
        self.started = False
        self._requests = []
        self.completed_requests = []
        self._job_list = []
        self.flowing = True
        self.heal_on_start = heal_on_start
        self.start_fails = start_fails
        self.starts = 0
        self.stops = 0
        self.processed = 0
        self.pending = 0

    def attach_preview(self, preview):
        pass

    def detach_preview(self):
        pass

    def process_requests(self, display):
        self.processed += 1
        self.frames += self.pending
        self.pending = 0

    def stop_(self):
        assert self.lock.locked()
        self.stops += 1
        self.started = False

    def start_(self):
        assert self.lock.locked()
        if self.start_fails:
            raise RuntimeError("camera did not start")
        self.starts += 1
        self.started = True
        if self.heal_on_start:
            self.flowing = True

    def deliver(self):
        """One completed frame, the way the listen thread hands it over."""
        self.pending += 1
        os.write(self.notifyme_w, b"\x00")


class Rig:
    def __init__(self, tmp_path, **camera):
        self.camera = Camera(**camera)
        self.said = []
        self.preview = null_preview.NullPreview()
        self.preview.STALL_S = 0.3
        self.preview.START_S = 0.6
        self.preview.TEST_FILE = str(tmp_path / "restart")
        self.preview._say = self.said.append
        self.done = threading.Event()
        self.feeder = threading.Thread(target=self.feed, daemon=True)

    def feed(self):
        while not self.done.is_set():
            if self.camera.started and self.camera.flowing:
                self.camera.deliver()
            time.sleep(0.02)

    def __enter__(self):
        self.preview.start(self.camera)
        self.feeder.start()
        return self

    def __exit__(self, *exc):
        self.done.set()
        self.feeder.join()
        self.preview.stop()


def test_a_flowing_stream_is_left_alone(tmp_path):
    with Rig(tmp_path) as rig:
        rig.camera.started = True
        time.sleep(1.2)
        assert rig.camera.frames > 20
        assert rig.camera.stops == 0 and rig.camera.starts == 0
        assert rig.said == []


def test_a_stalled_stream_is_restarted_in_place_once(tmp_path):
    with Rig(tmp_path) as rig:
        rig.camera.started = True
        time.sleep(0.5)
        rig.camera._job_list.append("capture")
        rig.camera.flowing = False
        time.sleep(1.2)
        assert rig.camera.stops == 1 and rig.camera.starts == 1
        before = rig.camera.frames
        time.sleep(0.5)
        assert rig.camera.frames > before
        assert rig.camera.stops == 1
        assert "restarting the stream (1 of 2)" in rig.said[0]
        assert "1 waiting" in rig.said[0]
        assert rig.said[-1] == "frames are back after 1 restart(s)"


def test_a_stream_that_stays_dead_is_left_to_the_guard(tmp_path):
    with Rig(tmp_path, heal_on_start=False) as rig:
        rig.camera.started = True
        time.sleep(0.5)
        rig.camera.flowing = False
        time.sleep(3.0)
        assert rig.camera.stops == 2 and rig.camera.starts == 2
        assert rig.said[-1] == "no more restarts here until a frame arrives"
        rig.camera.flowing = True
        time.sleep(0.5)
        assert rig.said[-1] == "frames are back after 2 restart(s)"
        # Once frames have come back, a new stall gets its own restarts.
        rig.camera.flowing = False
        time.sleep(0.7)
        assert rig.camera.stops == 3


def test_a_stopped_camera_is_not_a_stall(tmp_path):
    with Rig(tmp_path) as rig:
        time.sleep(1.5)
        assert rig.camera.stops == 0 and rig.camera.starts == 0


def test_the_first_frame_after_a_start_gets_longer(tmp_path):
    with Rig(tmp_path, heal_on_start=False) as rig:
        rig.camera.flowing = False
        rig.camera.started = True
        time.sleep(0.45)
        assert rig.camera.stops == 0
        time.sleep(0.6)
        assert rig.camera.stops == 1


def test_a_start_that_fails_does_not_end_the_thread(tmp_path):
    with Rig(tmp_path, start_fails=True) as rig:
        rig.camera.started = True
        time.sleep(0.4)
        rig.camera.flowing = False
        time.sleep(1.5)
        assert rig.camera.stops == 1 and rig.camera.starts == 0
        assert any("restart failed" in line for line in rig.said)
        assert rig.preview.thread.is_alive()


def test_requests_are_taken_on_a_timeout_too(tmp_path):
    with Rig(tmp_path) as rig:
        time.sleep(0.7)
        assert rig.camera.processed >= 2
        rig.camera.pending = 1  # a frame whose wake-up byte never came
        time.sleep(0.5)
        assert rig.camera.frames == 1


def test_the_test_file_runs_one_restart(tmp_path):
    with Rig(tmp_path) as rig:
        rig.camera.started = True
        time.sleep(0.3)
        Path(rig.preview.TEST_FILE).touch()
        time.sleep(1.6)
        assert rig.camera.stops == 1 and rig.camera.starts == 1
        assert not Path(rig.preview.TEST_FILE).exists()
        assert rig.said == ["restart asked for by the test file"]
        before = rig.camera.frames
        time.sleep(0.3)
        assert rig.camera.frames > before


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-q"]))
