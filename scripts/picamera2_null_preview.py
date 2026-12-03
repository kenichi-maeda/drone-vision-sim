"""Null preview"""

# birdie: this is picamera2 0.3.36 previews/null_preview.py with a stream
# watchdog added to thread_func. It replaces that file inside the
# driver-camera container. See docs/real_drone.md in drone-vision-sim.
#
# On birdie the stream stops while the sensor keeps sending frames: libcamera
# completes no more requests, the driver's capture_array waits forever, and
# nothing is logged. This thread is the camera event loop, so it is the one
# place that still runs. When the stream is started and no frame has arrived
# for STALL_S, it stops and starts the stream in place. The driver process,
# its shared memory, and the ROS camera bridge all stay up. After MAX_TRIES
# restarts without a frame it goes quiet, the driver uses no CPU, and the
# guard on the Pi host recovers it from outside.

import os
import sys
import threading
import time
from logging import getLogger

_log = getLogger(__name__)


class NullPreview:
    """Null Preview"""

    STALL_S = 1.0  # started, and no frame for this long, is a stall
    START_S = 4.0  # time allowed for the first frame after a start
    MAX_TRIES = 2  # restarts in place before leaving it to the guard
    TEST_FILE = "/tmp/birdie-camera-restart"  # touch this to run one restart

    @staticmethod
    def _say(text):
        sys.stderr.write(f"birdie camera watchdog: {text}\n")
        sys.stderr.flush()

    def _restart_stream(self, picam2):
        """Stop and start the stream on this thread. True when it started again."""
        try:
            # Jobs run stop_ and start_ with this lock held. A waiting capture
            # stays on the job list and gets the first frame after the start.
            with picam2.lock:
                picam2.stop_()
                picam2.start_()
            return True
        except Exception as exc:
            self._say(f"restart failed: {exc!r}")
            return False

    def thread_func(self, picam2):
        """Thread function

        :param picam2: picamera2 object
        :type picam2: Picamera2
        """
        import selectors

        sel = selectors.DefaultSelector()
        sel.register(picam2.notifyme_r, selectors.EVENT_READ, self.handle_request)
        self._started.set()

        frames = picam2.frames
        since = time.monotonic()  # last new frame, or last start
        running = False  # a frame has arrived since the last start
        tries = 0
        next_test = since + 1.0

        while not self._abort.is_set():
            events = sel.select(0.2)
            if events:
                try:
                    picam2.notifymeread.read()
                except BlockingIOError:
                    pass
            # Also on a timeout, so a request that missed its wake-up is taken.
            self.handle_request(picam2)

            now = time.monotonic()
            if picam2.frames != frames:
                frames = picam2.frames
                since = now
                if tries:
                    self._say(f"frames are back after {tries} restart(s)")
                running = True
                tries = 0
            elif not picam2.started:
                since = now
                running = False
            elif tries < self.MAX_TRIES and now - since > (self.STALL_S if running else self.START_S):
                tries += 1
                self._say(
                    f"no frame for {now - since:.1f} s, restarting the stream ({tries} of {self.MAX_TRIES}): "
                    f"{len(picam2._requests)} unseen, {len(picam2.completed_requests)} held, "
                    f"{len(picam2._job_list)} waiting"
                )
                self._restart_stream(picam2)
                since = time.monotonic()
                running = False
                if tries == self.MAX_TRIES:
                    self._say("no more restarts here until a frame arrives")

            if now >= next_test:
                next_test = now + 1.0
                if os.path.exists(self.TEST_FILE):
                    try:
                        os.remove(self.TEST_FILE)
                    except OSError:
                        pass
                    self._say("restart asked for by the test file")
                    self._restart_stream(picam2)
                    since = time.monotonic()
                    running = False

    def __init__(self, x=None, y=None, width=None, height=None, transform=None):
        """Initialise null preview

        :param x: X position, defaults to None
        :type x: int, optional
        :param y: Y position, defaults to None
        :type y: int, optional
        :param width: Width, defaults to None
        :type width: int, optional
        :param height: Height, defaults to None
        :type height: int, optional
        :param transform: Transform, defaults to None
        :type transform: libcamera.Transform, optional
        """
        # Ignore width and height as they are meaningless. We only accept them so as to
        # be a drop-in replacement for the Qt/DRM previews.
        self.size = (width, height)
        self._abort = threading.Event()
        self._started = threading.Event()
        self.picam2 = None

    def start(self, picam2):
        """Starts null preview

        :param picam2: Picamera2 object
        :type picam2: Picamera2
        """
        self.picam2 = picam2
        picam2.attach_preview(self)
        self._started.clear()
        self._abort.clear()
        self.thread = threading.Thread(target=self.thread_func, args=(picam2,))
        self.thread.setDaemon(True)
        self.thread.start()
        self._started.wait()

    def set_overlay(self, overlay):
        """Sets overlay

        :param overlay: Overlay
        """
        # This only exists so as to have the same interface as other preview windows.

    def render_request(self, completed_request):
        """Draw the camera image. For the NullPreview, there is nothing to do."""
        pass

    def handle_request(self, picam2):
        """Handle requests

        :param picam2: picamera2 object
        :type picam2: Picamera2
        """
        try:
            picam2.process_requests(self)
        except Exception as e:
            _log.exception("Exception during process_requests()", exc_info=e)
            raise

    def stop(self):
        """Stop preview"""
        self._abort.set()
        self.thread.join()
        self.picam2.detach_preview()
        self.picam2 = None

    def set_title_function(self, function):
        pass
