"""Release the native detector's decoding tables while their tag families still exist."""

from pupil_apriltags import Detector as _Detector


class Detector(_Detector):
    """Keep the same detection API for the Pi, calibration and camera replays."""

    def __del__(self):
        # In pupil-apriltags 1.0.4.post11 the Python finalizer frees the
        # families first. The C detector still visits them on destruction.
        # Detach the families first, as the C API supports, then let the
        # binding free its own allocations. An empty family list is safe.
        ptr = getattr(self, "tag_detector_ptr", None)
        if ptr:
            clear = self.libc.apriltag_detector_clear_families
            clear.argtypes = [type(ptr)]
            clear.restype = None
            clear(ptr)
            super().__del__()
            self.tag_detector_ptr = None
