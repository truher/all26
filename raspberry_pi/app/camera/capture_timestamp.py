# pylint: disable=C0114,E0401,R0903
from typing import Any, cast

# For when the camera doesn't report the exposure time,
# and there's no configured exposure time either.
DEFAULT_EXPOSURE_US: int = 1000


class CaptureTimestamp:
    """Estimate the age of a frame based on config and metadata."""

    def __init__(
        self,
        extra_delay_ms: float,
        ae_enable: bool,
        exposure_us: int,
    ) -> None:

        self._extra_us = cast(int, extra_delay_ms * 1000)
        """Calibrated extra delay in microseconds, using "camera_delay" app."""

        if ae_enable:
            # AE is on, or missing, so just guess
            self._fallback_exposure_us = DEFAULT_EXPOSURE_US
        else:
            # Use the configured fixed exposure time
            self._fallback_exposure_us = exposure_us

    def timestamp_boottime_us(self, metadata: dict[str, Any]) -> int:
        """Timestamp of the capture instant of the center of the frame,
        using CLOCK_BOOTTIME, in microseconds."""

        # Time of first row received, in microseconds.
        # Uses the *boot-time* clock.
        # This is roughly the "readout timestamp".
        # It's a pleasant surprise that the libcamera UVC implementation
        # works correctly, with the timestamp from the real sensor metadata.
        sensor_timestamp_us = cast(int, metadata["SensorTimestamp"]) // 1000

        # Delay due to exposure duration.
        half_exposure_us = self._get_half_exposure_us(metadata)

        return self.timestamp_boottime_us2(sensor_timestamp_us, half_exposure_us)

    def timestamp_boottime_us2(self, sensor_timestamp_us: int, half_exposure_us: int) -> int:

        # The actual capture is a little bit earlier; subtract a little extra.
        return sensor_timestamp_us - half_exposure_us - self._extra_us

    def _get_half_exposure_us(self, metadata: dict[str, Any]) -> int:
        """The exposure itself takes time, producing a blur on the sensor.
        Assume the target is found in the middle of the blur, so the
        correct time is the middle of the exposure duration."""

        # Divide by 2 to get the "middle" of the exposure duration.
        return self._get_exposure_us(metadata) // 2

    def _get_exposure_us(self, metadata: dict[str, Any]) -> int:
        """Exposure duration from metadata or fallback."""
        if "ExposureTime" in metadata:
            # Sometimes exposure time is available in metadata.
            return cast(int, metadata["ExposureTime"])
        # Sometimes exposure time configured as a constant.
        return self._fallback_exposure_us
