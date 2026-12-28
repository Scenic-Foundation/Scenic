from abc import abstractmethod
import math

from scenic.core.utils import sqrt2


class TrafficFlow:
    @abstractmethod
    def expected_vehs(self, stime: float, etime: float) -> float:
        pass


class ConstantTrafficFlow(TrafficFlow):
    def __init__(
        self, num_vehs: float, stime: float | None = None, etime: float | None = None
    ) -> None:
        self.num_vehs = num_vehs
        self.stime = stime if stime is not None else 0
        self.etime = etime if etime is not None else 24 * 60 * 60
        if self.etime <= self.stime:
            raise ValueError(
                f"etime must be greater than stime {self.stime, self.etime}."
            )

        self.vps = self.num_vehs / (self.etime - self.stime)

    def expected_vehs(self, stime: float, etime: float) -> float:
        if etime <= stime:
            raise ValueError("etime must be greater than stime.")

        clamped_stime = min(self.etime, max(stime, self.stime))
        clamped_etime = min(self.etime, max(etime, self.stime))

        return (clamped_etime - clamped_stime) * self.vps


class NormalTrafficFlow(TrafficFlow):
    def __init__(self, num_vehs: float, mean: float, stddev: float) -> None:
        self.num_vehs = num_vehs
        self.mean = mean
        self.stddev = stddev

    def expected_vehs(self, stime: float, etime: float) -> float:
        return self.num_vehs * (self.cdf(etime) - self.cdf(stime))

    def cdf(self, x: float) -> float:
        return (1 + math.erf((x - self.mean) / (sqrt2 * self.stddev))) / 2
