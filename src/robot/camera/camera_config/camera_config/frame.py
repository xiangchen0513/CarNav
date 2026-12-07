from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class RGBDFrame:
    """BGR image and aligned depth in mm; source time is not wall-clock age."""

    color: np.ndarray
    depth_mm: np.ndarray
    sequence: int
    timestamp_sec: float
    timestamp_domain: str
    received_monotonic: float
