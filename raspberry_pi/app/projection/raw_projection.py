from typing import override

import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray

from app.projection.projection_base import ProjectionBase
from app.projection.projection_protocol import ProjectionFactory


class RawProjection(ProjectionBase):
    def __init__(self) -> None:
        pass

    @override
    def undistort(self, img: MatLike) -> MatLike:
        """Do not undistort."""
        return img

    @override
    def K(self) -> MatLike:
        """Do not normalize."""
        return np.eye(3)

    @override
    def cov(self, cov: NDArray[np.float32], pairs: MatLike) -> NDArray[np.float32]:
        """Do not stretch."""
        N = pairs.shape[0]
        return np.broadcast_to(cov, (N, 2, 2))

    @override
    def ns_per_row(self) -> int:
        """Global shutter."""
        return 0

    @override
    def distort(self, p: tuple[float, float]) -> tuple[float, float]:
        """Do not distort."""
        return p

    @override
    def unproject(self, p: tuple[float, float]) -> tuple[float, float, float]:
        """Do not unnormalize."""
        return (p[0], p[1], 1)


class RawProjectionFactory(ProjectionFactory):
    """Use this for camera calibration, so we send raw pixels."""
    def __init__(self) -> None:
        pass

    @override
    def get(
        self,
        ns_per_row: int,
        width: int,
        height: int,
    ) -> RawProjection:
        return RawProjection()
