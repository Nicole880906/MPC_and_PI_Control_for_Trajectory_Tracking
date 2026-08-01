import numpy as np


def wrap_angle(angle: np.ndarray | float) -> np.ndarray | float:
    return np.arctan2(np.sin(angle), np.cos(angle))


class ValueFunction:
    def __init__(self, T: int, ex_space, ey_space, etheta_space):
        self.T = T
        self.ex_space = np.asarray(ex_space)
        self.ey_space = np.asarray(ey_space)
        self.etheta_space = np.asarray(etheta_space)

    def copy_from(self, other):
        """
        Update the underlying value function storage with another value function
        """
        raise NotImplementedError

    def update(self, t, ex, ey, etheta, target_value):
        """
        Update the value function at given states
        Args:
            t: time step
            ex: x position error
            ey: y position error
            etheta: theta error
            target_value: target value
        """
        raise NotImplementedError

    def __call__(self, t, ex, ey, etheta):
        """
        Get the value function results at given states
        Args:
            t: time step
            ex: x position error
            ey: y position error
            etheta: theta error
        Returns:
            value function results
        """
        raise NotImplementedError

    def copy(self):
        """
        Create a copy of the value function
        Returns:
            a copy of the value function
        """
        raise NotImplementedError


class GridValueFunction(ValueFunction):
    """
    Grid-based value function
    """

    def __init__(self, T: int, ex_space, ey_space, etheta_space, init_value: float = 0.0):
        super().__init__(T, ex_space, ey_space, etheta_space)
        shape = (T, len(self.ex_space), len(self.ey_space), len(self.etheta_space))
        self.values = np.full(shape, init_value, dtype=float)

    def copy_from(self, other: "GridValueFunction"):
        self.values[:] = other.values

    def update(self, t, ex, ey, etheta, target_value):
        ix, iy, itheta = self.metric_to_index(ex, ey, etheta)
        self.values[t % self.T, ix, iy, itheta] = target_value

    def __call__(self, t, ex, ey, etheta):
        ix, iy, itheta = self.metric_to_index(ex, ey, etheta)
        return self.values[t % self.T, ix, iy, itheta]

    def copy(self):
        vf = GridValueFunction(
            self.T,
            self.ex_space,
            self.ey_space,
            self.etheta_space,
            init_value=0.0,
        )
        vf.values = self.values.copy()
        return vf
        
    def metric_to_index(self, ex, ey, etheta) -> tuple[int, int, int]:
        ex = float(ex)
        ey = float(ey)
        etheta = float(wrap_angle(etheta))
        ix = int(np.clip(np.searchsorted(self.ex_space, ex), 0, len(self.ex_space) - 1))
        iy = int(np.clip(np.searchsorted(self.ey_space, ey), 0, len(self.ey_space) - 1))
        itheta = int(np.searchsorted(self.etheta_space, etheta)) % len(self.etheta_space)
        return ix, iy, itheta

class FeatureValueFunction(ValueFunction):
    """
    Feature-based value function
    """

    def __init__(self, *args, **kwargs):
        raise NotImplementedError("FeatureValueFunction is optional (Part 3).")
