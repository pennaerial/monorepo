"""IARC Mission 10 mine placement; all distances are Gazebo ENU metres."""

import math
import random

import rclpy
from pydantic import BaseModel, ConfigDict, Field, model_validator
from rclpy.executors import ExternalShutdownException

from sim.entity import Entity
from sim.world_gen.world_node import WorldNode

XY = tuple[float, float]
# Rules v3.1.3, p. 8: 100 yards long, 80 feet wide. Start 5 m beyond UAV origin.
X_MIN, X_MAX = -12.192, 12.192
Y_MIN, Y_MAX = 5.0, 96.44
MINE_RADIUS = 0.07  # Encloses the centred 120 x 66 mm mesh at every yaw.
MINE_CLEARANCE = 0.3048  # Rules p. 2: one foot around each mine.


def segment_distance(point: XY, start: XY, end: XY) -> float:
    """Measure point-to-segment distance, including degenerate route segments."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_sq = dx * dx + dy * dy
    # Clamp the projection to the segment instead of the infinite line.
    t = (
        0.0
        if length_sq == 0
        else max(
            0.0, min(1.0, ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_sq)
        )
    )
    return math.hypot(point[0] - start[0] - t * dx, point[1] - start[1] - t * dy)


class MinefieldConfig(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    seed: int | None = None
    num_mines: int = Field(default=250, ge=0)
    min_spacing: float = Field(default=0.3, ge=2 * MINE_RADIUS)
    path_width: float = Field(default=1.2, ge=0.6096)
    safe_path: list[XY] = Field(
        default_factory=lambda: [(0, 5), (-5, 25), (5, 45), (-5, 65), (4, 85), (0, 96.44)],
        min_length=2,
    )

    @model_validator(mode="after")
    def validate_path(self):
        """Require a start-to-finish safe route with room for its walking width."""
        half_width = self.path_width / 2
        if self.safe_path[0][1] != Y_MIN or self.safe_path[-1][1] != Y_MAX:
            raise ValueError("safe_path must connect the start y=5 to the finish y=96.44")
        if any(
            not (X_MIN + half_width <= x <= X_MAX - half_width and Y_MIN <= y <= Y_MAX)
            for x, y in self.safe_path
        ):
            raise ValueError("safe_path and its walking width must fit inside the arena")
        return self


def sample_position(rng: random.Random) -> XY:
    """Placement policy: replace this sampler to add clustered/weighted distributions.

    Bounds, spacing and the safe route are enforced separately by generate_layout.
    """
    return (
        rng.uniform(X_MIN + MINE_RADIUS, X_MAX - MINE_RADIUS),
        rng.uniform(Y_MIN + MINE_RADIUS, Y_MAX - MINE_RADIUS),
    )


def generate_layout(config: MinefieldConfig) -> list[tuple[float, float, float]]:
    """Return (x, y, yaw) triples, or fail rather than silently underfill a field."""
    rng = random.Random(config.seed)
    placed: list[tuple[float, float, float]] = []
    # Keep mine edges beyond both the walking corridor and required clearance.
    clearance = config.path_width / 2 + MINE_CLEARANCE + MINE_RADIUS
    for _ in range(config.num_mines):
        for _ in range(10000):
            x, y = sample_position(rng)
            if not (
                X_MIN + MINE_RADIUS <= x <= X_MAX - MINE_RADIUS
                and Y_MIN + MINE_RADIUS <= y <= Y_MAX - MINE_RADIUS
            ):
                continue
            if any(
                segment_distance((x, y), a, b) < clearance
                for a, b in zip(config.safe_path, config.safe_path[1:])
            ):
                continue
            if any(math.hypot(x - px, y - py) < config.min_spacing for px, py, _ in placed):
                continue
            placed.append((x, y, rng.uniform(-math.pi, math.pi)))
            break
        else:
            raise ValueError(
                f"Could only place {len(placed)}/{config.num_mines} mines; "
                "reduce count/spacing or narrow the reserved path"
            )
    return placed


class IARCWorldNode(WorldNode):
    def __init__(self):
        """Load placement settings and log the seed needed to reproduce the field."""
        super().__init__("iarc_world_node")
        self.config = MinefieldConfig.model_validate(self.sim_params.world.config)
        if self.config.seed is None:
            self.config.seed = random.SystemRandom().getrandbits(32)
        self.get_logger().debug(
            f"Minefield: {self.config.num_mines} mines, seed={self.config.seed}"
        )
        self.generated = False

    def generate_world(self) -> bool:
        """Generate and spawn the mine models once per world-node instance."""
        if self.generated:
            self.get_logger().warning(
                "Minefield already generated; restart Gazebo for a new layout"
            )
            return False
        try:
            layout = generate_layout(self.config)
        except ValueError as exc:
            self.get_logger().error(str(exc))
            return False
        entities = [
            Entity(
                name=f"iarc_mine_{i:04d}",
                model="iarc_mine",
                world=self.world,
                position=(x, y, 0.001),
                rpy=(0.0, 0.0, yaw),
            )
            for i, (x, y, yaw) in enumerate(layout)
        ]
        self.generated = self.spawn_entities(entities)
        if self.generated:
            self.get_logger().info(f"{len(entities)} mines generated (seed={self.config.seed})")
        return self.generated


def main(args=None):
    """Run the ROS world generator and release the node on shutdown."""
    rclpy.init(args=args)
    node = None
    try:
        node = IARCWorldNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
