import itertools
import numpy as np
from worker import DropConfig


MATERIALS: dict[str, tuple[float, float]] = {
    "rubber":      (0.8, 1.0),
    "steel":       (0.3, 0.2),
    "wood":        (0.4, 0.5),
    "ice":         (0.1, 0.05),
    "foam":        (0.05, 0.8),
    "bouncy_ball": (0.95, 0.4),
}

SHAPES = ["sphere", "box", "cylinder", "capsule"]


def make_config(
    shape_type:  str   = "sphere",
    material:    str   = "rubber",
    drop_height: float = 3.0,
    drop_pos_xy: tuple = (0.0, 0.0),
    n_bodies:    int   = 5,
    mass:        float = 1.0,
    seed:        int   = 0,
) -> DropConfig:
    if material not in MATERIALS:
        raise ValueError(
            f"unknown material {material!r}. "
            f"choose from {list(MATERIALS)}"
        )
    restitution, friction = MATERIALS[material]
    return DropConfig(
        shape_type       = shape_type,
        mass             = mass,
        restitution      = restitution,
        lateral_friction = friction,
        drop_height      = drop_height,
        drop_pos_xy      = drop_pos_xy,
        n_bodies         = n_bodies,
        seed             = seed,
    )


def grid_experiment(
    shapes:         list = None,
    materials:      list = None,
    drop_heights:   list = None,
    n_bodies:       int  = 5,
    seeds_per_cell: int  = 3,
) -> list[DropConfig]:
    shapes       = shapes       or SHAPES
    materials    = materials    or list(MATERIALS.keys())
    drop_heights = drop_heights or [1.5, 3.0, 5.0]

    configs = []
    seed_counter = 0

    for shape, material, height in itertools.product(
            shapes, materials, drop_heights):
        for _ in range(seeds_per_cell):
            configs.append(make_config(
                shape_type  = shape,
                material    = material,
                drop_height = height,
                n_bodies    = n_bodies,
                seed        = seed_counter,
            ))
            seed_counter += 1

    return configs


def random_experiment(
    n_configs: int = 64,
    rng_seed:  int = 42,
) -> list[DropConfig]:
    rng = np.random.default_rng(rng_seed)
    material_names = list(MATERIALS.keys())
    configs = []

    for i in range(n_configs):
        configs.append(make_config(
            shape_type  = str(rng.choice(SHAPES)),
            material    = str(rng.choice(material_names)),
            drop_height = float(rng.uniform(1.0, 6.0)),
            drop_pos_xy = (float(rng.uniform(-1.0, 1.0)),
                           float(rng.uniform(-1.0, 1.0))),
            n_bodies    = int(rng.integers(2, 12)),
            mass        = float(rng.uniform(0.1, 5.0)),
            seed        = i,
        ))

    return configs


def sweep_restitution(
    shape:    str = "sphere",
    n_points: int = 10,
    n_bodies: int = 4,
) -> list[DropConfig]:
    configs = []
    for i, r in enumerate(np.linspace(0.0, 1.0, n_points)):
        configs.append(DropConfig(
            shape_type       = shape,
            mass             = 1.0,
            restitution      = float(r),
            lateral_friction = 0.5,
            drop_height      = 3.0,
            drop_pos_xy      = (0.0, 0.0),
            n_bodies         = n_bodies,
            seed             = i,
        ))
    return configs


def sweep_friction(
    shape:    str = "sphere",
    n_points: int = 10,
    n_bodies: int = 4,
) -> list[DropConfig]:
    configs = []
    for i, f in enumerate(np.linspace(0.0, 2.0, n_points)):
        configs.append(DropConfig(
            shape_type       = shape,
            mass             = 1.0,
            restitution      = 0.5,
            lateral_friction = float(f),
            drop_height      = 3.0,
            drop_pos_xy      = (0.0, 0.0),
            n_bodies         = n_bodies,
            seed             = i,
        ))
    return configs