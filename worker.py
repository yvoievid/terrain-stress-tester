import pybullet as p
from pybullet_utils.bullet_client import BulletClient
import dataclasses
import numpy as np
from multiprocessing import Pipe

@dataclasses.dataclass
class DropConfig:
    shape_type: str          # "sphere" | "box" | "cylinder" | "capsule"
    mass: float              # kg — how heavy each body is
    restitution: float       # 0.0–1.0 — bounciness (0=dead, 1=perfectly elastic)
    lateral_friction: float  # 0.0–2.0 — surface grip
    drop_height: float       # metres above terrain
    drop_pos_xy: tuple       # (x, y) world centre of the drop zone
    n_bodies: int            # how many bodies to drop simultaneously
    seed: int
    
@dataclasses.dataclass
class ContactResult:
    worker_id: int                # which worker produced this (filled in by pool)
    config: DropConfig            # the original input — kept for grouping in analysis
    n_contacts: int               # total contact events observed across all steps
    mean_normal_force: float      # average impact force in Newtons
    max_normal_force: float       # peak force seen in any single contact
    mean_lateral_impulse: float   # average friction force magnitude
    contact_positions: np.ndarray # shape (n_contacts, 3) — world XYZ of each hit
    steps_simulated: int 
    
    
def worker_fn(worker_id, pipe):
    client = BulletClient(connection_mode=p.DIRECT)
    
    while True:
        if not pipe.poll(timeout=30.0):
            break
        
        cmd, payload = pipe.recv()
        if cmd == "PING":
                pipe.send("PONG")
                
        elif cmd == "STEP":
            result = _run_simulation(client, payload["config"], payload["n_steps"])
            pipe.send(result)
        
        elif cmd == "CLOSE":
            pipe.send(None)
            break

def _create_shape(client, shape_type):
    if shape_type == "sphere":
        return client.createCollisionShape(
            p.GEOM_SPHERE, radius=0.15)

    elif shape_type == "box":
        return client.createCollisionShape(
            p.GEOM_BOX, halfExtents=[0.1, 0.1, 0.1])

    elif shape_type == "cylinder":
        return client.createCollisionShape(
            p.GEOM_CYLINDER, radius=0.08, height=0.25)

    elif shape_type == "capsule":
        return client.createCollisionShape(
            p.GEOM_CAPSULE, radius=0.08, height=0.2)

def _load_terrain(client, seed):
    rng = np.random.default_rng(seed)
    size=64 
    heights = rng.uniform(0, 0.3, (size, size)).flatten().tolist()
    
    terrain_shape = client.createCollisionShape(
        p.GEOM_HEIGHTFIELD,
        meshScale=[0.1, 0.1, 1.0],
        heightfieldData =heights, 
        numHeightfieldRows = size, 
        numHeightfieldColumns = size
    )
    
    terrain_id = client.createMultiBody(
        baseMass=0,
        baseCollisionShapeIndex=terrain_shape,
        basePosition=[0,0,0]
    )
    client.changeDynamics(terrain_id, -1, lateralFriction=0.8, restitution=0.3)
    return terrain_id
    
def _create_body(client: BulletClient, shape_id: int, cfg: DropConfig, rng: np.random.Generator, index: int) -> int:
    # ── Position ──────────────────────────────────────────────────────────
    # Scatter bodies randomly around the drop centre.
    # Without the offset they'd all spawn at exactly (x, y)
    # and explode outward — unstable and unrealistic.
    offset_x = cfg.drop_pos_xy[0] + rng.uniform(-0.5, 0.5)
    offset_y = cfg.drop_pos_xy[1] + rng.uniform(-0.5, 0.5)
     
    # Stagger vertically so body 0 spawns at drop_height,
    # body 1 at drop_height + 0.35m, body 2 at drop_height + 0.70m, etc.
    # Without this every body occupies the same Z — instant interpenetration
    # which makes the solver explode with huge forces.
    offset_z = cfg.drop_height + index * 0.35

    start_pos = [offset_x, offset_y, offset_z]
    
    # ── Orientation ───────────────────────────────────────────────────────
    # Random rotation so boxes and cylinders land at varied angles.
    # Spheres don't care about rotation but it doesn't hurt them either.
    # PyBullet always wants orientation as a quaternion, never Euler angles
    # directly — so we convert.
    euler_angles = [rng.uniform(0, 3.14)] * 3     # random roll/pitch/yaw
    start_orn = client.getQuaternionFromEuler(euler_angles)
    # ── Create the body ───────────────────────────────────────────────────
    # createMultiBody is the general-purpose body factory.
    # It combines a collision shape + mass + initial pose into a body.
    #
    # baseCollisionShapeIndex — the shape_id from _create_shape.
    #   The same shape_id is reused for every body in the batch (instancing).
    #   One geometry definition, many physics objects.
    #
    # baseVisualShapeIndex=-1 — no visual mesh.
    #   In DIRECT mode there's no renderer, so visual shapes waste memory.
    #
    # baseMass=cfg.mass — non-zero mass makes it dynamic (affected by gravity).
    #   mass=0 would make it static like the terrain.
    body_id = client.createMultiBody(
        baseMass=cfg.mass,
        baseCollisionShapeIndex=shape_id,
        baseVisualShapeIndex=-1,
        basePosition=start_pos,
        baseOrientation=start_orn,
    )

    # ── Apply material properties ─────────────────────────────────────────
    # createMultiBody sets geometry and mass — but NOT surface properties.
    # changeDynamics applies those separately.
    #
    # -1 = base link (the whole body, not a specific joint).
    # restitution — how much kinetic energy is preserved on bounce.
    #   0.0 = dead stop, 1.0 = perfectly elastic (bounces forever in theory).
    # lateralFriction — resistance to sliding.
    #   0.0 = ice, 1.0+ = rubber.
    client.changeDynamics(
        body_id, -1,
        restitution=cfg.restitution,
        lateralFriction=cfg.lateral_friction,
    )

    return body_id


def _run_simulation(client, cfg, n_steps):
    client.resetSimulation()
    client.setGravity(0, 0, -9.81)
    client.setPhysicsEngineParameter(
        fixedTimeStep=1.0/240.0
    )
    
    rng = np.random.default_rng(cfg.seed + 1)
    _load_terrain(client, cfg.seed)
    shape_id = _create_shape(client, cfg.shape_type)
    body_ids = [
        _create_body(client, shape_id, cfg, rng, i)
        for i in range(cfg.n_bodies)
    ]

    # ── Stats accumulators ─────────────────────────────────
    all_positions      = []
    total_normal_force = 0.0
    max_normal_force   = 0.0
    total_lateral      = 0.0
    total_contacts     = 0

    # ── Step loop ──────────────────────────────────────────
    for _ in range(n_steps):
        client.stepSimulation()

        for body_id in body_ids:
            contacts = client.getContactPoints(bodyA=body_id)

            if not contacts:          
                continue

            for c in contacts:
                normal_force = abs(c[9])    # Newtons
                lateral      = abs(c[10])   # friction magnitude
                pos          = list(c[5])   # world XYZ

                total_normal_force += normal_force
                max_normal_force    = max(max_normal_force, normal_force)
                total_lateral      += lateral
                total_contacts     += 1
                all_positions.append(pos)


    mean_normal  = total_normal_force / max(total_contacts, 1)
    mean_lateral = total_lateral      / max(total_contacts, 1)

    positions_arr = (
        np.array(all_positions, dtype=np.float32)
        if all_positions
        else np.empty((0, 3), dtype=np.float32)
    )

    return ContactResult(
        worker_id            = -1,
        config               = cfg,
        n_contacts           = total_contacts,
        mean_normal_force    = float(mean_normal),
        max_normal_force     = float(max_normal_force),
        mean_lateral_impulse = float(mean_lateral),
        contact_positions    = positions_arr,
        steps_simulated      = n_steps,
    )