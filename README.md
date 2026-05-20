# Parallel Terrain Stress-Tester

A PyBullet + Python `multiprocessing` project that drops rigid bodies onto
procedurally-generated terrain across N worker processes and aggregates
contact force statistics.

Built as a learning project to practice:
- PyBullet physics simulation (collision shapes, heightfields, contact queries)
- Python multiprocessing (Process + Pipe, worker pools, fan-out/collect pattern)

---

## Project structure

```
parallel_terrain_stress_tester/
├── worker.py     # BulletClient per process — physics engine
├── pool.py       # WorkerPool — spawn, dispatch, collect, shutdown
├── terrain.py    # DropConfig generators — grid, random, sweep
├── analysis.py   # Aggregate stats + matplotlib plots
├── main.py       # CLI entrypoint
└── output/       # Saved plots (auto-created on first run)
```

### Data flow

```
terrain.py   →  generates list[DropConfig]
    ↓
pool.py      →  fans jobs out to workers, collects results
    ↓
worker.py    →  runs PyBullet simulation, returns ContactResult
    ↓
analysis.py  →  aggregates stats, produces plots
    ↓
main.py      →  CLI tying everything together
```

---

## Installation

```bash
# clone the repo
git clone <your-repo-url>
cd parallel_terrain_stress_tester

# create and activate a virtual environment
python -m venv venv
source venv/bin/activate        # macOS / Linux
venv\Scripts\activate           # Windows

# install dependencies
pip install pybullet pybullet_utils matplotlib numpy
```

---

## Usage

### Grid experiment — full factorial

Every combination of shape × material × drop height.

```bash
# 2 shapes × 2 materials × 1 height × 1 seed = 4 configs
python main.py grid \
  --shapes sphere box \
  --materials rubber steel \
  --heights 3.0 \
  --seeds 1 \
  --workers 2 \
  --steps 120

# all shapes × all materials × 2 heights × 2 seeds = 48 configs
python main.py grid \
  --shapes sphere box cylinder capsule \
  --materials rubber steel wood ice foam bouncy_ball \
  --heights 2.0 4.0 \
  --seeds 2 \
  --workers 4 \
  --steps 240
```

### Sweep — vary one parameter

```bash
# how bounciness affects impact force
python main.py sweep \
  --param restitution \
  --shape sphere \
  --n 10 \
  --workers 2 \
  --steps 240

# how friction affects sliding behaviour
python main.py sweep \
  --param friction \
  --shape box \
  --n 10 \
  --workers 2 \
  --steps 240
```

### Random experiment

```bash
python main.py random \
  --n 32 \
  --workers 4 \
  --steps 180
```

### Scaling benchmark

Measures throughput (sims/sec) and parallel speedup at different worker counts.

```bash
python main.py benchmark \
  --worker-counts 1 2 4 \
  --trials 10 \
  --steps 120
```

### Skip plots

Add `--no-plot` to any command to skip matplotlib output:

```bash
python main.py grid --shapes sphere --materials rubber \
  --heights 3.0 --seeds 1 --workers 1 --steps 60 --no-plot
```

---

## CLI reference

| Argument | Applies to | Default | Description |
|---|---|---|---|
| `--workers` | grid, random, sweep | 4 | Number of worker processes |
| `--steps` | all | 300 | Physics steps per simulation (240 = 1 sec) |
| `--bodies` | all | 5 | Bodies dropped per simulation |
| `--no-plot` | all | False | Skip matplotlib output |
| `--shapes` | grid | sphere box | One or more of: sphere box cylinder capsule |
| `--materials` | grid | rubber steel | One or more material presets (see below) |
| `--heights` | grid | 2.0 4.0 | Drop heights in metres |
| `--seeds` | grid | 2 | Random seeds per grid cell |
| `--n` | random, sweep | 32 / 10 | Number of configs / sweep points |
| `--seed` | random | 42 | RNG seed for config generation |
| `--param` | sweep | restitution | Parameter to sweep: restitution or friction |
| `--shape` | sweep | sphere | Shape to use for sweep |
| `--worker-counts` | benchmark | 1 2 4 | Worker counts to benchmark |
| `--trials` | benchmark | 20 | Simulations per worker count |

---

## Material presets

| Material | Restitution | Lateral friction |
|---|---|---|
| rubber | 0.80 | 1.00 |
| steel | 0.30 | 0.20 |
| wood | 0.40 | 0.50 |
| ice | 0.10 | 0.05 |
| foam | 0.05 | 0.80 |
| bouncy_ball | 0.95 | 0.40 |

---

## Output

### Console

```
=== Grid experiment ===
  shapes:    ['sphere', 'box']
  materials: ['rubber', 'steel']
  workers:   2

generated 4 configs
dispatched 4 jobs across 2 workers
  [1/4] job 0 done — 312 contacts (worker 0, 1.2s)
  [2/4] job 2 done — 287 contacts (worker 0, 1.4s)
  [3/4] job 1 done — 341 contacts (worker 1, 1.5s)
  [4/4] job 3 done — 198 contacts (worker 1, 1.6s)
all 4 jobs done in 1.6s (2.5 sims/sec)

Worker      Shape   Restitution  Contacts  Mean F (N)  Max F (N)
----------------------------------------------------------------
     0     sphere          0.80       312       4.231     18.442
     0     sphere          0.30       287       6.104     22.871
```

### Plots (saved to `output/`)

| File | Description |
|---|---|
| `grid_heatmap.png` | Mean normal force per shape × material cell |
| `grid_distribution.png` | Force histogram grouped by shape type |
| `sweep_restitution.png` | Mean / max force vs restitution coefficient |
| `sweep_friction.png` | Mean / max force vs lateral friction |
| `benchmark_speedup.png` | Throughput and speedup vs number of workers |

---

## Architecture notes

### The golden rule — BulletClient per process

```python
# worker.py — client created INSIDE the worker, after the process starts
def worker_fn(worker_id, pipe):
    client = BulletClient(connection_mode=p.DIRECT)   # HERE, not in parent
    ...
```

PyBullet client IDs are process-local handles. Creating the client in the
parent and passing it to a child process gives the child a dangling integer —
the physics server it points to doesn't exist there.

### Fan-out before collect

```python
# pool.py — send ALL jobs first, then read ALL results
# Never interleave send + recv or you deadlock

# phase 1 — fan out
for job_idx, cfg in enumerate(configs):
    pipes[worker_idx].send(("STEP", {"config": cfg, "n_steps": n_steps}))

# phase 2 — collect
for worker_idx, job_indices in enumerate(worker_queues):
    for job_idx in job_indices:
        result = pipes[worker_idx].recv()
```

If you interleave send and recv in one loop, you serialise the work and
lose all parallelism. Worse — if a worker fills its pipe buffer while you're
blocked reading another worker, you deadlock.

### GUI mode is not supported in workers

PyBullet's GUI mode opens an OpenGL window. On macOS the OS only allows
GUI windows from the main thread of the main process — spawned worker
processes cannot open GUI windows. Workers always use `p.DIRECT`.

---

## Common errors

**`RuntimeError: worker 0 didn't respond to PING`**
The worker crashed on startup before reaching the event loop.
```bash
# confirm pybullet imports cleanly in the active venv
python -c "from worker import worker_fn; print('ok')"

# make sure the venv is activated
source venv/bin/activate
```

**Zero contacts in all results**
Typo `baseColisionShapeIndex` (one `l`) in `_load_terrain` — bodies fall
through terrain. Check for the double-`l` spelling: `baseCollisionShapeIndex`.

**`argparse.ArgumentError: conflicting option string: --workers`**
The `benchmark` subparser uses `--worker-counts`, not `--workers`:
```bash
python main.py benchmark --worker-counts 1 2 4
```

**`if __name__ == "__main__"` missing**
On Windows, omitting this guard causes every spawned worker to re-execute
`main.py`, recursively spawning more workers. Always keep the guard.

---

## Real-world scenarios

### Robotics gripper design

You're designing a robot hand and need to know which finger tip material grips
best across different object shapes. Run a grid experiment with finger-tip
materials (rubber, silicone, foam) as the material axis and object geometries
(sphere, box, cylinder) as the shape axis. The contact force heatmap tells you
which combination produces the most consistent grip force without damaging the
object. The `mean_lateral_impulse` in `ContactResult` is your grip quality
metric — higher lateral force means the finger resists sliding.

```bash
python main.py grid \
  --shapes sphere box cylinder \
  --materials rubber foam \
  --heights 0.5 \
  --workers 4 \
  --steps 480
```

---

### Warehouse floor material selection

A logistics company is choosing floor coating for a warehouse where goods are
dropped from conveyor belts. Different coatings have different restitution and
friction values. You need to know which floor minimises bounce height
(preventing packages from rolling away) while maximising friction (preventing
sliding after impact). The sweep plot shows the exact restitution threshold
where boxes stop bouncing and settle immediately — that's the spec you hand
to the materials engineer.

```bash
python main.py sweep \
  --param restitution \
  --shape box \
  --n 20 \
  --steps 480 \
  --workers 4
```

---

### Game physics parameter tuning

You're building a physics-based game and need to tune how balls, crates, and
barrels feel when they hit the ground. Too bouncy feels unrealistic, too dead
feels sluggish. Run a random experiment across mass, restitution, and friction
combinations, then look at the force distribution histogram to find the
parameter range that produces natural-feeling impact forces (roughly 5–15 N
for a 1 kg object dropped from 1 m).

```bash
python main.py random \
  --n 200 \
  --workers 8 \
  --steps 360
```

---

### Drone landing pad design

A drone delivery company needs to choose padding material for landing pads.
The drone body is roughly a capsule shape. Too high restitution and the drone
bounces on landing — dangerous. Too low and the impact force damages the
frame. Use the restitution sweep to find the sweet spot. The `max_normal_force`
column is the key metric — it must stay below the drone frame's rated impact
tolerance.

```bash
python main.py sweep \
  --param restitution \
  --shape capsule \
  --n 15 \
  --steps 600 \
  --workers 2
```

---

### Parallel scaling proof for a job interview

You're interviewing for a robotics or simulation engineering role and need to
demonstrate that you can scale PyBullet workloads across cores. Run the
benchmark mode, screenshot the speedup plot, and bring it to the interview.
It demonstrates you understand process-level parallelism, pipe-based IPC,
and the limits of parallel scaling (efficiency drop at high worker counts
due to serialisation overhead). Expected result: ~85% parallel efficiency
at 4 workers.

```bash
python main.py benchmark \
  --worker-counts 1 2 4 8 \
  --trials 30 \
  --steps 300
```

---

### RL environment parameter search

Before training a reinforcement learning agent on a terrain navigation task,
you need to decide the terrain roughness and body dynamics. Too rough and the
agent can never learn. Too smooth and the learned policy won't transfer to the
real world. Use the random experiment to sample across terrain seeds and drop
heights. The `contact_positions` numpy array in each `ContactResult` can be
extracted and plotted as a 2D density map to see terrain hotspots — the
regions your RL agent will spend most time navigating.

```bash
python main.py random \
  --n 100 \
  --workers 8 \
  --steps 480 \
  --seed 0
```

---

### CI regression test for a physics engine upgrade

Your team is upgrading PyBullet to a newer version. You need to verify that
physics behaviour hasn't changed in ways that would break your simulation.
Run the same grid experiment on both versions and compare `mean_normal_force`
values. A difference of more than 5% in any cell signals a physics regression
worth investigating. Deterministic seeds mean identical terrain and body
placement across runs — any difference is purely from the physics engine,
not randomness.

```bash
# run on old version
python main.py grid \
  --shapes sphere box cylinder capsule \
  --materials rubber steel wood ice \
  --heights 1.5 3.0 5.0 \
  --seeds 5 \
  --workers 4 \
  --steps 300 \
  --no-plot > results_old.txt

# upgrade pybullet, run again
pip install --upgrade pybullet
python main.py grid \
  --shapes sphere box cylinder capsule \
  --materials rubber steel wood ice \
  --heights 1.5 3.0 5.0 \
  --seeds 5 \
  --workers 4 \
  --steps 300 \
  --no-plot > results_new.txt

diff results_old.txt results_new.txt
```

---

## Extending the project

**Add shared memory for large payloads**
Replace `contact_positions` in the pipe payload with
`multiprocessing.shared_memory.SharedMemory`. Measure throughput improvement
at 8 workers × 50 bodies.

**Priority dispatch**
Instead of round-robin, track which worker finishes fastest and always send
the next job to the idle worker. Implement with a `multiprocessing.Queue`
of `(worker_idx, result)` tuples.

**Crash recovery**
Kill a worker mid-run with `proc.terminate()` and implement automatic restart
with a fresh BulletClient. The pool should complete the failed job on a
replacement worker.

**Visualise contact positions**
Connect a GUI-mode BulletClient in the parent process and replay
`ContactResult.contact_positions` as debug spheres using
`p.addUserDebugPoints()`.