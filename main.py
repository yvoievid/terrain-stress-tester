# import pybullet as p
# import pybullet_data

# p.connect(p.DIRECT) 
# p.setAdditionalSearchPath(pybullet_data.getDataPath())
# p.setGravity(0, 0, -9.8)
# plane = p.loadURDF("plane.urdf")
# print("Plane loaded, ID:", plane)
# p.disconnect()
# print("PyBullet working correctly!")


# from pybullet_utils import bullet_client as bc 
# import pybullet
# import pybullet_data

# p0 = bc.BulletClient(connection_mode=pybullet.DIRECT)
# p0.setAdditionalSearchPath(pybullet_data.getDataPath())

# p1 = bc.BulletClient(connection_mode=pybullet.DIRECT)
# p1.setAdditionalSearchPath(pybullet_data.getDataPath())


# p0.loadURDF("r2d2.urdf")
# p1.loadURDF("r2d2.urdf")
# print(p0._client)
# print(p1._client)
# print("p0.getNumBodies()=", p0.getNumBodies())
# print("p1.getNumBodies()=", p1.getNumBodies())

import argparse
import os

from analysis import (contact_heatmap, force_distribution,
                      speedup_plot, summarise)
from pool import WorkerPool
from terrain import (MATERIALS, SHAPES, grid_experiment, make_config,
                     random_experiment, sweep_restitution, sweep_friction)


OUTPUT_DIR = "output"


def _ensure_output_dir():
    os.makedirs(OUTPUT_DIR, exist_ok=True)


def cmd_grid(args):
    print(f"\n=== Grid experiment ===")
    print(f"  shapes:    {args.shapes}")
    print(f"  materials: {args.materials}")
    print(f"  heights:   {args.heights}")
    print(f"  workers:   {args.workers}")

    configs = grid_experiment(
        shapes         = args.shapes,
        materials      = args.materials,
        drop_heights   = args.heights,
        n_bodies       = args.bodies,
        seeds_per_cell = args.seeds,
    )
    print(f"\ngenerated {len(configs)} configs")

    with WorkerPool(n_workers=args.workers) as pool:
        results = pool.map(configs, n_steps=args.steps)

    summarise(results)

    if not args.no_plot:
        _ensure_output_dir()
        contact_heatmap(results,
            save_path=os.path.join(OUTPUT_DIR, "grid_heatmap.png"))
        force_distribution(results,
            save_path=os.path.join(OUTPUT_DIR, "grid_distribution.png"))
        try:
            import matplotlib.pyplot as plt; plt.show()
        except Exception:
            pass


def cmd_random(args):
    print(f"\n=== Random experiment ===")
    print(f"  n_configs: {args.n}  workers: {args.workers}")

    configs = random_experiment(n_configs=args.n, rng_seed=args.seed)

    with WorkerPool(n_workers=args.workers) as pool:
        results = pool.map(configs, n_steps=args.steps)

    summarise(results[:20])

    if not args.no_plot:
        _ensure_output_dir()
        contact_heatmap(results,
            title="Random experiment — mean normal force (N)",
            save_path=os.path.join(OUTPUT_DIR, "random_heatmap.png"))
        try:
            import matplotlib.pyplot as plt; plt.show()
        except Exception:
            pass


def cmd_sweep(args):
    print(f"\n=== Sweep: {args.param} — {args.shape} ===")

    configs = (sweep_restitution if args.param == "restitution"
               else sweep_friction)(
        shape    = args.shape,
        n_points = args.n,
        n_bodies = args.bodies,
    )

    with WorkerPool(n_workers=args.workers) as pool:
        results = pool.map(configs, n_steps=args.steps)

    print(f"\n{'Value':>8}  {'Contacts':>8}  {'Mean F':>8}  {'Max F':>8}")
    for r in results:
        val = (r.config.restitution if args.param == "restitution"
               else r.config.lateral_friction)
        print(f"{val:>8.3f}  {r.n_contacts:>8}  "
              f"{r.mean_normal_force:>8.3f}  {r.max_normal_force:>8.3f}")

    if not args.no_plot:
        _ensure_output_dir()
        try:
            import matplotlib.pyplot as plt
            xvals = [r.config.restitution if args.param == "restitution"
                     else r.config.lateral_friction for r in results]
            fig, ax = plt.subplots(figsize=(7, 4))
            ax.plot(xvals, [r.mean_normal_force for r in results],
                    "o-", label="Mean force (N)")
            ax.plot(xvals, [r.max_normal_force  for r in results],
                    "s--", label="Max force (N)", alpha=0.7)
            ax.set_xlabel(args.param.replace("_", " ").title())
            ax.set_ylabel("Normal contact force (N)")
            ax.set_title(f"{args.param} sweep — {args.shape}")
            ax.legend(); ax.grid(alpha=0.3)
            fig.tight_layout()
            path = os.path.join(OUTPUT_DIR, f"sweep_{args.param}.png")
            fig.savefig(path, dpi=150)
            plt.show()
        except Exception as e:
            print(f"plot failed: {e}")


def cmd_benchmark(args):
    print(f"\n=== Scaling benchmark — workers: {args.worker_counts} ===")

    cfg = make_config(shape_type="sphere", material="rubber",
                      drop_height=3.0, n_bodies=5, seed=0)
    data = []
    for n in args.worker_counts:              # ← changed
        print(f"\n  {args.trials} trials × {n} worker(s)...")
        with WorkerPool(n_workers=n) as pool:
            d = pool.benchmark(cfg, n_steps=args.steps, n_trials=args.trials)
        data.append(d)
        print(f"  → {d['sims_per_sec']:.2f} sims/sec")

    print(f"\n{'Workers':>8}  {'Sims/sec':>10}  {'Speedup':>8}  {'Efficiency':>10}")
    baseline = data[0]["sims_per_sec"]
    for d in data:
        sp  = d["sims_per_sec"] / baseline
        eff = sp / d["n_workers"] * 100
        print(f"{d['n_workers']:>8}  {d['sims_per_sec']:>10.2f}  "
              f"{sp:>8.2f}x  {eff:>9.1f}%")

    if not args.no_plot:
        _ensure_output_dir()
        speedup_plot(data,
            save_path=os.path.join(OUTPUT_DIR, "benchmark_speedup.png"))
        try:
            import matplotlib.pyplot as plt; plt.show()
        except Exception:
            pass


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="terrain_stress_tester",
        description="Parallel PyBullet terrain stress-tester",
    )
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--workers", type=int, default=4)
    common.add_argument("--steps",   type=int, default=300)
    common.add_argument("--bodies",  type=int, default=5)
    common.add_argument("--no-plot", action="store_true")

    sub = parser.add_subparsers(dest="mode", required=True)

    p = sub.add_parser("grid", parents=[common])
    p.add_argument("--shapes",    nargs="+", default=["sphere", "box"],
                   choices=SHAPES)
    p.add_argument("--materials", nargs="+", default=["rubber", "steel"],
                   choices=list(MATERIALS.keys()))
    p.add_argument("--heights",   nargs="+", type=float, default=[2.0, 4.0])
    p.add_argument("--seeds",     type=int,  default=2)

    p = sub.add_parser("random", parents=[common])
    p.add_argument("--n",    type=int, default=32)
    p.add_argument("--seed", type=int, default=42)

    p = sub.add_parser("sweep", parents=[common])
    p.add_argument("--param", default="restitution",
                   choices=["restitution", "friction"])
    p.add_argument("--shape", default="sphere", choices=SHAPES)
    p.add_argument("--n",     type=int, default=10)

    p = sub.add_parser("benchmark", parents=[common])
    p.add_argument("--worker-counts", nargs="+", type=int,   # ← renamed
                   default=[1, 2, 4], dest="worker_counts")
    p.add_argument("--trials", type=int, default=20)

    return parser


def main():
    parser = build_parser()
    args   = parser.parse_args()
    dispatch = {
        "grid":      cmd_grid,
        "random":    cmd_random,
        "sweep":     cmd_sweep,
        "benchmark": cmd_benchmark,
    }
    dispatch[args.mode](args)


if __name__ == "__main__":
    main()