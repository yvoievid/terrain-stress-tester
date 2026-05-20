import numpy as np
from collections import defaultdict
from typing import Optional
from worker import ContactResult

try:
    import matplotlib.pyplot as plt
    HAS_MATPLOTLIB = True
except ImportError:
    HAS_MATPLOTLIB = False
    print("[analysis] matplotlib not found — plots disabled")


def summarise(results: list[ContactResult]) -> None:
    header = (
        f"{'Worker':>6}  {'Shape':>9}  {'Restitution':>11}  "
        f"{'Contacts':>8}  {'Mean F (N)':>10}  {'Max F (N)':>9}"
    )
    print(header)
    print("-" * len(header))
    for r in results:
        print(
            f"{r.worker_id:>6}  "
            f"{r.config.shape_type:>9}  "
            f"{r.config.restitution:>11.2f}  "
            f"{r.n_contacts:>8}  "
            f"{r.mean_normal_force:>10.3f}  "
            f"{r.max_normal_force:>9.3f}"
        )


def aggregate_by_key(
    results:  list[ContactResult],
    row_key:  str  = "shape_type",
    col_key:  str  = "restitution",
    value_fn       = None,
) -> tuple[list, list, np.ndarray]:
    if value_fn is None:
        value_fn = lambda r: r.mean_normal_force

    cells: dict[tuple, list[float]] = defaultdict(list)
    for r in results:
        row_val = getattr(r.config, row_key)
        col_val = getattr(r.config, col_key)
        cells[(row_val, col_val)].append(value_fn(r))

    row_labels = sorted({k[0] for k in cells})
    col_labels = sorted({k[1] for k in cells})

    matrix = np.zeros((len(row_labels), len(col_labels)), dtype=float)
    for i, row in enumerate(row_labels):
        for j, col in enumerate(col_labels):
            vals = cells.get((row, col), [0.0])
            matrix[i, j] = float(np.mean(vals))

    return row_labels, col_labels, matrix


def contact_heatmap(
    results:   list[ContactResult],
    row_key:   str = "shape_type",
    col_key:   str = "restitution",
    title:     str = "Mean normal contact force (N)",
    save_path: Optional[str] = None,
):
    if not HAS_MATPLOTLIB:
        return None

    row_labels, col_labels, matrix = aggregate_by_key(
        results, row_key, col_key,
        value_fn=lambda r: r.mean_normal_force,
    )

    fig, ax = plt.subplots(
        figsize=(max(6, len(col_labels) * 1.2),
                 max(4, len(row_labels)))
    )
    im = ax.imshow(matrix, aspect="auto", cmap="plasma")
    fig.colorbar(im, ax=ax, label="Mean normal force (N)")

    ax.set_xticks(range(len(col_labels)))
    ax.set_xticklabels(
        [f"{v:.2f}" if isinstance(v, float) else str(v)
         for v in col_labels],
        rotation=45, ha="right",
    )
    ax.set_yticks(range(len(row_labels)))
    ax.set_yticklabels([str(v) for v in row_labels])
    ax.set_xlabel(col_key.replace("_", " ").title())
    ax.set_ylabel(row_key.replace("_", " ").title())
    ax.set_title(title)

    for i in range(len(row_labels)):
        for j in range(len(col_labels)):
            ax.text(
                j, i, f"{matrix[i, j]:.2f}",
                ha="center", va="center", fontsize=8,
                color="white" if matrix[i, j] < matrix.max() * 0.6
                      else "black",
            )

    fig.tight_layout()
    if save_path:
        fig.savefig(save_path, dpi=150)
        print(f"saved heatmap → {save_path}")
    return fig


def force_distribution(
    results:   list[ContactResult],
    bins:      int = 40,
    save_path: Optional[str] = None,
):
    if not HAS_MATPLOTLIB:
        return None

    by_shape: dict[str, list[float]] = defaultdict(list)
    for r in results:
        by_shape[r.config.shape_type].append(r.mean_normal_force)

    fig, ax = plt.subplots(figsize=(8, 4))
    for shape, values in sorted(by_shape.items()):
        ax.hist(values, bins=bins, alpha=0.6, label=shape, density=True)

    ax.set_xlabel("Mean normal force (N)")
    ax.set_ylabel("Density")
    ax.set_title("Contact force distribution by shape type")
    ax.legend()
    fig.tight_layout()

    if save_path:
        fig.savefig(save_path, dpi=150)
        print(f"saved distribution → {save_path}")
    return fig


def speedup_plot(
    benchmark_results: list[dict],
    save_path: Optional[str] = None,
):
    if not HAS_MATPLOTLIB:
        return None

    workers  = [d["n_workers"]    for d in benchmark_results]
    sims_sec = [d["sims_per_sec"] for d in benchmark_results]
    baseline = sims_sec[0]
    speedup  = [s / baseline for s in sims_sec]
    ideal    = [w / workers[0]   for w in workers]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 4))

    ax1.plot(workers, sims_sec, "o-", color="steelblue", linewidth=2)
    ax1.set_xlabel("Number of workers")
    ax1.set_ylabel("Simulations / second")
    ax1.set_title("Throughput vs workers")
    ax1.set_xticks(workers)
    ax1.grid(alpha=0.3)

    ax2.plot(workers, speedup, "o-",
             color="steelblue", linewidth=2, label="Actual")
    ax2.plot(workers, ideal, "--",
             color="gray", linewidth=1.5, label="Ideal (linear)")
    ax2.set_xlabel("Number of workers")
    ax2.set_ylabel("Speedup (×)")
    ax2.set_title("Speedup vs linear ideal")
    ax2.set_xticks(workers)
    ax2.legend()
    ax2.grid(alpha=0.3)

    fig.suptitle("WorkerPool scaling benchmark", fontsize=12)
    fig.tight_layout()

    if save_path:
        fig.savefig(save_path, dpi=150)
        print(f"saved speedup plot → {save_path}")
    return fig