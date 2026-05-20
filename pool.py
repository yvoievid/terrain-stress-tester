import multiprocessing as mp
import time
from worker import worker_fn, ContactResult, DropConfig


class WorkerPool:

    def __init__(self, n_workers: int = 4):
        self._n_workers = n_workers
        self._workers: list[mp.Process] = []
        self._pipes: list[mp.connection.Connection] = []
        self._started = False
        
    def start(self) -> "WorkerPool":
        if self._started:
            raise RuntimeError("already started")

        ctx = mp.get_context("spawn")

        for worker_id in range(self._n_workers):
            parent_conn, child_conn = ctx.Pipe(duplex=True)

            proc = ctx.Process(
                target=worker_fn,
                args=(worker_id, child_conn),
                daemon=True,
                name=f"BulletWorker-{worker_id}",
            )
            proc.start()
            child_conn.close()   # parent doesn't need child's end

            self._workers.append(proc)
            self._pipes.append(parent_conn)

        # health check — confirm every worker is alive
        for pipe in self._pipes:
            pipe.send(("PING", None))
        for i, pipe in enumerate(self._pipes):
            if not pipe.poll(timeout=10.0):
                raise RuntimeError(f"worker {i} didn't respond to PING")
            resp = pipe.recv()
            if resp != "PONG":
                raise RuntimeError(f"worker {i} bad PING response: {resp}")

        self._started = True
        return self
    
    def map(self, configs: list, n_steps: int = 300,
            verbose: bool = True) -> list:

        if not self._started:
            raise RuntimeError("call start() first")

        n_jobs = len(configs)
        results = [None] * n_jobs
        t_start = time.perf_counter()

        # ── Phase 1: fan out ALL jobs before reading ANY results ───────────
        # If you interleave send + recv in one loop you serialize the work —
        # worker 0 finishes before worker 1 even starts.
        # Worse: if a worker fills its pipe buffer while you're blocked
        # reading another worker, you deadlock.
        worker_queues = [[] for _ in range(self._n_workers)]

        for job_idx, cfg in enumerate(configs):
            worker_idx = job_idx % self._n_workers
            self._pipes[worker_idx].send((
                "STEP",
                {"config": cfg, "n_steps": n_steps}
            ))
            worker_queues[worker_idx].append(job_idx)

        if verbose:
            print(f"dispatched {n_jobs} jobs across {self._n_workers} workers")

        # ── Phase 2: collect results in dispatch order ─────────────────────
        # For each worker, read results in the same order we sent jobs.
        # This preserves output ordering without needing a job-id header.
        collected = 0
        for worker_idx, job_indices in enumerate(worker_queues):
            for job_idx in job_indices:

                if not self._pipes[worker_idx].poll(timeout=60.0):
                    raise TimeoutError(
                        f"worker {worker_idx} didn't respond in 60s"
                    )

                result = self._pipes[worker_idx].recv()

                if isinstance(result, Exception):
                    raise RuntimeError(
                        f"worker {worker_idx} raised: {result}"
                    )

                result.worker_id = worker_idx   # fill in now that we know
                results[job_idx] = result
                collected += 1

                if verbose:
                    elapsed = time.perf_counter() - t_start
                    print(
                        f"  [{collected}/{n_jobs}] job {job_idx} done"
                        f" — {result.n_contacts} contacts"
                        f" (worker {worker_idx}, {elapsed:.1f}s)"
                    )

        elapsed = time.perf_counter() - t_start
        if verbose:
            print(f"all {n_jobs} jobs done in {elapsed:.2f}s"
                  f" ({n_jobs/elapsed:.1f} sims/sec)")

        return results
    
    def shutdown(self, timeout: float = 5.0) -> None:
        if not self._started:
            return
        for pipe in self._pipes:
            try:
                pipe.send(("CLOSE", None))
                pipe.recv()
            except Exception:
                pass
        for proc in self._workers:
            proc.join(timeout=timeout)
            if proc.is_alive():
                proc.terminate()
        self._started = False
        
    def __enter__(self) -> "WorkerPool":
        return self.start()

    def __exit__(self, *_) -> None:
        self.shutdown()

    def benchmark(self, config: DropConfig,
                  n_steps: int = 300,
                  n_trials: int = 20) -> dict:
        configs = [config] * n_trials
        t0 = time.perf_counter()
        results = self.map(configs, n_steps=n_steps, verbose=False)
        elapsed = time.perf_counter() - t0
        return {
            "n_workers":   self._n_workers,
            "n_trials":    n_trials,
            "total_time":  elapsed,
            "sims_per_sec": n_trials / elapsed,
            "mean_contacts": sum(r.n_contacts for r in results) / len(results),
        }