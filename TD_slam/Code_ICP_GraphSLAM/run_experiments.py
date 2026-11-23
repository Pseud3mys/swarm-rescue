"""
Experiment runner for the ICP / GraphSLAM practical work.

Runs icpIncrementalSLAM / icpGraphSLAM with chosen parameters, without
modifying the provided scripts (their global parameters are overridden).

Usage (from this directory):
    python run_experiments.py demo                 # best parameters, 2 algos x 2 datasets, shown in one figure
    python run_experiments.py demo --save          # same, but save ../figures/demo.png instead of showing
    python run_experiments.py one inc u2is STEP=3 DIST_THRESHOLD_ADD=0.3
    python run_experiments.py one graph fr079 MAXSCAN=550 STEP=1 DIST_THRESHOLD_ADD=0.05 DIST_THRESHOLD_MATCH=0.2 --live
    python run_experiments.py sweep                # all runs used in the report, figures saved in ../figures
    python run_experiments.py icptest              # ICP filtering parameters with icpTest.py

Parameters: STEP, DIST_THRESHOLD_ADD, DIST_THRESHOLD_MATCH, MAX_ICP_ERROR,
MAXSCAN (number of scans used, 0 = all), ICP=raw (disable the ICP filtering).
--live uses the original animated display of the scripts (slow).
"""

import os
import sys
import time
import copy
import logging
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FIG_DIR = os.path.join(HERE, "..", "figures")
AXIS = {"u2is": [-5.5, 12.5, -12.5, 6.5], "fr079": [-20, 25, -10, 30]}

# Best parameters found (see report)
BEST = [
    ("inc", "u2is", {"STEP": 3, "DIST_THRESHOLD_ADD": 0.3}),
    ("graph", "u2is", {"STEP": 3, "DIST_THRESHOLD_ADD": 0.15, "DIST_THRESHOLD_MATCH": 0.5}),
    ("inc", "fr079", {"MAXSCAN": 550, "STEP": 1, "DIST_THRESHOLD_ADD": 0.05}),
    ("graph", "fr079", {"MAXSCAN": 550, "STEP": 1, "DIST_THRESHOLD_ADD": 0.05, "DIST_THRESHOLD_MATCH": 0.2}),
]

# Runs used in the report: (figure name, algo, dataset, params)
SWEEP = [
    ("inc_u2is_raw", "inc", "u2is", {"ICP": "raw"}),
    ("inc_u2is_base", "inc", "u2is", {}),
    ("inc_step1", "inc", "u2is", {"STEP": 1}),
    ("inc_step6", "inc", "u2is", {"STEP": 6}),
    ("inc_step10", "inc", "u2is", {"STEP": 10}),
    ("inc_step20", "inc", "u2is", {"STEP": 20}),
    ("inc_add005", "inc", "u2is", {"DIST_THRESHOLD_ADD": 0.05}),
    ("inc_add1", "inc", "u2is", {"DIST_THRESHOLD_ADD": 1.0}),
    ("inc_add2", "inc", "u2is", {"DIST_THRESHOLD_ADD": 2.0}),
    ("inc_add4", "inc", "u2is", {"DIST_THRESHOLD_ADD": 4.0}),
    ("graph_u2is_base", "graph", "u2is", {}),
    ("g_m05", "graph", "u2is", {"DIST_THRESHOLD_MATCH": 0.5}),
    ("g_m1", "graph", "u2is", {"DIST_THRESHOLD_MATCH": 1.0}),
    ("g_m2", "graph", "u2is", {"DIST_THRESHOLD_MATCH": 2.0}),
    ("g_a1_m05", "graph", "u2is", {"DIST_THRESHOLD_ADD": 1.0, "DIST_THRESHOLD_MATCH": 0.5}),
    ("g_a06_m1", "graph", "u2is", {"DIST_THRESHOLD_ADD": 0.6, "DIST_THRESHOLD_MATCH": 1.0}),
    ("g_a015_m05", "graph", "u2is", {"DIST_THRESHOLD_ADD": 0.15, "DIST_THRESHOLD_MATCH": 0.5}),
    ("g_a01_m1", "graph", "u2is", {"DIST_THRESHOLD_ADD": 0.1, "DIST_THRESHOLD_MATCH": 1.0}),
    ("f_inc_base", "inc", "fr079", {"MAXSCAN": 550}),
    ("f_inc_a1", "inc", "fr079", {"MAXSCAN": 550, "DIST_THRESHOLD_ADD": 1.0}),
    ("f_inc_a005", "inc", "fr079", {"MAXSCAN": 550, "DIST_THRESHOLD_ADD": 0.05}),
    ("f_inc_s1", "inc", "fr079", {"MAXSCAN": 550, "STEP": 1}),
    ("f_inc_a005_s2", "inc", "fr079", {"MAXSCAN": 550, "STEP": 2, "DIST_THRESHOLD_ADD": 0.05}),
    ("f_inc_a005_s1", "inc", "fr079", {"MAXSCAN": 550, "STEP": 1, "DIST_THRESHOLD_ADD": 0.05}),
    ("f_g_base", "graph", "fr079", {"MAXSCAN": 550}),
    ("f_g_m1", "graph", "fr079", {"MAXSCAN": 550, "DIST_THRESHOLD_MATCH": 1.0}),
    ("f_g_a05_m1", "graph", "fr079", {"MAXSCAN": 550, "DIST_THRESHOLD_ADD": 0.5, "DIST_THRESHOLD_MATCH": 1.0}),
    ("f_g_s2_a01_m03", "graph", "fr079", {"MAXSCAN": 550, "STEP": 2, "DIST_THRESHOLD_ADD": 0.1, "DIST_THRESHOLD_MATCH": 0.3}),
    ("f_g_s1_a015_m03", "graph", "fr079", {"MAXSCAN": 550, "STEP": 1, "DIST_THRESHOLD_ADD": 0.15, "DIST_THRESHOLD_MATCH": 0.3}),
    ("f_g_s1_a005_m02", "graph", "fr079", {"MAXSCAN": 550, "STEP": 1, "DIST_THRESHOLD_ADD": 0.05, "DIST_THRESHOLD_MATCH": 0.2}),
]


def _setup(algo, dataset, params, live):
    """Import the TD modules and override their parameters."""
    os.chdir(HERE)
    sys.path.insert(0, HERE)
    if not live:
        import matplotlib
        matplotlib.use("Agg")
    import readDatasets as datasets
    import icp
    mod = __import__("icpIncrementalSLAM" if algo == "inc" else "icpGraphSLAM")
    logging.getLogger().setLevel(logging.INFO if live else logging.WARNING)

    icp.FILTER = params.get("ICP", "filt") != "raw"
    for key in ("STEP", "DIST_THRESHOLD_ADD", "DIST_THRESHOLD_MATCH", "MAX_ICP_ERROR"):
        if key in params:
            setattr(mod, key, int(params[key]) if key == "STEP" else float(params[key]))
    mod.AXIS_LIMIT = AXIS[dataset]
    mod.DISPLAY = live

    # Dataset selection (+ MAXSCAN) without editing the scripts
    maxscan = int(params.get("MAXSCAN", 0))
    reader = datasets.read_u2is if dataset == "u2is" else datasets.read_fr079
    holder = {}

    def read(_):
        scans = reader(0)
        if maxscan:
            scans = scans[:maxscan + mod.STEP]
        holder["odom"] = copy.deepcopy(scans)
        return scans
    datasets.read_u2is = datasets.read_fr079 = read
    return mod, icp, holder


def run(algo, dataset, params):
    """Headless run. Returns odometry scans, final map scans, time and ICP calls."""
    mod, icp, holder = _setup(algo, dataset, params, live=False)

    # Capture the scans sent to the display instead of plotting them
    class Ax:
        def __init__(self):
            self.scans = []

        def clear(self):
            self.scans = []
    ax_odom, ax_map = Ax(), Ax()
    mod.initialize_display = lambda scan: (None, ax_odom, ax_map)
    mod.update_display = lambda ax, scan: ax.scans.append(scan)
    mod.plt.savefig = lambda *a, **k: None
    mod.plt.show = lambda *a, **k: None

    n_icp = [0]
    icp_orig = icp.icp

    def icp_count(*a, **k):
        n_icp[0] += 1
        return icp_orig(*a, **k)
    icp.icp = icp_count

    t0 = time.time()
    mod.incremental_SLAM() if algo == "inc" else mod.graph_SLAM()
    elapsed = time.time() - t0

    odom = holder["odom"]
    # incremental: first map scan is drawn by initialize_display, not update_display
    map_scans = ax_map.scans if algo == "graph" else [odom[0]] + ax_map.scans
    return {"algo": algo, "dataset": dataset, "params": params, "step": mod.STEP,
            "odom": odom, "map": map_scans, "time": elapsed, "icp_calls": n_icp[0]}


def run_live(algo, dataset, params):
    """Run with the original animated display of the scripts."""
    mod, _, _ = _setup(algo, dataset, params, live=True)
    mod.incremental_SLAM() if algo == "inc" else mod.graph_SLAM()


def plot_map(ax, res, odom=False):
    rng = np.random.default_rng(0)
    if odom:
        scans = res["odom"][0:len(res["odom"]) - res["step"]:res["step"]]
    else:
        scans = res["map"]
    for s in scans:
        ax.scatter(s["x"], s["y"], color=rng.random(3), s=0.3)
    if not odom:
        poses = np.array([s["pose"][:2] for s in res["map"]])
        ax.plot(poses[:, 0], poses[:, 1], "k.", ms=2)
    ax.axis(AXIS[res["dataset"]])
    ax.set_aspect("equal")


def label(res):
    p = ", ".join(f"{k}={v}" for k, v in res["params"].items())
    name = "Incremental" if res["algo"] == "inc" else "GraphSLAM"
    return f"{name} {res['dataset']}  {p}\n{len(res['map'])} map scans, {res['time']:.0f} s"


def save_run_figure(res, path):
    import matplotlib.pyplot as plt
    fig, (a1, a2) = plt.subplots(1, 2, sharey=True, figsize=(14, 7))
    plot_map(a1, res, odom=True)
    a1.set_title("Raw odometry")
    plot_map(a2, res)
    a2.set_title(label(res), fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=80)
    plt.close(fig)


def _job(args):
    return run(*args)


def _sweep_job(args):
    name, algo, dataset, params = args
    res = run(algo, dataset, params)
    save_run_figure(res, os.path.join(FIG_DIR, name + ".png"))
    return name, algo, dataset, params, len(res["map"]), res["icp_calls"], res["time"]


def parse_params(args):
    return {k: v for k, v in (a.split("=") for a in args if "=" in a)}


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return
    cmd = sys.argv[1]
    os.makedirs(FIG_DIR, exist_ok=True)

    if cmd == "one":
        algo, dataset = sys.argv[2], sys.argv[3]
        params = parse_params(sys.argv[4:])
        if "--live" in sys.argv:
            run_live(algo, dataset, params)
            return
        res = run(algo, dataset, params)
        path = os.path.join(FIG_DIR, f"one_{algo}_{dataset}.png")
        save_run_figure(res, path)
        print(f"{len(res['map'])} map scans, {res['icp_calls']} ICP calls, {res['time']:.1f} s -> {path}")

    elif cmd == "sweep":
        with Pool(6, maxtasksperchild=1) as pool:
            rows = pool.map(_sweep_job, SWEEP, chunksize=1)
        print(f"{'run':18} {'algo':6} {'data':6} {'map':>5} {'ICP':>5} {'time':>7}  params")
        for name, algo, dataset, params, n, n_icp, t in rows:
            print(f"{name:18} {algo:6} {dataset:6} {n:5d} {n_icp:5d} {t:6.1f}s  {params}")

    elif cmd == "demo":
        print("Running the 4 best configurations in parallel (FR079 GraphSLAM takes ~5 min)...")
        with Pool(4, maxtasksperchild=1) as pool:
            results = pool.map(_job, BEST, chunksize=1)
        import matplotlib
        if "--save" in sys.argv:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(2, 2, figsize=(14, 11))
        for ax, res in zip(axes.ravel(), results):
            plot_map(ax, res)
            ax.set_title(label(res), fontsize=9)
        fig.tight_layout()
        if "--save" in sys.argv:
            fig.savefig(os.path.join(FIG_DIR, "demo.png"), dpi=80)
        else:
            plt.show()

    elif cmd == "icptest":
        import matplotlib
        matplotlib.use("Agg")
        os.chdir(HERE)
        sys.path.insert(0, HERE)
        import icp
        import icpTest
        logging.getLogger().setLevel(logging.WARNING)
        icpTest.DISPLAY = False
        icpTest.NUM_TESTS = 30
        icpTest.plt.show = lambda *a, **k: None
        configs = [(False, 0, 1.0)] + [(True, d, 1.0) for d in (0.02, 0.05, 0.1, 0.2)] \
            + [(True, 0.05, r) for r in (0.3, 0.5, 0.7, 0.8, 0.9)]
        print("filter | min_dist | r   | transl. err mean (var) | rot. err mean (var) | time/ICP")
        for f, d, r in configs:
            icp.FILTER, icp.MIN_POINT_DIST, icp.MATCH_RATIO = f, d, r
            np.random.seed(0)
            te, tv, re_, rv, tm = icpTest.main()
            print(f"{str(f):6} | {d:8} | {r:3} | {te:.3f} ({tv:.1e})      | {re_:.4f} ({rv:.1e})   | {tm * 1000:.1f} ms")
    else:
        print(__doc__)


if __name__ == "__main__":
    main()
