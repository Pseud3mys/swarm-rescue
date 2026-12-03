# GraphSLAM with ICP — Report

**Alexandre Hersent** — alexandre.hersent@ensta.fr

> Besides the questions below, additional work was done all along the course, in a project that
> fits this course well: an agent for the **Swarm Rescue** challenge, where a team of drones must
> explore an unknown map and rescue wounded people. The agent was built step by step during the
> course. It uses ideas from the course (laser scan matching, mapping, localization), and many
> other things the challenge needs: multi-agent communication, map sharing, exploration and path
> planning. It is described in section 6.

All runs were done with `run_experiments.py` (code in appendix). It sets the parameters, runs the
scripts without display and saves the final map. Times are approximate:
several runs were done in parallel, and they include about 4 s to load the dataset.

## 0. ICP used

I first filled the two TODOs of `icp.py` (from the ICP practical work):
- **Point filter:** a point is kept only if it is at least 5 cm from the last kept point.
- **Match filter:** at each iteration, only the best 80 % of the matches are kept (r = 0.8).

Results of `icpTest.py` (30 trials):

| Points filter | r | Transl. error (var) | Rot. error (var) | Time/ICP |
|---|---|---|---|---|
| none | 1.0 | 0.183 (1.6e-4) | 0.0132 (3.2e-5) | 10 ms |
| 0.05 m | 1.0 | 0.189 (1.5e-4) | 0.0154 (3.2e-5) | 9 ms |
| 0.20 m | 1.0 | 0.209 (3.7e-4) | 0.0167 (3.6e-5) | 7 ms |
| 0.05 m | 0.3 | 0.279 (2.6e-2) | 0.1076 (5.9e-3) | 16 ms |
| 0.05 m | 0.5 | 0.167 (1.5e-3) | 0.0130 (4.1e-4) | 29 ms |
| 0.05 m | 0.7 | 0.155 (1.3e-5) | 0.0054 (9.3e-6) | 17 ms |
| **0.05 m** | **0.8** | **0.157 (1.8e-5)** | **0.0055 (1.0e-5)** | **19 ms** |

The translation error never goes below about 0.15 m, because the true pose in `icpTest.py` was
estimated by hand.

This filter is important for SLAM. On U2IS, the incremental SLAM diverges with the raw ICP. With the
filtered ICP, the map is clean.

| Raw ICP | Filtered ICP |
|---|---|
| ![](figures/inc_u2is_raw.png) | ![](figures/inc_u2is_base.png) |

---

## 3. Incremental SLAM (U2IS)

### Q1 — Algorithm

The map is a list of key scans. Once a key scan is added, its pose does not change. One scan out of
`STEP` is processed, in four steps:
1. **Start pose.** We take the odometry pose, with all the previous ICP corrections applied.
2. **Reference scan.** We look for the closest key scan in the map. The distance used is the distance
   in position + |Δθ|/15, and it is doubled if |Δθ| > 60°.
3. **ICP.** We align the current scan on this reference. The correction is applied to the current
   scan and to all future scans.
4. **Map update.** The scan is added to the map if it is farther than `DIST_THRESHOLD_ADD` from the
   reference.

**Reference scan:** it is the closest key scan of the map, not the previous scan.

**Difference with ICP localization:** `icpLocalization.py` aligns each scan on the previous one. Each
small error is added to the others, so the pose drifts, even if the robot stays in the same place.

Here the reference comes from the map. The robot does not drift while it stays in a known area. When
it comes back to a known area, it can find its correct position again.

### Q2 — Loop closure

When the robot comes back to an old area, the closest key scan is an old one.
- **The localization is corrected.** The current pose moves to match the start of the loop, and the
  correction is also applied to future scans.
- **The map is not corrected.** The key scans added during the loop keep their error. We can see a
  jump or double walls where the loop closes.

If the drift is too large, the loop is not closed at all: the wrong key scan is chosen, or ICP
converges to a wrong pose.

On U2IS with the filtered ICP, the drift is small, so this is hard to see. With the raw ICP (figure
above), the drift stays in the map.

### Q3 — `STEP` and `DIST_THRESHOLD_ADD`

**`STEP`** sets how many scans are used: one out of `STEP`.
- **Smaller:** more ICP calls, so it is slower. But the robot moves less between two scans, so the
  start pose is better and the scans overlap more.
- **Larger:** faster, but the robot moves more between two scans and they overlap less.
- **Too large:** ICP converges to a wrong pose and the map is distorted.

**`DIST_THRESHOLD_ADD`** is the minimum distance between a new key scan and its reference. It sets how
dense the map is.
- **Smaller:** more key scans and a more detailed map. The reference is always close to the current
  scan. But the map is bigger and the computation is longer. If it is close to 0, every scan is added
  and the method becomes similar to ICP localization.
- **Larger:** few key scans. The reference can be far away, with a different view, so the overlap is
  small.
- **Too large:** ICP diverges and the map is wrong.

| U2IS | Key scans | ICP calls | Time | Map |
|---|---|---|---|---|
| STEP=1, ADD=0.3 | 76 | 843 | 34 s | good |
| **STEP=3, ADD=0.3 (default)** | 69 | 280 | 7 s | good |
| STEP=6 / 10 | 58 / 61 | 139 / 83 | 6 s | good, slightly thicker walls |
| STEP=20 | 35 | 41 | 5 s | thick / doubled walls |
| ADD=0.05 | 241 | 280 | 12 s | good, densest |
| ADD=1.0 | 22 | 280 | 11 s | distorted (bottom part shifted and rotated) |
| ADD=2.0 / 4.0 | 11 / 4 | 280 | 11 s | wrong, ICP diverges |

| STEP=20 | ADD=1.0 | ADD=2.0 |
|---|---|---|
| ![](figures/inc_step20.png) | ![](figures/inc_add1.png) | ![](figures/inc_add2.png) |

**Compromise: STEP = 3 and DIST_THRESHOLD_ADD = 0.3 m.** The map is good and the run is fast. With
ADD = 0.05 m the map is denser, but it needs 241 key scans instead of 69. With ADD = 1.0 m the map is
already distorted.

---

## 4. GraphSLAM (U2IS)

### Q4 — Algorithm

The map is now a graph. Each node is a key scan, and each edge is the relative pose between two key
scans, measured by ICP.
1. **Tracking.** Same as the incremental SLAM: ICP with the closest key scan, and the correction is
   applied to future scans.
2. **New node.** The scan is added if it is farther than `DIST_THRESHOLD_ADD` from the closest key
   scan.
3. **Edges.** The new node is linked to all the key scans closer than `DIST_THRESHOLD_MATCH`, or only
   to the closest one if there is none. ICP is run for each link. The link is kept if the ICP error is
   below `MAX_ICP_ERROR`. The first link is always kept.
4. **Optimization.** Node 0 is fixed. For every other node, each neighbour predicts a pose (its own
   pose + the edge). The new pose of the node is the mean of these predictions. This is repeated until
   the poses move by less than 1e-5, with at most 500 iterations.

This optimization is simple: all the edges have the same weight, and there is no covariance.

**Reference scan:** for tracking, it is the closest key scan. In the map, the pose of a node depends
on all its neighbours, so on several scans.

**Difference with the incremental SLAM:** the poses of the map can change. They are all optimized
again after each new node, so the error is shared over the whole graph. The cost is higher: one more
ICP per edge, and each optimization iteration is in O(N²) for N nodes.

### Q5 — Loop closure

When the robot comes back near the start, the new node is linked to recent nodes and to old nodes.
The optimization then shares the error between all the nodes of the loop.
- **The map is corrected,** including the old key scans. The loop closes without a jump.
- **The localization is corrected:** the current node agrees with the optimized map.

Some things are not corrected:
- **Future scans.** Only the key scans move during the optimization. The next ICP has to correct the
  next scan.
- **Loops with a large drift.** A loop is found only if the old node is closer than
  `DIST_THRESHOLD_MATCH` to the *estimated* pose. If not, there is no edge to close the loop, and the
  result is the same as the incremental SLAM.
- **Wrong edges.** If ICP gives a wrong pose with an error below `MAX_ICP_ERROR`, the edge is kept and
  it bends the whole map (see MATCH = 2.0 below).

### Q6 — `DIST_THRESHOLD_ADD` and `DIST_THRESHOLD_MATCH`

**`DIST_THRESHOLD_ADD`** sets how many nodes there are, as in Q3. A smaller value gives a more detailed
map, but it is much slower: more nodes, more edges and a longer optimization.

**`DIST_THRESHOLD_MATCH`** is the maximum distance to create an edge.
- **Smaller:** fewer edges. If it is too small, each node has only one link to an older node. There is
  nothing to optimize and no loop closure.
- **Larger:** more edges, and loops are found even with some drift. But there are more ICP calls.
- **Too large:** scans that are far apart are linked. They overlap too little, ICP gives wrong edges,
  and the map is broken.

**When `ADD > MATCH`:** a scan is added only if it is farther than `ADD` from its closest key scan. So
there is normally no key scan closer than `MATCH`, and the new node gets only one edge. The graph is
a tree, so the optimization has no error to share, and **we get the same result as the incremental
SLAM**.

I checked this by comparing the key scan poses of the two methods:
- **ADD = 1.0, MATCH = 0.5:** same poses (difference below 0.1 mm).
- **ADD = MATCH = 0.3 (default):** same poses too.
- **ADD = 0.3, MATCH = 0.5:** only 3 more edges are tried, and the poses change by 3 mm at most.

So `MATCH` must be clearly larger than `ADD`.

| U2IS, STEP=3 | Nodes | ICP calls | Time | Map |
|---|---|---|---|---|
| ADD=0.3, MATCH=0.3 (default) | 69 | 348 | 12 s | identical to incremental |
| ADD=0.3, MATCH=0.5 | 69 | 351 | 12 s | almost identical to incremental (3 mm) |
| ADD=1.0, MATCH=0.5 | 22 | 301 | 10 s | identical to incremental ADD=1 (distorted) |
| ADD=0.3, MATCH=1.0 | 69 | 437 | 43 s | good |
| ADD=0.3, MATCH=2.0 | 73 | 679 | 98 s | broken by wrong edges |
| ADD=0.6, MATCH=1.0 | 39 | 329 | 16 s | doubled walls |
| **ADD=0.15, MATCH=0.5** | 115 | 498 | 53 s | good, sharp |
| ADD=0.1, MATCH=1.0 | 186 | 1638 | 240 s | good, sharpest, slow |

| Default (0.3 / 0.3) | MATCH=2.0 | ADD=0.15, MATCH=0.5 |
|---|---|---|
| ![](figures/graph_u2is_base.png) | ![](figures/g_m2.png) | ![](figures/g_a015_m05.png) |

**Compromise: ADD ≈ 0.15 m and MATCH ≈ 0.5 m** (MATCH is about 3 × ADD).

---

## 5. FR079 dataset (MAXSCAN = 550)

The building is one long straight corridor (about 37 m) with a dead end, and offices on both sides. In
the first 550 scans, the robot drives to the end of the corridor, turns around and comes back.

![](figures/fr079_reference.gif)

### Q7 — Why it is harder

The three causes play a role, but the trajectory is the main one.
- **Laser sensor:** it sees 180° with 360 beams, against about 230° and 540 beams on U2IS. Two scans
  taken in opposite directions have almost no points in common.
- **Environment:** the corridor is long, with flat parallel walls. ICP cannot measure well the motion
  along the corridor. The building is also bigger.
- **Trajectory:** the robot makes a U-turn on the spot at the end of the corridor, and the odometry
  has a large error in rotation.

**What happens during the U-turn:**
1. The robot turns but its position does not change. `DIST_THRESHOLD_ADD` only looks at the position,
   so no key scan is added.
2. The reference is still the key scan taken before the turn. As the robot turns, the two scans overlap
   less and less.
3. ICP converges to a wrong pose, and the whole way back is drawn with a wrong angle.

With the default parameters, both methods fail at the U-turn. They draw a false corridor that goes
down at the end. GraphSLAM does not help, because the error comes from tracking: once the key scan is
at the wrong place, its edges are wrong too.

| Incremental, default | GraphSLAM, MATCH=1.0 | Incremental, STEP=1 |
|---|---|---|
| ![](figures/f_inc_base.png) | ![](figures/f_g_m1.png) | ![](figures/f_inc_s1.png) |

| FR079, 550 scans | Map scans | Time | U-turn OK? |
|---|---|---|---|
| inc STEP=3, ADD=0.3 (default) | 159 | 7 s | no |
| inc STEP=3, ADD=1.0 | 44 | 6 s | no |
| inc STEP=3, ADD=0.05 | 172 | 5 s | no |
| inc STEP=1, ADD=0.3 | 162 | 15 s | no |
| inc STEP=2, ADD=0.05 | 248 | 5 s | partly |
| **inc STEP=1, ADD=0.05** | 488 | 16 s | **yes** |
| graph STEP=3, ADD=0.3, MATCH=0.3 / 1.0 | 159 | 14 / 120 s | no |
| graph STEP=3, ADD=0.5, MATCH=1.0 | 83 | 7 s | no |
| graph STEP=2, ADD=0.1, MATCH=0.3 | 244 | 13 s | no |
| graph STEP=1, ADD=0.15, MATCH=0.3 | 243 | 16 s | no |
| **graph STEP=1, ADD=0.05, MATCH=0.2** | 488 | 290 s | **yes** |

Two settings are needed together:
- **STEP = 1:** the rotation between two scans stays small, so ICP converges to the right pose.
- **ADD ≈ 0.05 m:** the small motions during the U-turn are enough to add key scans. Each new scan
  then finds a reference that looks in almost the same direction.

| Incremental STEP=1, ADD=0.05 | GraphSLAM STEP=1, ADD=0.05, MATCH=0.2 |
|---|---|
| ![](figures/f_inc_a005_s1.png) | ![](figures/f_g_s1_a005_m02.png) |

The way back is now on top of the way out, and the map looks like the reference map.

**Best parameters for FR079: STEP = 1, DIST_THRESHOLD_ADD = 0.05 m, and DIST_THRESHOLD_MATCH ≈ 0.2 m
for GraphSLAM.** GraphSLAM becomes slow with about 500 nodes (290 s, against 16 s for the incremental
SLAM).

A better solution would be to change the code, and also add a key scan when the robot has turned a lot
(for example |Δθ| > 20°).

---

## 6. Additional work — a Swarm Rescue agent

In the Swarm Rescue challenge, ten drones explore an unknown building, find wounded people, carry them
to a rescue center and come back before the time limit. Each drone runs its own copy of the agent,
with no central computer, and its sensors are poor: a lidar with one ray every 2°, an odometer whose
heading drifts by about 1° per step, a GPS and a compass with slowly varying biases, and a radio with
a short range. Some zones cut the GPS, others cut the radio, and some destroy the drones.

I built this agent step by step during the course. Each chapter gave an idea to try on the drones,
and each change was measured in the simulator and kept only if it helped. The Kalman filter became
the pose filter of each drone, ICP became a scan-to-map matching, and EKF-SLAM gave the idea of using
wall corners as landmarks. GraphSLAM is not used yet, and the particle filter was not needed: the
start pose is known from the GPS, and ten drones × N particles would not fit the time budget.

### 6.1 Localization and mapping

Each drone runs an EKF on its pose, its last displacement and the biases of its GPS and compass. At
first the GPS and the compass were treated as plain noise, but measuring them showed a bias that
changes slowly over about 50 steps. These biases were added to the state as AR(1) processes, as in
the Kalman practical work, and the filter got much better at following them.

The ICP of this practical work did not suit the drones. With one ray every 2°, two neighbouring points
are 7 px apart at 200 px, more than the lidar noise, so nearest-neighbour matches are often wrong and
they bias the heading. The scan is instead matched against the map, with Gauss-Newton on (x, y, θ),
in the style of Hector SLAM. As in Q1, the reference is the map and not the previous scan, so the
pose does not drift in a known area. Matching on the raw wall cells left 8-12 px of play inside walls
drawn by several drones, so the map is smoothed first. Two ideas come straight from this practical
work: only the best 80 % of the matches are kept, and the curvature of the cost gives a covariance,
so that along a corridor the filter hardly moves in the direction the match cannot see.

Which map to match against turned out to matter. Matching a drone on its own recent scans mostly
confirms itself, the same drift as the incremental SLAM, and in tests it made the pose slide. The full
pose is now matched only against the walls seen by the other drones, which is independent
information. Wall corners follow the same idea. They are landmarks as in EKF-SLAM, but they stay
outside the filter state: with hundreds of them the cost would be too high, and a per-drone state
could not be merged between drones. They are shared instead, and a drone corrects itself on the
swarm's estimate minus its own part.

The map is a log-odds grid with one layer per drone. The layers of two drones are independent
evidence, so the shared map is simply their sum, the information form of the Kalman filter. The hard
part was not to erase walls with a slightly wrong heading (at 250 px, 5° is already 22 px), which
took several rules added one after the other. As with the key scans of this practical work, a scan is
now only added when the drone has moved or turned, which saves 40 % of the work. As in Q2, a
re-localization corrects the pose but not the walls drawn during the drift. A pose graph, as in
GraphSLAM, would be the next step.

![](figures/swarm/ekf_nogps.png)

*One drone during a 1000-step run (gray: no GPS; orange: carrying a wounded person). The error mostly
stays under the announced 3σ. Without GPS, σ grows with the drift and drops when the GPS comes back.
The weak case is "no GPS and carrying" (steps 490-670), where the heading comes only from the
odometer.*

The filter also has to say how sure it is, because the other drones use its σ to weigh what it
shares. The first versions were clearly over-confident without GPS: the error reached 14 px while the
announced 3σ stayed near 6 px. The filter alone was fine; the problem was that every re-localization
was counted as new information, while they partly repeat each other. Using them less often and
putting a floor on their noise fixed most of it. In the run above, the error goes over 3σ 1.6 % of the
time with GPS and 6 % without, but still 20 % without GPS while carrying.

### 6.2 Working as a team

There is no leader: each drone decides alone, from what the others have told it. Two drones share
data only when they are in radio range, so information hops from drone to drone by gossip, each one
sending only what the other is missing. A drone sends its own map layer and observations, never its
fused result. Since the fusion is a sum, passing sums around a loop of drones would count the same
information twice.

How to share the work changed the most. At first each drone picked its closest frontier or wounded
person, and drones often ended up in the same place. Then each radio network computed a full team
plan, with explorers, radio relays and an assignment of wounded people by the Hungarian method. Every
drone ran the same algorithm on the same data, so they agreed without talking, but it was costly and
drones hesitated when radio delays made them see slightly different plans. The current version cuts
the work into tasks (explore this zone, pick up this person, check on a drone that went silent). Each
drone holds at most one, announces it with its path cost as a bid, and the lowest bid wins
everywhere. A drone must beat the holder by a margin to take a task, and a stuck drone gives its task
away. This is close to the CBBA auction algorithms; it is simpler than the team plan and rescued every
wounded person sooner on a large map.

The special zones came last. Drones share where they lose and recover the radio, so the others know
where a no-com zone is. A kill zone gives no warning, so a neighbour that suddenly goes silent becomes
a suspect, one drone goes to look from outside, and a wreck confirms the zone, which planning then
avoids.

![](figures/swarm/debug_t650.png)

*Debug window at step 652. Top: the map shared by all drones, with rooms, doors, radio links and
routes; each ring is a drone, colored by its current job. Bottom: the map of each drone.*

On a medium map with the no-GPS zone, the ten drones explore the whole map in 1000 steps, with a
median pose error of about 3.5 px with GPS and 6 px without, for about 18 ms per drone and per step.
The main limits are the map that is not corrected after a re-localization, the filter still a bit
over-confident when carrying without GPS, a radio network that often splits into small groups during
exploration, and kill zones that are only known after a first drone has died in them.

---

## Appendix — Code

### `icp.py` (TODOs)

```python
# Point / matching filtering parameters (TODO of the ICP practical work)
FILTER = True            # set to False to get the raw, unfiltered ICP
MIN_POINT_DIST = 0.05    # [m] minimum distance between two consecutive scan points kept
MATCH_RATIO = 0.8        # ratio r of the best matchings kept at each iteration
```

```python
    # Keep a point only if it is at least MIN_POINT_DIST from the last kept
    # point (points are ordered by angle, so neighbours are consecutive)
    if FILTER and scan_points.shape[1] > 0:
        keep = [0]
        for k in range(1, scan_points.shape[1]):
            if np.linalg.norm(scan_points[:, k] - scan_points[:, keep[-1]]) > MIN_POINT_DIST:
                keep.append(k)
        filtered_scan_points = scan_points[:, keep]
    else:
        filtered_scan_points = scan_points
```

```python
        # Keep only a ratio MATCH_RATIO (r < 1) of the best matchings, i.e. the
        # pairs with the smallest distances
        if FILTER:
            n_keep = max(3, int(MATCH_RATIO * len(distance)))
            keep = np.argsort(distance)[:n_keep]
            matched_scan_points = filtered_scan_points[:, keep]
            index = index[keep]
        else:
            matched_scan_points = filtered_scan_points
            index = index
```

### `run_experiments.py`

Runs the provided scripts with overridden parameters, without editing them (usage in the docstring).

```python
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
```

## Final maps with the chosen parameters

![](figures/demo.png)
