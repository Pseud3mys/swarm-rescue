# GraphSLAM with ICP — Report

> Besides the questions below, additional work was done all along the course, in a project that
> fits this course well: an agent for the **Swarm Rescue** challenge, where a team of drones must
> explore an unknown map and rescue wounded people. The agent was built step by step during the
> course. It uses ideas from the course (laser scan matching, mapping, localization), and many
> other things the challenge needs: multi-agent communication, map sharing, exploration and path
> planning. It is described in section 6.

All runs were done with `run_experiments.py` (code in appendix). It sets the script parameters, runs
without display and saves the final map. Maps were checked visually. Times are approximate
(several runs in parallel, including ~4 s of dataset loading).

## 0. ICP used

The two TODOs of `icp.py` (from the ICP practical work) were filled first:
- point filtering: a point is kept only if it is at least 5 cm from the last kept point;
- match filtering: only the ratio r = 0.8 of the best matchings is kept at each iteration.

`icpTest.py` results (30 trials):

| Points filter | r | Transl. error (var) | Rot. error (var) | Time/ICP |
|---|---|---|---|---|
| none | 1.0 | 0.183 (1.6e-4) | 0.0132 (3.2e-5) | 10 ms |
| 0.05 m | 1.0 | 0.189 (1.5e-4) | 0.0154 (3.2e-5) | 9 ms |
| 0.20 m | 1.0 | 0.209 (3.7e-4) | 0.0167 (3.6e-5) | 7 ms |
| 0.05 m | 0.3 | 0.279 (2.6e-2) | 0.1076 (5.9e-3) | 16 ms |
| 0.05 m | 0.5 | 0.167 (1.5e-3) | 0.0130 (4.1e-4) | 29 ms |
| 0.05 m | 0.7 | 0.155 (1.3e-5) | 0.0054 (9.3e-6) | 17 ms |
| **0.05 m** | **0.8** | **0.157 (1.8e-5)** | **0.0055 (1.0e-5)** | **19 ms** |

(The ~0.15 m translation floor comes from the hand-estimated true pose in `icpTest.py`.)

This matters a lot for SLAM. With the raw ICP the incremental SLAM diverges on U2IS. With the
filtered ICP the map is clean.

| Raw ICP | Filtered ICP |
|---|---|
| ![](figures/inc_u2is_raw.png) | ![](figures/inc_u2is_base.png) |

---

## 3. Incremental SLAM (U2IS)

### Q1 — Algorithm

The map is a set of key scans whose poses are fixed once added. For every `STEP`-th scan:
1. The initial pose is the odometry pose, already corrected by all previous ICP corrections
   (each correction is applied to all future scans).
2. Find the closest key scan in the map (distance + |Δθ|/15, doubled if |Δθ| > 60°).
3. Run ICP between this key scan (reference) and the current scan. Apply the correction to the
   current scan and all future scans.
4. Add the scan to the map if it is farther than `DIST_THRESHOLD_ADD` from the reference.

**Reference scan:** the closest key scan of the map, not the previous scan.

**Difference with ICP localization:** `icpLocalization.py` matches each scan with the previous
one. This is laser odometry: errors add up without bound, even when the robot stays in the same
place. Here the reference comes from the map, so the robot does not drift while it stays in a
known area, and it relocalizes when it comes back to a known area.

### Q2 — Loop closure

When the robot comes back to an old area, the closest key scan is an old one:
- **Localization is corrected:** the current pose jumps to a pose consistent with the start of
  the loop, and the correction is propagated to future scans.
- **The map is not corrected:** key scans added during the loop keep their accumulated error.
  This gives a discontinuity or doubled walls where the loop closes.
- If the drift is too large, the wrong key scan is chosen or ICP falls into a local minimum, and
  the loop is not closed at all.

On U2IS with the filtered ICP, the drift during the loop is small, so the effect is barely
visible. With the raw ICP (figure above), the drift stays frozen in the map.

### Q3 — `STEP` and `DIST_THRESHOLD_ADD`

- **`STEP`:** only one scan out of `STEP` is processed.
  - Smaller: more ICP calls, so slower, but a smaller motion between processed scans. The
    odometry prediction is better and the overlap is larger.
  - Larger: faster, but the motion between processed scans is larger and the overlap smaller.
  - Too large: ICP no longer converges to the right solution and the map gets distorted.
- **`DIST_THRESHOLD_ADD`:** minimum distance between key scans, i.e. map density.
  - Smaller: more key scans, a denser and sharper map, and a reference always close to the
    current scan. The cost is a bigger map and more computation. At the limit every scan is
    added and the method gets close to laser odometry.
  - Larger: few key scans, a sparse map, and a reference that can be far away with a different
    viewpoint, so the overlap is low.
  - Too large: ICP diverges and the map is destroyed.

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

**Compromise: STEP = 3, DIST_THRESHOLD_ADD = 0.1–0.3 m.**

---

## 4. GraphSLAM (U2IS)

### Q4 — Algorithm

1. **Tracking:** same as the incremental SLAM. ICP with the closest key scan, and the correction
   is propagated to future scans.
2. **New node:** if the scan is farther than `DIST_THRESHOLD_ADD` from the closest key scan, it
   is added to the map.
3. **Edges:** the new node is linked to all key scans closer than `DIST_THRESHOLD_MATCH` (or to
   the closest one if there is none). For each link, ICP gives the relative pose (d, φ, Δθ), stored
   in both directions. A link is kept only if the ICP error is below `MAX_ICP_ERROR`; the first
   link is always kept.
4. **Optimization:** node 0 is fixed. Each other node gets the pose predicted by each of its
   neighbours (neighbour pose + edge), and its new pose is the mean of these predictions
   (circular mean for the angle). This is repeated until the update is below 1e-5, with at most
   500 iterations. It is a simple relaxation of the pose graph, with equal weights and no
   covariances.

**Reference scan:** for tracking, the closest key scan. In the map, a node's pose depends on
several reference scans (all its neighbours).

**Difference with the incremental SLAM:** map poses are no longer fixed. Each node is constrained
by several neighbours, and all poses are re-optimized after each new node, so inconsistencies are
spread over the whole graph. The cost is higher: one ICP per edge, and an optimization in
O(iterations × N²).

### Q5 — Loop closure

When coming back near the start, the new node is linked to recent nodes and to old nodes. The
optimization spreads the inconsistency over all nodes of the loop:
- **The map is corrected,** including past key scans: the loop closes without a jump.
- **Localization is corrected:** the current node is consistent with the optimized map.

What is not corrected:
- Only key scans are moved. Future poses (`scan_list[j]`) are not updated after optimization;
  the next ICP catches up.
- A loop is detected only if the old node is within `DIST_THRESHOLD_MATCH` of the *estimated*
  pose. With a larger drift there is no closing edge, and the result is the same as the
  incremental SLAM.
- There is no outlier rejection. A wrong edge (an ICP local minimum with an error below
  `MAX_ICP_ERROR`) bends the whole map (see MATCH = 2 below).

### Q6 — `DIST_THRESHOLD_ADD` and `DIST_THRESHOLD_MATCH`

- **`DIST_THRESHOLD_ADD`:** node density, with the same effects as in Q3. Smaller gives a
  sharper map but a much higher cost (more nodes, more edges, quadratic optimization).
- **`DIST_THRESHOLD_MATCH`:** radius for creating edges.
  - Small: one edge per node, so the graph is a chain. Nothing to optimize and no loop closure.
  - Large: more edges, loops detected even with drift. But there are more ICP calls, and links
    between far scans with little overlap give wrong edges that break the map.
- **`ADD > MATCH`** (and even `ADD ≈ MATCH`): a new node is by construction farther than `ADD`
  from every node, so no node is inside `MATCH`. It is linked only to the closest one, the graph
  is a tree, and the optimization changes nothing. **The result is exactly the incremental
  SLAM.** This is what happens with the default values (0.3 / 0.3): the map is identical to the
  incremental one. `MATCH` must be clearly larger than `ADD`.

| U2IS, STEP=3 | Nodes | ICP calls | Time | Map |
|---|---|---|---|---|
| ADD=0.3, MATCH=0.3 (default) | 69 | 348 | 12 s | identical to incremental |
| ADD=0.3, MATCH=0.5 | 69 | 351 | 12 s | identical to incremental |
| ADD=1.0, MATCH=0.5 | 22 | 301 | 10 s | identical to incremental ADD=1 (distorted) |
| ADD=0.3, MATCH=1.0 | 69 | 437 | 43 s | good |
| ADD=0.3, MATCH=2.0 | 73 | 679 | 98 s | broken by wrong edges |
| ADD=0.6, MATCH=1.0 | 39 | 329 | 16 s | doubled walls |
| **ADD=0.15, MATCH=0.5** | 115 | 498 | 53 s | good, sharp |
| ADD=0.1, MATCH=1.0 | 186 | 1638 | 240 s | good, sharpest, slow |

| Default (0.3 / 0.3) | MATCH=2.0 | ADD=0.15, MATCH=0.5 |
|---|---|---|
| ![](figures/graph_u2is_base.png) | ![](figures/g_m2.png) | ![](figures/g_a015_m05.png) |

**Compromise: ADD ≈ 0.15 m, MATCH ≈ 0.5 m** (MATCH ≈ 3 × ADD).

---

## 5. FR079 dataset (MAXSCAN = 550)

The reference map of the building is one long straight dead-end corridor (~37 m), with offices on
both sides. In the first 550 scans the robot drives to the end of the corridor, turns around and
comes back.

![](figures/fr079_reference.gif)

### Q7 — Why it is harder

- **Sensor:** the laser covers 180° with 360 beams, against ~230° and 540 beams on U2IS. Two
  scans looking in opposite directions share almost no points.
- **Environment:** a long corridor with smooth parallel walls. ICP is poorly constrained along
  the corridor axis, and there are few distinctive features. The building is also bigger.
- **Trajectory:** this is the main problem. There is a U-turn in place at the end of the
  corridor, and the odometry has a large rotation drift.
  - During a rotation in place the position does not change, so `DIST_THRESHOLD_ADD` (a
    position-only test) adds no key scan.
  - The robot keeps matching the key scan taken before the turn. As it turns, the overlap drops to
    zero (180° field of view), ICP converges to a wrong pose, and the whole way back is mapped
    at an angle.

With the default parameters, both methods fail at the U-turn and create a fake corridor going
down at the end. GraphSLAM does not help here, because the error comes from tracking: once the
key scan is misplaced, the ICP edges are wrong too.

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

Both settings are needed together:
- **STEP = 1** keeps the rotation between processed scans small, so ICP stays in its convergence
  basin.
- **ADD ≈ 0.05 m** makes the small motions during the U-turn add intermediate key scans with
  intermediate headings, so each new scan finds a reference looking in the same direction.

| Incremental STEP=1, ADD=0.05 | GraphSLAM STEP=1, ADD=0.05, MATCH=0.2 |
|---|---|
| ![](figures/f_inc_a005_s1.png) | ![](figures/f_g_s1_a005_m02.png) |

The way back now overlaps the way out and the map matches the reference map.

**Best parameters for FR079: STEP = 1, DIST_THRESHOLD_ADD = 0.05 m, and DIST_THRESHOLD_MATCH ≈
0.2 m for GraphSLAM.** GraphSLAM becomes slow with ~500 nodes. A better fix, beyond tuning, would
be to also add a key scan when the heading changes a lot (e.g. |Δθ| > 20°).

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

Runs the provided scripts with overridden parameters, without editing them: dataset choice,
`MAXSCAN`, `STEP`, thresholds, raw/filtered ICP.

```
python run_experiments.py demo        # best parameters, 2 algorithms x 2 datasets in one figure
python run_experiments.py one graph fr079 MAXSCAN=550 STEP=1 DIST_THRESHOLD_ADD=0.05 DIST_THRESHOLD_MATCH=0.2 --live
python run_experiments.py sweep       # all runs of this report, figures saved in figures/
python run_experiments.py icptest     # ICP filtering parameters
```

Main part (parameter override and headless run):

```python
def _setup(algo, dataset, params, live):
    os.chdir(HERE)
    import readDatasets as datasets
    import icp
    mod = __import__("icpIncrementalSLAM" if algo == "inc" else "icpGraphSLAM")
    icp.FILTER = params.get("ICP", "filt") != "raw"
    for key in ("STEP", "DIST_THRESHOLD_ADD", "DIST_THRESHOLD_MATCH", "MAX_ICP_ERROR"):
        if key in params:
            setattr(mod, key, int(params[key]) if key == "STEP" else float(params[key]))
    mod.AXIS_LIMIT = AXIS[dataset]
    mod.DISPLAY = live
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
    mod, icp, holder = _setup(algo, dataset, params, live=False)
    # capture the scans sent to the display instead of plotting them
    ax_odom, ax_map = Ax(), Ax()
    mod.initialize_display = lambda scan: (None, ax_odom, ax_map)
    mod.update_display = lambda ax, scan: ax.scans.append(scan)
    t0 = time.time()
    mod.incremental_SLAM() if algo == "inc" else mod.graph_SLAM()
    ...
```

## Final maps with the chosen parameters

![](figures/demo.png)
