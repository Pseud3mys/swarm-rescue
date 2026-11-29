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

Alongside the practical work, I built an agent for the **Swarm Rescue** challenge over the whole
course. A team of 10 drones explores an unknown 2D building, finds wounded people, carries them to a
rescue center and comes back to a return area before the time limit. Each drone runs its own copy of
the agent, and there is no central computer. All sensors are noisy:
- a lidar with only 181 rays over 360° (one every 2°), σ = 2.5 px, range 300 px;
- an odometer whose heading drifts by about 1° per step;
- a GPS and a compass with a slowly varying bias (≈ 5 px and ≈ 4°). Both are cut in "no-GPS" zones;
- a semantic sensor that sees wounded people and drones;
- a radio with limited range, cut in "no-com" zones.

The agent must also be fast: with 10 drones, every millisecond per drone counts.

The agent grew with the course. Each chapter gave an idea to try on the drones. Every change was then
measured in the simulator (real pose error against the announced uncertainty, map quality, people
rescued) and kept only if it helped. Several parts were rewritten when a measure showed a problem, and
some of these steps are described below.

| Course | What it became in the agent |
|---|---|
| Kalman filter | the pose filter of each drone, and the tracks of wounded people and wall corners |
| ICP | matching the lidar scan against the map instead of against the previous scan |
| EKF-SLAM | wall corners used as landmarks, shared between drones |
| GraphSLAM | not used yet: the map is incremental (see the end of 6.1) |
| Particle filter | not used: the start pose is known from the GPS, and 10 drones × N particles would not fit the time budget |

### 6.1 Localization and mapping (link with this course)

**Pose filter.** Each drone runs an EKF with 8 states: position, heading, last displacement, and the
biases of the GPS and of the compass. At first, the GPS and the compass were used as plain noisy
measurements. Measuring them in the simulator showed that their error is mostly a slowly varying
bias (correlated over about 50 steps), not white noise. The biases were then added to the state as
AR(1) processes (φ = 0.98), as in the Kalman practical work, and they only evolve while their sensor
works. The motion model was measured too: the commanded rotation is very accurate (0.07° per step),
much better than the odometer heading (1° per step), so the two are fused for the heading.

**Scan matching against the map.** The ICP of this practical work does not work well on these drones.
With one ray every 2°, two neighbouring points are 7 px apart at 200 px, which is more than the lidar
noise. Point-to-point nearest neighbours are then often wrong, and they mostly bias the heading. So the
scan is matched against the **map**, with Gauss-Newton on (x, y, θ), in the style of Hector SLAM. As in
Q1, the reference is the map and not the previous scan, so the pose does not drift while the drone
stays in a known area. A first version matched the hits to the nearest wall cell. But walls drawn by
several drones are 2-3 cells thick, and the match could slide by 8-12 px inside them. Matching against
a smoothed map, at two scales, fixed this. Two ideas come straight from this practical work:
- only the best 80 % of the matches are kept at each iteration (the ratio r of section 0);
- the curvature of the cost gives a covariance, so the result is a real EKF measurement. Along a
  corridor, the direction where the match is weak gets a large variance, and the filter hardly moves
  along it.

**Which reference.** Matching a drone on its own recent scans mostly confirms itself. It is the drift
of the incremental SLAM again, and in tests it made the pose slide. So the full pose is matched only
against the walls mapped by the **other** drones, which is independent information. The drone's own
map is used only for the heading, when the heading is very uncertain. Wall corners are used as
landmarks, as in EKF-SLAM, but they are not added to the filter state. With hundreds of corners the
cost would be too high, and corners stored in each drone's state could not be merged between drones.
They are shared objects instead, and a drone corrects itself on "the swarm's estimate minus its own
part". Without GPS, wounded people that do not move are also used as landmarks.

**Occupancy grid.** The map is a log-odds grid with 8 px cells, kept as one layer per drone. The
layers of two drones are independent evidence, so the fused map is their sum: the information form of
the Kalman filter, applied to a map. A scan's weight decreases with the pose uncertainty, and nothing
is written above σ = 14 px. The main difficulty was walls erased by a slightly wrong heading (at
250 px, 5° is 22 px). Rules were added one after the other: free space stops one cell before the hit,
walls that are already sure can only be contradicted by reliable rays, and moving bodies (drones,
wounded people) are masked. Later, as with the key scans of this practical work
(`DIST_THRESHOLD_ADD`), a scan was only added when the drone had moved or turned. This removed 40 %
of the work with a map at least as good. Together with the 80 % matching ratio, the share of mapped
walls more than 8 px away from the real wall dropped from 6-8 % to 1-6 %.

**No-GPS zones and loop closure.** This is the same situation as Q2. When the GPS comes back, or when
the drone re-localizes on the map of the others, the **pose** is corrected, but the walls written
during the drift are not moved. Only their lower weight and the saturation of the log-odds limit the
damage. A graph of key poses with a re-rendered map, as in GraphSLAM, would fix this. It is the
natural next step.

![](figures/swarm/ekf_nogps.png)

*One drone during a 1000-step run with the no-GPS zone (gray: no GPS/compass; orange: carrying a
wounded person). The error mostly stays below the announced 3σ. When the GPS is lost (step 350), σ
grows with the drift; when it comes back, both drop. The weak case is "no GPS and carrying" (steps
490-670): the heading then comes only from the odometer, and the error goes above 3σ for a while.*

**An honest uncertainty.** The filter must not only be accurate: its σ must also be right, because
the other drones use it to weigh what the drone shares. The first versions were clearly
over-confident without GPS: the error reached 14 px while the announced 3σ stayed around 6 px.
Comparing the error with σ step by step showed the cause. The filter alone was well calibrated, but
each re-localization (map of the others, corners) was counted as new information, while they partly
repeat the same thing. Using them less often and putting a floor on their noise fixed most of it. In
the run above, over all drones, the error goes above 3σ 1.6 % of the time with GPS, 6 % without GPS,
and 20 % without GPS while carrying. Collisions are the other main source of error: the drone is
pushed or turned in a way the motion model does not predict. They are now detected from the
odometer.

### 6.2 Working as a team: communication and planning

There is no leader. At each step, every drone reads the radio, updates its pose and its map (6.1),
decides what to do, and flies there. What the swarm "knows" is only what the drones have told each
other, and every decision is taken locally from that.

**Sharing information.** Two drones exchange data only when they are in radio range, so information
has to hop from drone to drone. They use gossip: each drone says what it already has, and the other
one sends only what is missing. A drone never sends its fused map, only its **own** part: its map
layer and its own observations of wounded people and corners, with their covariance. This is the same
rule as in 6.1. The fusion is a sum of independent information, so if fused results were passed
around a loop of drones (A→B→C→A), the same information would be counted twice. Each receiver does
the sum itself.

**Deciding what to do.** From the fused map, a drone computes the cost to reach every place (one
Dijkstra pass), the frontiers between known and unknown space, and a simple map of rooms, doors and
corridors. How the work is shared between drones changed the most during the project:
- first, each drone chose its own goal (closest frontier, closest wounded person). Drones often went
  to the same place;
- then, each radio network computed a full team plan: explorers, radio relays back to the base,
  followers, and wounded people assigned with the Hungarian method. Every drone ran the same
  deterministic algorithm on the same data, so they agreed without a leader. It worked, but it was
  costly, and drones hesitated when radio delays made them see slightly different plans;
- finally, the work was cut into **tasks**: explore this frontier zone, pick up this wounded person,
  check a drone that went silent. A task has the same name on every drone, because it is built from
  the shared data. Each drone holds at most one task and announces it, with a bid, in the message it
  already sends at each step. The bid is its path cost to the task. The rule is the same everywhere:
  the lowest bid wins, then the lowest drone id. To take a task from someone, a drone must beat them by
  a margin, so two drones do not keep swapping. A task is freed when its holder is not heard from for
  a while, and a stuck drone raises its bid so another one takes over. This is close to the CBBA
  family of auction algorithms. It is simpler and cheaper than the team plan, and on a large map it
  rescued every wounded person sooner.

**Special zones.** These were added at the end. In a no-com zone, a drone remembers where it lost
the radio and where it got it back, and shares these entry and exit points, so the others know the
zone is there and do not all rush into it. A kill zone destroys drones without warning, so the swarm
has to guess. A neighbour that suddenly stops talking becomes a *suspect*, one drone goes to look
from outside, and a wreck that nobody claims confirms the zone, which planning then avoids. Drones
also slow down when they head towards a drone they see but that nobody announces.

**Flying.** The controller flies in velocity (the drone can move in any direction), limits its speed
by the braking distance, and avoids walls and other drones. Other drones are also seen with the lidar
and the semantic sensor, so avoidance still works without radio.

![](figures/swarm/debug_t650.png)

*Debug window, step 652 on one of the challenge maps. Top: union of all drones' map layers, with the
rooms (pastel), doors (red), room tree (blue), radio links (green), routes and targets; each ring is
an estimated pose, colored by the drone's current job. Bottom: the map of each drone.*

**Results and limits.** On a medium map with 10 drones and the no-GPS zone, the map is fully explored
in 1000 steps. The median pose error is about 3.5 px with GPS and 6 px without it. The drones take
about 180 ms per step in total (about 18 ms each), spread over the whole agent with no single hot
spot. The main limits are:
- the map is not corrected after a re-localization (no graph optimization yet);
- the filter is still a bit over-confident without GPS while carrying a wounded person;
- the radio network often breaks into small groups during exploration, so some information spreads
  slowly and some wounded people are found late;
- a kill zone is only known after a first drone has died in it.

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
