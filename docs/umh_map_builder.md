# umh_map_builder

Offline multi-session map builder: merges `map_session/1` sessions (see [map_session_logger.md](map_session_logger.md))
into a versioned, georeferenced map of the UMH campus. Plain Python 3.8 (numpy, scipy, gtsam 4.2, kiss-icp 1.3 for its
C++ ICP, matplotlib, PyYAML); no ROS at runtime. Runs on a PC or on the robot while charging.

## Usage

```bash
B=umh_map_builder/scripts/umh_map_build.py
# full build -> <map_root>/v0001 (or the next free number)
python $B build --map-root <map_root> <session dir> [<session dir> ...] [--reuse-loops <version>] [--products]
# incremental: parent (default LATEST) + new session(s) -> next version, or a rejection report
python $B add --map-root <map_root> <session dir> [...] [--parent <version>] [--force] [--products]
python $B info --map-root <map_root>                                   # versions, parents, sessions, summaries
python $B anchor --map-root <map_root> [<version>] [--out t.json]      # T_etrs89_map of an existing version (read-only)
# planner products of a version (default LATEST), see traversability_and_paths.md
python $B products --map-root <map_root> [<version>] [--config <products yaml>] [--graph-only | --navgrid-only | --web-only]
```

| option | |
|---|---|
| `--config <yaml>` | parameter overrides, every key optional (`build` / `add` / `anchor`: [`config/builder.yaml`](../umh_map_builder/config/builder.yaml); `products`: [`config/products.yaml`](../umh_map_builder/config/products.yaml)) |
| `--compare <session name>=<label>:<tum\|odom_bag>:<path>[:<offset s>]` | extra trajectories compared in the report (repeatable) |
| `--no-overlap-metrics` | skips the slow overlap consistency ICPs ([Metrics](#metrics)) |
| `--force` | `add`: write the version even if the acceptance check fails (noted as `forced`) |
| `--products`, `--products-config <yaml>` | `build` / `add`: also build the products of the new version |
| `--reuse-loops <version>` | `build`: re-use the verified loops of that version among identical sessions (same fingerprint), no candidate verification; for rebuilding with other graph parameters |
| `--graph-only` | `products`: only rebuild the path graph (and the web map) from the existing product tiles |
| `--navgrid-only` | `products`: only rebuild the navigation grid (and the web map) from the existing product tiles |
| `--web-only` | `products`: only rebuild `products/web` (navigation GUI map, OSM layer) |

Exit codes: 0 done; 2 no version written (`add` rejected, or nothing built); `anchor` 3 when the estimate is not
accepted. `add` with sessions that are all in the parent already stops with "nothing to add". The script sets
`OMP_NUM_THREADS=2` unless given; `UMH_ICP_THREADS` (default 4) sets the ICP threads. On a shared machine run heavy
builds at idle priority (`chrt -i 0 nice -n 19 ionice -c3 python $B ...`).

## Pipeline

1. **Georeference.** Map frame = local ENU tangent plane (x east, y north, z up) at an origin fixed by the first
   version (median of all valid fixes, rounded to 1e-5 deg); exact WGS84 -> ECEF -> ENU (`geodesy.py`). Incremental
   versions inherit it, so map coordinates stay stable; a full `build` into a root that already has versions keeps
   the origin of its LATEST (`georef_origin: root`; `new` = median of the fixes).
2. **Coarse alignment per session** (`alignment.py`): gravity from the keyframes' mean accelerometer levels the
   odometry frame; a robust (IRLS Huber) weighted 2D rigid fit of the antenna track (lever arm applied, odometry
   interpolated to the fix times) to the GNSS fixes gives yaw + xy; z from a weighted median. A session without a
   usable GNSS track stops the build ("GNSS-free sessions are not supported yet"), unless it is already in the parent.
3. **Stage 1 graph** (`graph.py`, gtsam Levenberg-Marquardt; one `Pose3` per keyframe in the map frame):
   - odometry `BetweenFactor`s between consecutive keyframes, sigma 0.02 m + 1 % of the step (per axis) and
     0.002 rad + 0.002 rad/m + 5 % of the turn; steps faster than 3 m/s or 120 deg/s (odometry glitches) get x20;
   - gravity `Pose3AttitudeFactor` per keyframe (sigma 2 deg) from the accelerometer: removes the pitch / roll drift
     that LiDAR-only odometry accumulates (night KISS drifts to +-35 m in z without it). The accelerometer's
     **horizontal bias is estimated per session** first (`SessionData.accel_bias`: least squares a_k = R_k^T g + b
     with b = (bx, by, 0), separable thanks to the heading changes): the Ouster IMU of 2026-11-30 has b ~ (0.24-0.26,
     -0.02..0.02) m/s^2 in all four sessions (~1.4 deg), while the odometry frames are level within 0.3 deg.
     Uncorrected, the priors tilt every keyframe by 1.4 deg and the graph turns it into tens of meters of height (33 m
     between the start and the end of the day run, and every intra-session loop candidate fails);
   - GNSS `CustomFactor` on the **antenna** position plus a **GNSS bias**: z = X_k * l_k + b_g, where l_k is the
     antenna position from the session's extrinsics (`session.yaml`; Husky values in
     [ARCHITECTURE.md](ARCHITECTURE.md#conventions)) carried to the fix time with the odometry between the keyframe
     and the fix, and b_g a constant (E, N, U) `Point3` per session and GNSS group (`sessions.gnss_groups`): `std` =
     fixes without RTK (one bias per session), `rtk<k>` = RTK fixed fixes (status >= 2 and sigma_h <= 0.05 m) split at
     every jump of the RTK solution (fix minus odometry antenna moving > 0.3 m + 1 % of the distance between
     consecutive fixes, or a gap > 120 s: the 2024 O2 run has "fixed" fixes jumping 1.8-4 m with sigma 1.4 cm) ->
     `rtk0`, `rtk1`, ... Sigma from the NavSatFix covariance, floor 1 m (`gnss_sigma_floor_m`; RTK:
     `gnss_rtk_sigma_floor_m` 0.1 m horizontal, `_up_m` 1 m, see below); status < 0 ignored; Huber kernel; at most one fix per
     5 s (30 s when standing) because receiver errors are correlated over tens of seconds (treating 1 Hz fixes as
     independent would over-weight them ~5x). **RTK floor**: the robot's network RTK agrees with the LiDAR odometry to 2.5-3 cm rms in 30-60 s windows,
     hence 0.1 m; the 2024 runs need 1 m (`graph.gnss_rtk_sigma_floor_m: 1.0` in `--config`):
     after removing the group biases their RTK still disagrees with the loop-consistent trajectories by 0.12-0.16 m
     median / 0.3 m p95 (time stamps of the lab bags, assumed lever arm), so a small floor pulls each run onto its own
     RTK shape against the loops. O1-O3 built alone with floors 0.01 / 0.1 / 0.2 / 0.5 / 1.0 m: O loop residual median
     0.13-0.19 / 0.07-0.10 / 0.03-0.04 / 0.014-0.016 / 0.009-0.011 m, driven cells blocked (mostly "step": ground
     layers of different runs at different heights) 42 / - / 29 / 8 / 2.2 %; the vertical part matters most:
     horizontal 0.1 / 0.3 m with vertical 1 m give 0.04-0.05 / 0.014-0.019 m and 4.3 / 2.8 %. Check a new
     receiver or correction source with `gnss_residual_bias_removed` (report): the floor fits it when that is at the cm
     level;
   - **bias priors**: horizontal 0 +- 2.5 m (`std`) / 5 m x sqrt(number of RTK segments) (`rtk`: base position
     unknown; the segment factor keeps a hopping session from weighing more); vertical from the reference DTM where
     the group has at least 3 observations on good DTM cells: altitude - (DTM + geoid N + antenna height above the
     ground), averaged with the weights of the graph's factors (1 / sigma_u^2), sigma from the spread with one
     independent sample per 30 s, >= 0.3 m (`anchoring.gnss_vertical_prior`); else 0 +- 5 m. A weighted mean, not a median, because the 2026
     receiver's altitude errors are skewed (night median -0.5 m vs weighted mean +0.2 m: a median prior puts the map
     0.6 m above the ground). The 2026 receiver comes out -1..+0.2 m, the 2024 RTK +28 / +31 m. The horizontal map
     frame is therefore the prior-weighted mean of the sessions' GNSS, the vertical one the DTM's (ellipsoidal
     heights). Estimates in `graph/gnss_biases.yaml` and the report; `graph.gnss_bias: false` drops the bias
     variables (antenna-position factor only);
   - a weak prior on each session's first pose (gauge, 100 m / 30 deg);
   - optional (`graph.gnss_covered_inflate` / `gnss_covered_ignore`, default off): fixes at keyframes under a ceiling
     (`map_session_logger.keyframes.covered_fraction` of the keyframe's range image, cached per session in
     `<map_root>/cache/<fingerprint>/covered_v1.npz`) get sigma x (1 + inflate x covered) or are dropped.
4. **Loop candidates** (`loops.py`), one query keyframe per 3 m of path, for every session pair (including itself):
   - proximity: nearest keyframe within 10 m in the stage-1 estimate (intra-session: >= 40 m apart along the path);
   - Scan Context (`scancontext.py`, 20 rings x 60 sectors, 60 m) computed from each keyframe's range image leveled
     with its accelerometer (session-intrinsic, cached in `<map_root>/cache/<session fingerprint>/`), ring-key
     KD-tree top-8, distance < 0.22, gated to 40 m of the estimate. Rotation-invariant by column shift, so it also
     proposes revisits in the opposite direction, with a yaw guess.
5. **Verification** (submap-to-submap; `registration.py`):
   - submaps: the session's stored points within 25 m (source) / 35 m (target) of the keyframe, gathered from the
     keyframes +-(radius + 50 m) along the path with the session odometry (the novelty filter stores each voxel where
     it was first seen), closest observation per voxel;
   - **correlative bird's-eye search**: occupancy of the 0.5-3.3 m-above-ground structure on a 0.5 m grid, FFT
     cross-correlation for yaw = guess +-8 deg (1 deg steps), shift +-10 m (+-15 m for Scan Context candidates). This
     is what makes inter-session closures work: GNSS leaves the sessions 3-6 m apart, outside the basin of
     point-to-point ICP (on the synthetic test all inter-session ICPs converged 4 m off without it);
   - coarse-to-fine robust ICP (KISS-ICP C++ registration, Geman-McClure kernel, 1.5 -> 0.8 -> 0.4 m) from the
     bird's-eye result(s), then from the estimate; it stops at the first result with structure score >= 0.6 (ICP is
     ~90 % of the verification cost, ~1-2 s per candidate on a desktop core);
   - checks: overlap >= 0.35 (source within 1 m of the target), point-to-plane inliers (< 0.15 m) >= 0.6, inlier
     RMSE <= 0.10 m (vegetated places reach 0.08-0.09 m with correct alignments), and the same on **vertical
     structure only** (>= 150 points, overlap >= 0.3, inliers >= 0.6: the ground plane matches anywhere and made a run
     recorded elsewhere "verify" on the synthetic test), degeneracy (smallest eigenvalue of the normalized
     point-to-plane information of the translation >= 0.03), deviation from the estimate <= 15 m; accepted loops
     thinned to >= 3 m apart;
   - **narrow-FOV sessions** (session.yaml `sensor.lidar_fov_deg` under 180 deg: the multispectral captures'
     camera-FOV crops, `map_session_logger` `session_from_mult.py`) are always the source against a full-FOV session:
     the inlier test takes its planes from the target, and a swept wedge corridor gives poor ones (same run of
     2026-11-30 placed on the SLAM truth: wedge as target 0/16 candidates accepted, inliers median 0.49; as source
     16/16, inliers 0.96, 0.11 m from the truth). Such loops are stored with the wedge session as `sa`.
6. **Stage 3 graph**: stage 1 + loops (`BetweenFactor`, sigma 0.08 m / 0.5 deg scaled by max(1, ICP RMSE / 0.05 m),
   Cauchy kernel). After optimization, loops with residual > 1 m or > 3 deg are dropped (worst half per round) and
   the graph is re-optimized (up to 3 rounds).
7. **Products** (`mapgen.py`), processed in 200 m blocks (bounded memory), into `<map_root>/<version>/`:
   - voxel map, 0.2 m, points <= 40 m from their keyframe, centroid + mean reflectivity / intensity, number of
     stored points, of sessions and of observations;
   - **dynamic removal** (multi-observation consistency): every keyframe within 30 m projects the voxels into its
     range image; if the whole 3x3 pixel neighborhood returned *behind* the voxel (margin max(0.3 m, 1.5 %) + code
     resolution) the keyframe saw through it (free), a return at the voxel's range is a re-observation (hit). A voxel
     is dynamic if in some session free >= 3 and free > hit (it was not re-observed when that session looked again:
     people, the operator, cars that left) or if free > hit over all sessions. **Recent days win**: a voxel that the
     last `confirm_days` (2) days with evidence all saw standing stays, whatever older days saw, so a new fence enters
     the map with the second outing that sees it (until then only the live layer knows it). The sessions of one UTC day
     count once, and a day confirms only if it has >= `confirm_min_hit` hits and none of its sessions saw through. What
     the last day saw gone is removed, as before. Removed voxels are counted per session and drawn in red on the top
     view; `voxels_new_confirmed` in the report counts those kept by this rule;
   - 50 m tiles as binary PCD (`tiles/tile_<ix>_<iy>.pcd`: x y z reflectivity intensity count observations sessions)
     + `tiles/index.yaml`;
   - `georef.yaml`: `frame`, `datum`, `enu_origin` (lat, lon, alt), `T_enu_map` (identity: the map frame is that ENU
     plane), `utm_zone_of_origin`, `alt_datum`, `geoid_undulation_m`, `notes` and **`T_etrs89_map`** (absolute
     anchoring, below);
   - `annotations/` (when the map root has `annotations/`): the marked points and guide routes re-projected onto this
     version ([Annotations](#annotations-marked-points));
   - corrected trajectories: `trajectories/<session>.tum` (scan frame, map coordinates) and
     `trajectories/<session>_base_link.csv` (`stamp, x, y, z, yaw_deg, lat, lon, alt` of base_link, map-frame
     lat/lon; plus `lat_etrs89, lon_etrs89, h_etrs89` when the version has an accepted `T_etrs89_map`);
   - `top_view.png` (max height of static voxels, trajectories, loops, removed voxels) and `top_view_reflectivity.png`;
   - **fine tiles** `tiles_fine/tile_<ix>_<iy>.pcd` (x y z count) + `index.yaml`, when sessions carry fine voxels
     (recorder `fine`): the zone keyframes' fine voxels (<= 12 m) re-voxelized in the map frame, those whose 0.2 m
     voxel was removed as dynamic dropped;
   - **surface cells** `surface/surf_<ix>_<iy>.npz` + `index.yaml` (`surface_map.py`), when sessions carry the
     close-range surface stream: per session g(r) refitted on its footprint cells (cells re-normalized at their median
     range), cells moved to the map frame with the optimized pose of their reference keyframe; rebuilt from all
     sessions at every version (seconds); the products rasterize them
     ([traversability_and_paths.md](traversability_and_paths.md));
   - `report.json` / `report.md`: loops (candidates, accepted, rejected by reason, residuals intra / inter), GNSS
     residuals per session (coarse alignment vs final, also with each group's bias removed), correction with respect
     to the coarse alignment, comparisons with the input odometry and `--compare` trajectories, overlap consistency
     per session pair split into same / opposite / crossing direction (per-pair rows in `overlap_<a>__<b>.json`; see
     [Metrics](#metrics)), map statistics, anchoring, annotations, acceptance;
   - `graph/`: optimized poses per session (`poses_<session>.npy`), coarse alignments (`coarse_<session>.npy`),
     verified loops (`loops.csv`), GNSS biases (`gnss_biases.yaml`: group, fixes, prior with its DTM numbers,
     stage-1 and final estimate);
   - `manifest.yaml`: format `umh_map/1`, version, parent, `created_utc`, software, sessions (name, path, fingerprint
     = first 16 hex digits of the SHA-256 of `session.yaml` + `keyframes.csv`, keyframes, version that added it), all
     parameters, acceptance, summary.

   Every version written (`build`, accepted or forced `add`) becomes `<map_root>/LATEST`. The builder never modifies the files
   of an existing version; `products` regenerates `<version>/products/` only.

### Absolute anchoring (`anchoring.py`, `T_etrs89_map`)

The map frame inherits the GNSS errors of its sessions (~2.7 m horizontally on the 2026-11-30 day + night map).
Public reference data in ETRS89 / UTM 30N fix that **without moving the map frame**: the build estimates
`T_etrs89_map` (map -> the ENU plane of the same origin in ETRS89 coordinates) and stores it in `georef.yaml`; map
coordinates, map-frame lat/lon and everything already anchored on them (GUI layers, path graph, annotations, routes)
stay as they are.

- **Reference data**: `<map_root>/cache/reference/` (`anchoring.reference_dir`), `reference.yaml` (format
  `umh_reference/1`): building footprints of the PNOA-LiDAR 3rd coverage (flight 2023-08, 0.5 m grid, from the LAZ
  tiles with `tools/aerial_buildings.py`), the ground DTM of the same flight (1 m, orthometric) with the geoid
  undulation (EGM2008 50.61 m), and PNOA-MA orthophoto tiles (flight 2024-06, 0.2 m); all CC BY 4.0 IGN. Each one is
  optional; without the folder the build runs without `T_etrs89_map` and without DTM priors. Two more files are for the
  products only: the same orthophoto is evidence for the navigation grid and `perimeter.geojson` (the Catastro parcel
  of the campus, one polygon in ETRS89 lat/lon) its limits
  ([traversability_and_paths.md](traversability_and_paths.md#navigation-grid-navgridpy)).
- **Horizontal**: the map's facade cells (0.4 m cells with static voxels over >= 1.5 m of height, 2.5-8 m above the
  ground, on a line with their neighbours, within 30 m of a trajectory; at least 400) scored by their distance to the
  building outlines (Gaussian, sigma 0.7 m) over shifts of +-8 m (0.4 m, then 0.1 m) and yaws of +-1.5 deg (0.25 deg),
  on the largest loop-connected component. Walls in two directions fix both axes. The yaw is kept only above twice its
  bootstrap sd (40 resamples of 50 m blocks), the sigma is the bootstrap sd (floor 1 m: the references themselves).
- **Orthophoto**: without footprints or with too few facades, the same search scores the open-sky trajectory points
  (every 0.5 m, no voxel of the map more than 2.5 m above the ground within 1.1 m; at least 500) by the orthophoto's
  path contrast (brightness at 0.4 m against its 6 m surroundings). It is weak along the dominant path direction
  (east-west on the campus), so with footprints its shift is only reported (`checks.orthophoto`).
- **Vertical** (`dz`): DTM + N - map ground (base_link - 0.132 m; maps whose sessions have the LiDAR 5.5 cm too high in
  the URDF, up to v0008: `anchoring.base_height_m: 0.074`) under the open-sky points.
- **Acceptance**: the peak beats the best score more than 2 m away by >= 10 %, and every session (>= 150
  facade cells, or >= 300 points) of the main component finds its own shift within 1.5 m of T. Components not linked by
  loops are fitted and reported
  separately. `anchoring.accept: force` stores a failed estimate as accepted (noted), `never` disables it. An `add`
  whose new estimate fails keeps the parent's accepted one (same frame).
- **Use**: `geodesy.Georef(georef.yaml)`: `map_to_latlon` / `latlon_to_map` = map-frame lat/lon (what the GUI and the
  products use) vs `map_to_etrs89` / `etrs89_to_map` = absolute (identity without an accepted T). Absolute data
  brought into the map (the web map's OSM layer, `webmap.py`) and absolute exports (the trajectory CSV columns
  `*_etrs89`) use the absolute pair; `products/web/meta.json` carries `T_etrs89_map` and `osm_frame`.
- `umh_map_build.py anchor [<version>]` evaluates an existing version without writing into it.

### Incremental mode (`add`)

- Loads the parent version: georeference, optimized poses (initial values), verified loops (reused, not recomputed),
  Scan Context caches.
- New session(s): coarse GNSS alignment; loop search only for pairs that involve them; verification; the whole graph
  is re-optimized warm-started (gtsam LM on a few thousand poses takes seconds; the expensive parts are the loop
  verification and the products, and both are incremental).
- **Re-anchoring**: the new GNSS data shifts the whole solution rigidly (the GNSS bias of every run is a few m); a
  4-DoF rigid transform that puts the old keyframes back onto the parent is applied to everything, so the map frame
  does not move between versions. The shift is reported (`reanchor_to_parent`). A version's frame therefore follows
  its parent through every `add`; a full `build` re-estimates it from all GNSS data (and is needed to change the GNSS
  model, for example `graph.gnss_bias`).
- **Acceptance check** (otherwise no version is written; `<map_root>/rejected/<YYYYmmdd_HHMMSS>_<new
  sessions>/acceptance.json` gets the report; `--force` overrides):
  - >= 5 inter-session loops with the map (or the session covers new ground only and agrees with its GNSS);
  - the existing map is not **bent**: the relative position of its keyframes 10 m apart changes by p95 <= 0.15 m,
    max <= 0.5 m;
  - its smooth (georeference) change after re-anchoring stays within the GNSS uncertainty (p95 <= 5 m, max <= 8 m);
  - median residual of the new loops <= 0.3 m;
  - median normalized GNSS residual of the new session <= 2.5, **after removing each GNSS group's estimated bias**
    (normalized by max(reported sigma, 0.3 m for RTK: the 2024 RTK agrees with the loop-consistent runs to
    0.12-0.16 m median, 0.3 m p95): a constant offset (an RTK base surveyed elsewhere, the map frame's own GNSS
    offset) is no failure, a track whose shape disagrees with the odometry and the loops still is.

  The check bounds local bending, not the absolute change of the old keyframes: adding the 2026-11-30 night run (237
  consistent inter-session loops) legitimately reshaped the day-only map by up to 3 m, because its georeference rests
  on one run's correlated GNSS errors. Segments that contain an odometry glitch of the old session (edges the graph
  already down-weights) are excluded from the bending test and reported as corrections: on that day run a KISS glitch
  at t = 451-459 s (5 m/s step, 94 deg/s) changed by 0.63 m over 10 m when the night closures fixed it, while the rest
  of the day map changed by p95 0.035 m, max 0.14 m.
- Products: tiles touched by the new session or by old keyframes that moved > 5 cm are rebuilt; the rest (also of
  `tiles_fine/`) are hard-linked from the parent.

### Annotations (marked points)

The marked points (`pois.json`) and guide routes (`reference_routes/*.geojson`) are stored once per map root in
`<map_root>/annotations/` (`annotations.py`, format `umh_annotations/1`), written by the navigation GUI and shared by
all versions ([nav_gui.md](nav_gui.md#marked-points-pois-stored-with-the-map)). Each point keeps its keyframe anchors
on the version it was marked on, because map coordinates move between versions (locally by meters after a full
rebuild).

Every build re-projects them onto the new version (`annotations.follow_version`) into `<version>/annotations/`:
points through their keyframe anchors, else the source version's copy, else the rigid frame change between the
versions; route vertices through the source version's keyframes within 60 m, else that rigid change. The source is
the parent (`add`) or the root's LATEST (`build`; `annotations_from` overrides). The summary goes into the report.
The shared `<map_root>/annotations/` is never written by a build; a version's copy is the chain link when a later
version no longer contains the sessions a point was anchored on. `python -m umh_map_builder.annotations merge <a>
<b> --out <file>` merges two copies by id, the newest edit winning (used by `deploy/push_to_robot.sh`).

### Optimizer choice

gtsam 4.2 installs as a cp38 manylinux wheel (`pip install gtsam==4.2`), so it is used: sparse LM with robust kernels
(Huber, Cauchy), `Pose3AttitudeFactor` and Python `CustomFactor` for the lever-arm GNSS factor (analytic Jacobian
[-R [l]x, R], checked numerically). A hand-written Gauss-Newton would need sparse SE(3) Jacobians, robust
re-weighting and a sparse solver (scipy) for ~5-10 k poses: more code and risk for no gain. On the robot: gtsam 4.2
in the overlay's pydeps (see [Robot](#robot)).

## Metrics

- **Loop residuals**: translation / rotation between each loop measurement and the optimized relative pose.
- **Overlap consistency** (`metrics.overlap_consistency`): for keyframe pairs of two sessions within 4 m (one per 6
  m of path, at most 150), the 25 m submap of one is evaluated against the 35 m submap of the other at the map poses,
  then ICP from there: the remaining correction (translation, rotation) is how inconsistent the two sessions still
  are at that place. Split by heading difference: same (< 45 deg), opposite (> 135 deg), crossing. Reported for the
  final map and for the GNSS-only graph (stage 1) for comparison; with `--reuse-loops` the stage-1 graph already
  contains the re-used loops, so that column is not GNSS-only (the report says so, `stage1_reused_loops`).
- **GNSS residual**: horizontal distance between each usable fix and the antenna position of the trajectory at the fix
  time (all fixes, not only the decimated priors), for the coarse alignment and the final map.
- **Trajectory comparisons**: corrected keyframe trajectory vs the input odometry and vs other trajectories (ATE after
  a rigid 3D and a yaw + xy alignment): how much the map corrected the odometry.

## Tests

```bash
TMPDIR=<local disk> python -m unittest discover -s umh_map_builder/test                      # 51 fast tests (~1 min)
TMPDIR=<local disk> UMH_SLOW_TESTS=1 python -m unittest discover -s umh_map_builder/test -k EndToEnd        # ~3.5-5 min
TMPDIR=<local disk> UMH_SLOW_TESTS=1 python -m unittest discover -s umh_map_builder/test -k LinkingSession  # ~5-10 min
```

The fast tests cover the builder, products, surface / cover, web map, annotations, anchoring and GNSS bias; one
annotations test needs a real map (`NAV_MAP_ROOT=<map_root>` with v0001 and v0002) and is skipped otherwise. Keep
`TMPDIR` on a local disk (the tests fsync many small files).

`test/sim_world.py` simulates runs in a box world (ray-cast 32 x 360 LiDAR, odometry with yaw / pitch drift and scale
error, GNSS with a correlated bias of ~2 m plus an offset, accelerometer) and writes them with the real
`SessionRecorder`; objects can be present in one run only. The end-to-end test builds two runs around a block in
opposite directions (a person in the first one), checks inter-session consistency (< 5 cm), accuracy vs ground truth
after removing the unobservable GNSS bias (< 0.3 m), dynamic removal, and that an incremental add of a run recorded
elsewhere is rejected. The linking-session test (`test_anchoring.py`) reproduces a session that links two map
components: a plain-GNSS run on one side of the block and an RTK run on the other whose base is (-4, +1, +28) m off
(synthetic DTM reference), built together, then a run around the whole block added incrementally: accepted without
`--force`, the RTK group's bias recovered; an RTK run whose track is scaled 3 % / rotated 2 deg against its odometry
is rejected on the GNSS shape. `test_anchoring.py` also checks UTM, `Georef`, the bias factor's Jacobian, RTK
segmentation, the DTM prior, the building fit (synthetic footprints; both axes recovered with every path east-west,
trees ignored, a misplaced session rejected), the orthophoto fit (synthetic ortho; shift recovered to 0.25 m, rules,
components), the open-sky test and `annotations.follow_version`.

Synthetic results (2 x ~330 m, opposite directions, odometry scale +0.2 %, GNSS bias up to 4 m): 153 verified loops
(0 false), loop error vs ground truth 0.01-0.2 m / ~0.1 deg; overlap residual correction median 0.011 m (GNSS-only
graph 4.8 m); trajectories within 0.14-0.16 m median of ground truth after removing the common 1.4 m GNSS offset;
the person removed completely, a car seen in one run only removed except 91 of its voxels (sparse simulated beams);
incremental add accepted (old map non-rigid change p95 0.11 m), a run in another place rejected (0 loops passed the
structure checks).

## Robot

- Python 3.8 with gtsam 4.2, kiss-icp 1.3.0, scipy 1.8.1 in the overlay's pydeps ([deployment.md](deployment.md):
  pinned cp38 wheels, checked with Ubuntu 20.04's numpy 1.17.4; kiss-icp is only used for its C++ registration) and
  apt's PyYAML / Pillow / matplotlib (renders). The builder is CPU-bound, single process; RAM is bounded by the 200 m
  blocks of the products and the scan cache (`SessionData._cache`, 60 M points ~1.2 GB). Threads: `OMP_NUM_THREADS`,
  `UMH_ICP_THREADS` (default 4).
- Run it while charging, for example a cron / systemd timer that calls `umh_map_build.py add` for each new closed
  session in the sessions folder (the acceptance check makes this safe to automate: rejected sessions leave a report
  and the map unchanged).
- Wall time on a desktop PC at idle priority with 4 ICP threads: a day-only build (1.6 km) 6 min; adding the night run
  (1.3 km) 45-57 min, most of it loop verification (~2 s per candidate, ~650 candidates) and the overlap metrics.
  The overlap metrics can dominate a build (4488 s of a 5549 s five-session rebuild with re-used loops): skip them
  with `--no-overlap-metrics` when not needed.
- Size: a five-session campus version is ~270 MB (tiles 185, tiles_fine 22, surface 12, products 47 MB of which
  web 2.2 MB); unchanged tiles of `add` versions are hard links.

## Validation

**2026-11-30 day and night runs** (day = KISS-ICP trajectory, 1805 keyframes, 1608 m, GNSS valid 67 %, indoor start;
night = FAST-LIO trajectory, 1497 keyframes, 1325 m, GNSS valid 61 %; robot-default compaction ~30 MB/km):

| | day (build) | day + night (incremental `add`) | day + night (full `build`) |
|---|---|---|---|
| candidates / verified | 170 / 143 | 653 / 588 | 825 / 707 |
| loops kept intra / inter (Scan Context) | 143 / 0 | 450 / 281 (9) | 450 / 257 (9) |
| loop residual median / p95 (m) | 0.007 / 0.015 | 0.008 / 0.017, inter 0.006 / 0.014 | 0.008 / 0.017, inter 0.006 / 0.014 |
| overlap consistency median / p95 (m): same direction | | 0.008 / 0.031 (80 pairs) | 0.009 / 0.030 (80) |
| opposite direction | | 0.009 / 0.026 (61) | 0.012 / 0.217 (60) |
| the same, GNSS-only graph (all pairs) | | 4.36 / 6.51 | 4.47 / 6.88 |
| GNSS horizontal residual median / p95 (m), day | 1.24 / 3.06 (coarse 1.72 / 5.25) | 1.60 / 4.56 | 1.86 / 5.66 |
| night | | 2.86 / 4.60 (re-anchored to the day map) | 1.28 / 3.36 (coarse 0.80 / 3.74) |
| dynamic voxels removed | 200 k of 5.04 M (4.0 %) | 361 k of 6.83 M (5.3 %) | 379 k of 6.88 M (5.5 %) |

- **Overlap consistency**: ~1 cm median between the day and night submaps after the loop closures, against 4.4 m
  with GNSS alone. The full build's opposite-direction p95 (0.22 m) comes from a few pairs at the day run's KISS
  glitch.
- **Incremental vs full build**: the same keyframes differ by 0.04 m median, 0.19 m p95, 0.32 m max after a 4-DoF
  alignment (the incremental version keeps the day map's frame: rigid offset 1.66 m, 0.14 deg).
- **Acceptance of the incremental add**: 281 inter-session loops; the day map changed by p95 0.037 m / max 0.095 m
  per 10 m of path (local), 3.3 m p95 smoothly (absorbed by re-anchoring, 1.84 m / -0.14 deg); 51 segments across
  the KISS glitch at t = 459 s corrected by up to 0.51 m.
- **Corrections of the input odometry** (ATE of the input vs the corrected trajectory after a rigid 3D fit): day KISS
  2.1 m RMSE (max 4.0 m), night FAST-LIO 0.93 m (max 2.0 m).
- **Gravity**: the per-session accelerometer bias came out (0.243, -0.016), (0.231, 0.012), (0.239, 0.007) m/s^2. The
  night KISS input drifts in height from -22 to +37 m; its corrected trajectory spans -0.5 to 1.3 m, like FAST-LIO's
  corrected night trajectory, and ends within 0.87 m RMSE of it.
- **Dynamic removal**: 361 k voxels on day + night; 221 k in the 0.3-2.2 m band (114 k within 3 m of the path: mostly
  the operator walking with the robot and passers-by), 99 k above 2.2 m (canopy edges), 41 k below 0.3 m.

**2024 RTK loops O1-O3** (the lab's public bags, ~170 m loops 150-190 m from the 2026 paths, no overlap with them),
added one by one onto a day + night parent built with GNSS biases and DTM priors, without `--force`: all accepted (O2
49 inter loops, O3 82; new-loop residual median 0.006 / 0.010 m; old map local p95 <= 0.018 m). Their RTK group biases
come out +25..+31 m vertically and up to ~4 m horizontally (RTK base surveyed elsewhere) and are absorbed by the
group biases; with a 0.01 m RTK floor, O3 is rejected (bending max 0.53 m / 10 m: the runs' RTK shapes strain each
other). In a full build of the five sessions, the overlap consistency between the O runs is 0.010-0.018 m median
(0.35 m with the 0.01 m floor).

## Open issues

- **Recent days win** has not met a real case yet: v0006 covers two days (2026-11-30 and 2026-12-04), so nothing in it
  can be confirmed, and its voxels do not change. With its four sessions taken as four days, the rule keeps 25.5 k of the
  1.06 M removed voxels: compact objects (some of vehicle size), not the scattered points over lawns that a single
  day adds; 32 of their cells are driven ones. A car parked in the same place on two outings would enter the map.
- Dynamic removal works on keyframe range images: very thin or porous structure (foliage, fences) can collect
  free-space evidence; removed voxels above 2.2 m are mostly canopy edges. Ground-level removals (curbs seen at
  grazing angles) are small but not zero. A per-voxel normal / height-above-ground rule could refine it.
- GNSS-free sessions (indoor only) are not supported: a new session without a usable GNSS track stops the build. A
  placement through loops alone (Scan Context global search) is not implemented.
- The map frame of incremental versions is anchored to the first version's GNSS solution; a periodic full `build`
  re-estimates it with all GNSS data (report field `reanchor_to_parent` shows how much it would move).
- Elevation / traversability tiles, the global costmap, the navigation grid and the path graph are built by
  `umh_map_build.py products`
  ([traversability_and_paths.md](traversability_and_paths.md)). They expose map-level issues: ghost ground layers
  below the floor (attitude errors at range, rarely re-observed), mirror images under polished indoor floors, and a
  single-session area (x ~ -101, y ~ 38) with two ground layers 0.3 m apart.
- **GNSS biases**: a constant bias per GNSS group does not model slowly wandering errors (the 2026 receiver's
  tens-of-seconds correlation stays on the 1 m floor + decimation); RTK jumps are detected only between consecutive
  RTK fixes (a jump inside an RTK outage starts a new segment only after > 120 s). The horizontal map frame is the
  prior-weighted mean of the sessions' GNSS: components not linked by loops (the 2026 area vs the O loops) keep their
  own offsets until a linking session arrives (it is then absorbed by the re-anchoring as a rigid move of one
  component).
- **Absolute anchoring** depends on buildings along the route: v0005 (-1.2, -0.4) m and v0006 (-1.7, -1.0) m, -0.1 deg
  are accepted (peak 1.34 / 1.70 x the best score 2 m away, every session within 0.5 m of T). The absolute
  accuracy is ~1 m, not the fit's: compared with each other, without our map, the 2023 flight lies ~1 m west and 0.5 m
  south of the orthophoto (ground brightness, the same in six blocks), and `dz` is good to ~0.2 m. Against the flight,
  the map's height varies smoothly by ~0.5 m across the campus (lowest in the south-east). A session with verified RTK
  would settle the horizontal offset. Roof overhangs and buildings newer than the flight are not
  modelled; a map without facades falls back to the orthophoto, which the rules
  reject on these maps.
- **RTK weight**: the 0.1 m horizontal floor holds for the robot's own receiver with network corrections. The 2024 runs
  need 1 m (see the RTK floor in the pipeline), and a build that mixes both has only one value for all its sessions.
