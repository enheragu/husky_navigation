# Traversability, navigation grid, path graph and global routes (umh_map_builder products)

Per map version, `umh_map_build.py products` turns the multi-session UMH map into what the planners use: 2.5D
elevation tiles, a traversability layer (geometry + an experimental surface class), a whole-map global costmap for
move_base_flex, the navigation grid (how sure it is that the robot can drive each cell: what the global planner uses) and
a path graph (centerlines of the walkable paved network: the baseline planner) with a minimal global route planner.
Everything is plain Python 3.8 / 3.12 (numpy, scipy, PyYAML, Pillow, matplotlib for renders) and ROS-free; the
algorithms (`elevation.py`, `traversability.py`, `navgrid.py`, `pathgraph.py`, `routing.py`) know nothing about map versions, so the
same code runs online on a rolling window of live scans ([Online use](#online-use)).

## Usage

```bash
B=umh_map_builder/scripts/umh_map_build.py
python $B products --map-root <map_root> [<version>] \
    [--config umh_map_builder/config/products.yaml]      # default LATEST; 3-5 min, ~2.3 GB RSS for the campus
python $B products --map-root <map_root> <version> --graph-only   # only the path graph (+ web map) from the existing tiles (20-40 s)
python $B products --map-root <map_root> <version> --navgrid-only # only the navigation grid (+ web map) from the existing tiles (~2 min)
python $B products --map-root <map_root> <version> --web-only     # only products/web (the GUI's map)
python $B add --map-root <map_root> <session> --products          # build / add can chain the products of the new version

R=umh_map_builder/scripts/umh_route.py
python $R --map-root <map_root> --from=-215,0 --to=180,-100 --out route.json --geojson route.geojson --render r.png
python $R --map-root <map_root> --from-latlon=38.27690,-0.69250 --to-latlon=38.27580,-0.68820 --driven-only
```
Use the `=` form for negative coordinates. `--via=X,Y` (repeatable) adds intermediate points; `--version` picks a
version other than LATEST, `--graph` a `path_graph.yaml` elsewhere, `--config` routing parameters
(`routing.ROUTE_DEFAULTS`). The builder uses `OMP_NUM_THREADS=2` unless set; run heavy builds at low priority (`nice -n 19`).

## Outputs (`<version>/products/`, regenerated atomically; the builder's own files are untouched)

| path | content |
|---|---|
| `manifest.yaml` | format `umh_map_products/1`, all parameters, grid, layer semantics, summary (driven-cell check, classes, graph), timings, peak RSS, sizes |
| `report.md` | the summary tables |
| `elevation/index.yaml`, `elev_<ix>_<iy>.npz` | elevation layers per 50 m tile (same tiling as `tiles/`) |
| `traversability/index.yaml`, `trav_<ix>_<iy>.npz` | traversability layers per tile |
| `costmap/global_costmap.png` + `.yaml` | whole map, map_server `mode: raw` (values below) |
| `costmap/global_occupancy.png` + `.yaml` | trinary fallback (black lethal, white traversable, gray 205 unknown) |
| `navgrid/navgrid.npz` + `.yaml` | [navigation grid](#navigation-grid-navgridpy): confidence, kind, clearance and free width of every cell of the map |
| `path_graph/path_graph.geojson` | WGS84 lon/lat (RFC 7946) edges (LineString) + nodes (Point) with all attributes; foreign member `umh_path_graph` holds version, georef, sessions |
| `path_graph/path_graph.yaml` | the same in the map frame (`edges[].points` = [x, y, z] along the centerline from u to v) for ROS |
| `cover.geojson`, `zones.yaml` | with `cover.enable`: covered / interior areas (polygons, lon/lat) and the fine-map zones (map frame: covered areas + annotated `home` / `handover` / `puerta` points; read by the session logger and lidar_localization) |
| `driven_conflicts.json` / `.png` | with `conflicts.enable`: driven edges whose swept path (centerline +- 0.335 m) holds lethal cells (graph and costmap disagree) |
| `web/` | the navigation GUI's map (`webmap.py`, [nav_gui.md](nav_gui.md)): XYZ tiles z16-19 `base/` (map view), `trav/` (classes) and `conf/` (confidence, green -> yellow -> red), `path_graph.geojson` (edges simplified to 0.1 m), `osm.geojson` (offline OSM layer from `<map_root>/cache/osm_overpass.json`: buildings, footways with their coverage by the navigation grid, [building goals](#building-goals)), `perimeter.geojson` (limits of the campus), `meta.json`; v0002: 1.1 MB, 7 s; rebuilt alone with `products --web-only` |
| `top_traversability.png`, `top_elevation.png` | renders |

Tiles are `numpy.savez_compressed` archives; arrays are (250, 250) at 0.2 m, row j = y (north), column i = x (east),
cell (i, j) of tile (ix, iy) covers [50 ix + 0.2 i, +0.2) x [50 iy + 0.2 j, +0.2) in the `map` frame (nav_msgs/
OccupancyGrid order). `products.read_layers(vdir, "traversability", ["cls", "cost"], lo, hi)` mosaics any box.

**Elevation layers** (`ground_z` float32, heights above ground float16, counts uint16):
`ground_z` (NaN unknown), `ground_src` (0 unknown, 1 observed, 2 filled <= 1 m from observed ground, 3 robot
footprint without mapped ground), `obstacle_h` (highest point in the body band above the ground), `overhang_h`
(lowest point above the body band: canopy, ceilings, lintels), `top_h`, `n_ground` / `n_obstacle` / `n_overhang`
(raw points), `nv_obstacle` (voxels), `obs` (sum of the voxels' range-image observations: confidence), `sessions`
(max sessions per voxel), `refl` / `intensity` (mean of the ground-band voxels), `driven` (number of sessions whose
footprint covered the cell). Versions whose sessions carry the close-range surface stream add `refl_close` (median
range-normalized reflectivity at 2.5-6 m), `tex_close` (median ring texture, m), `z_close` (ground height, m) and
`n_close` (observations).

**Traversability layers**: `cls` (0 unknown, 1 free, 2 costly, 3 lethal), `reasons` (bits: 1 obstacle, 2 step,
4 slope, 8 rough, 16 non-paved, 32 no ground, 64 soft slope, 128 soft rough, 256 surface uncertain, 512 low
observations, 1024 driven, 4096 semi-static, 8192 surface decided by the close-range rule; 2048 is the live layer's
drop mark), `cover` (with `cover.enable`: 0 exterior, 1 covered, 2 interior), `cost` (0..99 cost, 100 lethal, 255
unknown), `surface` (0 unknown, 1 paved, 2 unpaved, 3 uncertain), `slope_deg`, `rough_m`, `step_m`, `step2_m`,
`drop_m`, `clearance_m` (distance to the nearest lethal cell, capped at 10 m).

**Global costmap semantics** (`global_costmap.yaml`: `mode: raw`, origin = lower-left corner of the map grid):
pixel = OccupancyGrid value: **100 lethal** (obstacle, step, drop, slope > 15 deg, roughness, non-paved surface),
**255 -> -1 unknown** (no ground evidence: never observed, or only overhang above), **0..99 traversable with cost**
(slope / roughness above the soft limits, uncertain surface +30, not yet driven +5). Inscribed / inflated costs are
NOT baked in: the costmap_2d inflation layer computes them from the lethal cells with the robot footprint. Static
layer settings for move_base_flex's global costmap:

```yaml
static_layer: {map_topic: /nav/route_manager/global_costmap, trinary_costmap: false, lethal_cost_threshold: 100,
               track_unknown_space: true, unknown_cost_value: 255, use_maximum: true}
inflation_layer: {inflation_radius: 0.9, cost_scaling_factor: 5.0}
footprint: [[-0.495, -0.335], [-0.495, 0.335], [0.495, 0.335], [0.495, -0.335]]   # inscribed 0.335 m
# planner: allow_unknown: false (unknown = never observed, not free)
```
`trinary_costmap: false` maps value v to cost v * 254 / 100 (lethal 254, 99 -> 251, just below INSCRIBED 253);
map_server needs `mode: raw` (Noetic >= 1.16) to pass the values unchanged. The costmap resolution is the products'
0.2 m (let the static layer set the global costmap size / resolution).

## Design

### Inputs and why the voxel tiles

The products use only the version's own outputs: the 0.2 m voxel tiles (centroid z, mean reflectivity / intensity,
`count` raw points, `observations` range-image hits, `sessions`), the corrected `base_link` trajectories and, for
versions whose sessions carry the surface stream, the close-range surface cells of `<version>/surface/`. This keeps
them reproducible from a version folder (also on the robot) and inherits the builder's dynamic-object removal (the
operator walking next to the robot, passers-by). The full session scans (per-observation range) would add closer-range
ground detail; they are not used ([Open issues](#open-issues)).

### Grid: 0.2 m

The voxel tiles hold one centroid per 0.2 m voxel (and the sessions store 0.2 m voxels too), so a 0.1 m grid would
leave ~3 of 4 cells empty; the mapped ground carries ~+-5 cm of layering (below) that no finer grid removes; the
localization error is ~7 cm median / 0.15 m p95; a curb (>= 0.08 m) is a jump between neighboring 0.2 m cells.
0.2 m keeps the campus at 3000 x 1500 cells (whole-map arrays of a few MB per layer).

### Elevation (`elevation.elevation_layers`)

Per cell, the points (voxel centroids) sorted by z. Findings on the UMH map that shaped the method:
1. **Ghost layers below the ground.** Keyframes with small attitude errors put distant ground 0.1-0.6 m too low;
   these voxels are rarely re-observed. The lowest point per cell gives a ground with 1 m-spaced stripes (one per
   keyframe): 39 % of the cells under the trajectories had a > 0.08 m step to a neighbor.
2. **The 0.2 m voxel grid splits a surface** that crosses a voxel boundary into two centroids 0.05-0.1 m apart.
3. **Mirror images under polished indoor floors**: the walls and ceiling reflected by the floor appear 0.5-2.6 m below
   it, well supported (static, re-observed); the real floor returns are sparse at grazing angles.

Hence: candidate levels per cell = every point with its *support* (sum of `observations + 1` within [z, z + 0.16 m])
and its *level* (count-weighted mean of the points in that window, which merges split surfaces). The ground is
**traced from the robot's own footprint**: the cells under the corrected trajectories (footprint shrunk 0.1 m) get a
*hint* = base_link z - 0.132 m (URDF) + an offset measured per run (median difference to the best-supported level
within +-0.15 m: +0.056..0.060 m on v0001 / v0002, that is the mapped ground is ~7.4 cm below base_link). A hinted cell
takes its best-supported level within 0.12 m of the hint, else the hint. Then ring by ring each cell next to traced
ones takes, among its levels within 0.30 / 0.40 / 0.50 m of the mean ground of its traced neighbors at 1 / 2 / 3
cells, the best supported one. Mirror images, canopy, roofs and wall tops are never continuous with the ground and are
not taken; ghost layers within the tolerance lose on support. A 3x3 median smooths the levels (edges preserved), holes
are filled from the neighbors up to 1 m (under walls and trunks; footprint cells take the filled value when it agrees
with the hint). Without hints (generic use) the lowest level with >= 50 % of the cell's best support is used, with a
neighborhood-median low-outlier test and a non-ground test against the 2 m minimum envelope.

Every point then gets its height above the cell's ground h: ground band |h| <= 0.10 m, **body band**
0.10 < h <= 1.25 m (robot height 1.00 m: Ouster housing top, + 0.25 m margin) = obstacles, above = **overhang**
(palm crowns, tree canopy, roofs, door lintels): stored as `overhang_h` (the clearance) and never an obstacle at ground
level. A trunk is body-band points from the ground up, so its cells are obstacles while the ground under the crown
next to it stays free.

### Traversability (`traversability.classify`)

| test | default | why |
|---|---|---|
| obstacle | `obstacle_h` >= 0.15 m with >= 2 raw points, and >= 2 voxels or >= 0.25 m | the mapped ground is ~+-5-8 cm thick; one lone voxel just above it is mostly that layering |
| step | k-th largest \|dz\| to the 8 neighbors > 0.08 m (k = 2), or 3rd largest within 0.4 m > 0.12 m | Husky wheel radius 0.165 m: 0.08 m is a conservative climbable edge; 0.12 m over 0.4 m catches curbs smeared over two cells while a 15 deg ramp (0.107 m / 0.4 m) passes; k > 1 ignores a single noisy / pitted cell (a straight curb has 3 cells across) |
| slope | 1 m plane fit (5x5 observed cells): cost from 8 deg, lethal > 15 deg | accessibility ramps are <= 8-10 % (4.6-5.7 deg); 15 deg leaves margin for the high Ouster mount, skid steering on side slopes and the estimate noise |
| roughness | RMS residual to that plane: cost from 0.03 m, lethal > 0.08 m | paving 0.005-0.015 m on these maps |
| unknown | no ground within 1 cell of observed ground and no obstacle | never "free" |

Drops (downward jumps) are steps in this static map (both directions are driven); `drop_m` keeps the downward
jump for an online negative-obstacle test.

**False steps** (`step_close_enable`, default true). Two things read as steps on and beside driven paths: the 0.2 m
voxels layer the ground by +-5-8 cm, and a ramp near 15 deg rises more than 0.12 m across the window's diagonal. The
sessions' surface stream also carries the ground height seen at 2.5-6 m (`z_close`: within +-3 cm of the robot's own
ground plane on the driven cells). Where it covers a cell (>= 3 observations) and at least 75 % of its 5x5 window, and
both step tests on it, with the local slope removed, stay within 0.05 m and 0.075 m, the voxel step is cleared. The local
slope is the median height difference between neighboring cells over 1.8 m: every cell of a ramp has it, while a curb is
one row of differences and does not move the median. The stream never adds a step: people are removed from the voxels
but not from it. Cells without it keep the voxel test.

**False slopes** (`slope_close_enable`, default true). Where the voxel map lacks the well-observed level of the
ground, the trace takes the sparse ghost voxels 0.1-0.2 m below it (distant ground seen with small attitude errors),
and that patchwork reads as slope and roughness on flat paving beside the paths. The close-range ground lowers both:
where it covers the cell (>= 3 observations) and at least 75 % of the 5x5 window, the plane fitted to `z_close` over
the same window replaces the voxel plane's slope or roughness when it is smaller. It never raises them, nor gives a
value where the voxel fit has none. On cells with >= 8 observations the surface layer uses the lowered roughness too;
there the close-range rule's texture and reflectivity tests still catch grass and soil.

### Surface (`traversability.surface_layer`)

The robot must never drive on grass / soil / gravel even where flat. The voxel-mean reflectivity of the map tiles does
not separate them (driven cells p5-p95 1.4-12.5 against OSM garden interiors 3-19; it mixes observation ranges), so
the base rule is **local**: *paved* = ground connected to the cells the robot drove on (online: its own footprint)
through cells that are geometrically free, smooth (1 m roughness <= 0.025 m), uncluttered (<= 25 % obstacle cells in
the 1 m window: plants) and whose smoothed reflectivity (5x5 mean) stays within max(1.5, 25 %) of the paved reference
carried from the driven cells (material edges stop it; the reference is not updated while growing), up to 25 m from
the driven cells. *Unpaved* = rough (> 0.04 m) or cluttered (> 40 %) ground; *uncertain* = the rest. Unpaved is lethal
(`nonpaved_lethal`); uncertain costs +30 (or lethal with `uncertain_surface_lethal: true`).

**Close-range rule** (`surface_close_enable`, default true). Sessions recorded with the surface stream carry per
0.2 m ground cell the median range-normalized Ouster reflectivity and ring texture seen at 2.5-6 m
(`map_session_logger.surface`); the builder refits the range curve g(r) per session on its driven cells
(`surface_map.py`) and writes `<version>/surface/`; the products rasterize them (`refl_close`, `tex_close`,
`z_close`, `n_close`). Where a cell has >= 8 observations the absolute tests come first: texture > 3 mm or reflectivity > 10.5
-> unpaved (never grown into; an unpaved cell needs >= 3 unpaved cells in its 3x3 window, so isolated flags such as
paving joints or people are left out); <= 8.5 and smooth -> paved-eligible (joins the growth without the contrast
test, still within the geometric limits); 8.5-10.5 (bare soil or bright paving: not separable by the LiDAR) -> joins
only if its `refl_close` is within the tolerance of the close-range paved reference carried from the driven cells.
Cells without close data keep the base rule. `surface_close_absolute_only` (the live layer) applies only the absolute
unpaved tests. Gravel / sand / wet ground untested. **No close-range unpaved inside buildings**
(`surface_close_unpaved_max_cover`, default 1): cells of the cover layer's class *interior* that the absolute tests
would make unpaved are left to the base rule (paved-like close evidence still counts there). Indoors the texture test
fires on things that are not ground cover: on v0005's lab corridor a 0.4 m strip along the corridor had 3-5 mm texture
in both sessions, where the fine voxels also hold sparse body-height returns (for example the operator walking beside
the robot), which narrowed the corridor to 1.1 m; 21 % of the interior cells within 2 m of the paths exceeded 3 mm
against 2.4 % outdoors, lawns included. The products compute the cover layer per processing block for this (identical
to the whole-map layer on v0002 / v0005); 2 restores the unpaved tests everywhere, and without a cover layer
(`classify(cover=None)`, the live window) they apply everywhere.

### Covered / indoor layer (`covered.py`, `cover.enable`, default true)

Per cell a roof / ceiling is an overhang lower than 4.5 m that is thin (top_h - overhang_h <= 0.6 m: tree crowns are
meters thick), flat (1 m plane-fit RMS of the overhang surface <= 0.10 m) and continuous (>= 50 % of the 2.2 m
window); the mask is closed, holes <= 12 m² filled (the ceiling right above the path is seen only from afar), pieces
< 4 m² dropped and grown 1 m into cells with any low overhang (near walls the wall points above the body band make
the roof look thick). Covered cells with >= 12 of 16 rays hitting >= 1 m structure within 8 m are **interior**, the
rest **cubierto** (arcades, porches). Products: the `cover` layer, edge attributes `cover_class` (interior /
cubierto / exterior: majority of the centerline), `covered_frac`, `interior_frac`, `cover.geojson` (also copied to
`web/`, `meta.json` key `cover`: a subtle GUI overlay) and `zones.yaml` (fine-map zones: covered areas of >= 20 m²
buffered 1 m + circles of 10 / 8 / 6 m around the annotated `home` / `handover` / `puerta` points re-projected onto
the version). The builder can also down-weight GNSS fixes under roofs (`graph.gnss_covered_inflate` /
`gnss_covered_ignore`, default off) with the keyframe-level detector `map_session_logger.keyframes.covered_fraction`
(range image: flat overhead surface in the informative azimuth sectors; conservative: half of the covered keyframes
reach 0.5).

### Driven cells as free-space evidence (`driven_semistatic`, default true)

A cell that some session's footprint covered had the robot body in it: if it is lethal only for obstacle points
(another session's object: a parked bike, a sign), it becomes **semi-static** (costly +50, reason 4096, not lethal;
the live layer decides). `driven_semistatic_steps` extends it to cells lethal only for steps (the wheels crossed
them: door thresholds, ground-layer artifacts on driven paths). `conflicts.enable` (default true) writes
`driven_conflicts.json` / `.png`: every driven edge whose swept path (centerline +- 0.335 m) holds lethal cells,
with reasons and positions.

### Navigation grid (`navgrid.py`)

One array per layer for the whole map (uint8, row 0 = south, the 0.2 m cells of the tiles), plus `x0`, `y0`, `res`:

| layer | meaning |
|---|---|
| `conf` | 0: the robot does not use the cell (lethal, unknown, it does not fit, or outside the campus); 1-100: confidence that it can drive with its **centre** there; 100: it drove it |
| `kind` | 0 none, 1 driven, 2 known (beside the driven ground, the same ground), 3 seen (never driven, looks like the driven ground), 4 doubtful |
| `clear` | distance to the nearest non-traversable cell, dm. Non-traversable = lethal or unknown, and no pass drove it |
| `width` | diameter of the largest free disc that contains the cell, dm. Exact up to 2 m; in a wall much thinner than the opening the disc comes out of it, so a thin door reads wider than it is |

`navgrid.yaml` holds the two thresholds: a cell with `conf` >= `known_min` (60) needs no permission; below `use_min` (36)
the robot never goes; in between it needs the operator's permission for seen, never driven paths (`allow_inferred`).

**Driven ground.** The cells under the robot's footprint in some pass, where its centre fits (0.385 m to the nearest
non-traversable cell), and always the cells its centre went over, also where the classifier says lethal. The passes are
followed in time: a session that starts within 30 s and 6 m of the end of the previous one (a restart of the odometry) is
the same drive, so the driven ground has no gap there.

**Confidence** = 100 x *looks* x (`seen_level` + (1 - `seen_level`) x *near*):

- *near* falls with the distance to the driven ground, measured along the ground, to 1/e in 5 m. A metre across a change
  of reflectivity, texture or height counts as up to 21, so it falls within a metre there. The limits of a change are
  the 95 % of the driven ground (nothing below) and the median edge of a lawn or a bed (full).
- *looks* is the evidence that the ground is of the kind the robot drives on. It adds log-odds: the LiDAR's (with
  close-range data: texture, reflectivity, steps and roughness; elsewhere the reflectivity and slope of the voxels,
  which say little), being near, and what the orthophoto and OpenStreetMap say. It does not depend on the distance, so
  a path that was seen and never driven keeps its confidence however far it goes, at most 100 x `seen_level` = 55.
- The weakest ground on the way caps what lies beyond it, and nothing spreads through lethal or unknown cells. Hence the
  cells above any threshold are always joined to the driven ground.
- The confidence of a cell is that of the worst ground under the robot's body.

Indoors (cover class *interior*) reflectivity and texture do not count, as in the surface rule
(`traversability.no_surface_test`).

**Orthophoto and OpenStreetMap** (`aerial.py`, optional: `<map_root>/cache/reference` and the OSM cache; without them the
grid is built from the LiDAR alone). Far from the passes the LiDAR does not tell a path from a lawn or bare soil; the
photo and OSM do. The photo is classified by a logistic regression (colour, texture and surroundings, 15 features and
their products) that is fitted at every build to the map's own ground: the driven cells against the lawns and beds seen
from close by and the OSM gardens. It says nothing under crowns and roofs or in the shadow. OSM gives footways, service roads
and paved areas (full evidence within 1.5 m of the line, none from 3.5 m), gardens and grass, and stairs. As OSM is often
drawn on the photo, the two are one source: the pair of classes is looked up in a table of shares of path (`table`),
measured on ground whose nature was known. They move the confidence of ground that is geometrically fine, and only that:
they never open an obstacle or unknown ground and never lift a cell over `known_min`. Each source has its own offset
against the map (`photo_shift_m`, `osm_shift_m`), because public references differ by about a metre.

**Limits of the campus** (`perimeter_limit`, default true). With `<map_root>/cache/reference/perimeter.geojson` (ETRS89)
`conf` is 0 outside the polygon and within 1.5 m of it (`perimeter_margin_m`), driven ground included; `kind` stays 1
where the robot drove. Without the file there is no limit; `navgrid.yaml` says which (`perimeter`).

#### Building goals

`osm.geojson` gives every named building a `goal`: the ground nearest to its outline that the robot reaches without
permission, if it is within 40 m (`goal_max_m`), else the nearest ground it reaches over seen paths
(`allow_inferred: true`). A few metres more are accepted for 1 m of clearance and better confidence.

### Path graph (`pathgraph.build_graph`)

The graph is the baseline planner (`planner: graph`); the grid above replaces it.

1. walkable = known, non-lethal ground that is paved (or driven), plus every driven cell (trusted even where the
   classifier disagrees: edges carry `conflict_frac`); closing, holes <= 2 m² filled, components without a driven
   cell or < 20 m² dropped;
2. **configuration space**: cells whose distance to the non-walkable ones is >= robot half width + 0.05 m (0.385 m),
   plus the driven centerlines (doors the robot passed with centimeters to spare; `force_track: narrow` forces them
   only where lethal structure is within 0.6 m of the track, that is doors and gaps; default `all`); holes <= 8 m²
   (inflated trees, planters) are filled so they do not split centerlines, except those within 2 m of a driven
   centerline (the centerline must not cross the obstacle the robot drove around); Zhang-Suen thinning; node zones =
   skeleton cells with crossing number >= 3, one neighbor or >= 4 neighbors, grown by one cell; edges = the
   8-connected components of the remaining cells, ordered by a shortest path inside each component (walking them cell
   by cell would lose the 2-cell staircases that thinning leaves next to junctions and split the graph);
3. dead ends < 8 m pruned (unless their tip was driven), degree-2 nodes merged, inferred edges with p10 width < 0.91 m
   (robot + 2 x 0.12 m) dropped unless they are the only link between two parts of the network, components without a
   driven edge dropped;
4. a session *drove* a centerline cell if its trajectory passes within max(1.2 m, local half width); edges are split
   at the transitions between driven and not-driven runs (>= 3 m), so a half-driven corridor becomes a driven edge
   (trusted backbone) plus an inferred extension. In a wide area the centerline can run meters from the track, so a
   short link between two driven edges can stay under 60 % although the robot drove across it: a chain of not-driven
   edges of <= 20 m and p10 width >= 0.91 m between two driven edges is driven if a stretch of one session's track
   passes from one to the other within 6 m of the chain, with only walkable cells on the straight line to it (the same
   open area), and comes within 6 m of every chain cell (`bridge_max_m`, `bridge_offset_m`). A link with an object under
   the robot body (an obstacle, step, slope or rough cell that no footprint covered, within 0.335 m of its centerline)
   stays inferred: the robot passed beside it;
5. **detours around what the filled holes hide** (`detour_enable`): filling keeps a bin or a tree from splitting a
   centerline but leaves it on top of the object. The stretches where the robot does not fit (0.385 m to non-walkable
   cells and to the lethal cells of filled holes; driven tracks always fit) are replaced by the cheapest way around:
   gaps >= 0.77 m, clearance up to 1 m, driven cells preferred, at most 4 m longer. The straight lines where the pixel
   chain jumps (junctions, merged nodes) are checked too. A junction without room moves up to 2 m, to the nearest driven
   cell, the nearest free cell or the first free cell of its driven edges, with 1 m of clearance if possible and only
   where all its driven edges can follow it. The number of nodes and edges and the sessions that drove them do not change;
   the widths of a detour count the object. Not filling those holes instead adds a loop around each object (v0006: 709 ->
   1324 edges). On v0006 the edges whose centerline crosses an object >= 0.3 m high go from 39 to 5 (driven) and from 48
   to 28 (inferred). Of 275 trips over driven edges, those that cross such an object go from 251 to 15, 0.7 m longer on
   average. 17 inferred edges that the planner refused (minimum width < 0.3 m: the centerline crossed a tree) are usable.
   On v0007 the check of the links (point 4), the jumps and the junctions take the driven edges with an object under the
   body from 35 to 11 and those where the route manager finds the way blocked from 22 to 5. Ten links (50 m) are no longer
   driven, and every place they reached stays within 6 m of a driven edge. What is left: passages as narrow as the
   robot, a line of steps whose way around is more than 4 m longer, two posts at a dead end, and one to three cells
   grazed in other edges;
6. attributes per edge: `length_m`, `width_min_m` / `width_p10_m` / `width_median_m` (2 x distance to non-walkable),
   `clearance_min_m` (distance to lethal), `slope_p95_deg`, `grade_max_pct` (ground z over 1 m), `surface` (paved /
   mixed / uncertain by paved fraction), `driven`, `inferred`, `sessions`, `session_names`, `conflict_frac`,
   `indoor_frac` (overhang < 4.5 m above: roofs, arcades), `overhead_min_m`; nodes: `degree`, `kind` (junction / end /
   node), position. Centerlines are smoothed (+-3 cells) and simplified (0.1 m).

### Route planner (`routing.RoutePlanner`, `scripts/umh_route.py`)

Start / goal (map xy or lat/lon via the graph's georef) are snapped to the nearest usable edge (<= 15 m) of the
network component holding most of the driven length; Dijkstra with cost = length x (1 + 1.0 [not driven] + 0.5
slope_p95 / 15 deg + 0.5 [p10 width < 1.5 m] + 4 [inferred and p10 width < 0.91 m] + 3 conflict fraction); inferred
edges with a minimum width < 0.3 m (a centerline across a filled obstacle) are never used; `driven_only` restricts to
driven edges. Output: a nav_msgs/Path-like dict (`header.frame_id: map`, poses every 0.25 m with yaw from a +-1 m
window, `corridor_width_m` per pose = the p10 width of the edge it lies on), lengths driven / inferred, and the graph
segments used; GeoJSON of the route for the frontend. On the robot, nav_bringup's route manager plans with it, shapes the
route and goes round, or stops before, the places with less than 0.95 m between obstacles, also on driven edges
([nav_bringup.md](nav_bringup.md), «Narrow places»).

### Online use

`elevation_layers(points, grid, ground_hint=footprint cells at the current pose)` and `classify(elev, res,
driven=footprint cells)` run unchanged on a rolling window: nav_bringup's live traversability layer
([nav_bringup.md](nav_bringup.md#live-traversability-layer-live_traversability_node-live_layerpy)) feeds them the
deskewed scans accumulated around the robot (24 x 24 m window), with the footprint swept along its recent path as the
ground hint (the robot stands on the ground) and the number of scans that hit a voxel as its support. People and other
moving objects stay obstacles there until the live layer's visibility test clears them. The base surface rule is off
online (ground cover is the static map's job); the close-range absolute tests are optional (`surface_close`).

## Validation (2026-11-30 day + night runs; maps v0001 = day, v0002 = day + night)

Everything below is reproducible with `umh_map_builder/tools/eval_products.py` on the products of v0001 and v0002.

**Driven cells must be traversable** (cells under the robot footprint 0.99 x 0.67 m along the corrected trajectories,
densified to 0.1 m; "core" = footprint shrunk 0.1 m, that is without the cells the trajectory error and the 0.2 m
rasterization put at the footprint edge). Blocked = lethal or unknown.

| version / session | cells | blocked full | blocked core | obstacle | step | slope | rough | unknown |
|---|---|---|---|---|---|---|---|---|
| v0002 day (KISS) | 25 825 | 2.12 % | 1.67 % | 0.24 % | 1.89 % | 0.43 % | 0.32 % | 0.04 % |
| v0002 night (FAST-LIO) | 20 797 | 1.13 % | 0.56 % | 0.30 % | 0.77 % | 0.27 % | 0.18 % | 0.18 % |
| **v0002 all** | 40 552 | **1.71 %** | **1.21 %** | 0.26 % | 1.41 % | 0.36 % | 0.26 % | 0.11 % |
| v0001 day | 25 830 | 3.04 % | 2.45 % | 0.39 % | 2.49 % | 0.37 % | 0.12 % | 0.22 % |

(Reason columns: full footprint, a cell can have several.) Where (clusters of blocked core cells): v0002 has 79
clusters, median 1 cell, p90 8, the largest 147 cells at (-102, 38) + 21 at (-95, 40): a stretch driven by the day run
only where the **map** holds two ground layers 0.3 m apart (vertical inconsistency between keyframes of one pass), seen
as steps; then (163, -43) 14 cells (threshold of the building entrance, obstacle + step), (90, -69) / (90, -65) 11 + 9
cells (the start / end hall: the robot turned within centimeters of columns, footprint corners), (181, -94) 8
(obstacle at a narrow passage). In v0001 the largest cluster (193 cells at (34, -35)) is the day run's KISS glitch
(t = 451-490 s, up to 0.5 m), which the night loop closures of v0002 corrected: it is gone in v0002. On all driven
cells of v0002, the method's choices compare with the alternatives as follows: the lowest point per cell gives 39 % of
the cells on the trajectories with a > 0.08 m step to a neighbor, the support-weighted ground level 1.7 %; tracing from
the footprint takes the unknown cells (mirror floors) from 5.6 % to 0 %; with an absolute-reflectivity surface rule
8.7 % are lethal, with the local surface rule 2.6 %, and with the two-voxel obstacle rule and robust step counts as
well 1.7 %.

**Known obstacles must be blocked** (v0002, whole map): cells with structure >= 0.5 m in the body band (walls,
building edges, trunks, columns, benches, parked objects): 88 992, **100 % lethal**; the subset under an overhang
(trunks below crowns, columns under roofs): 70 138, 100 % lethal; cells with only overhang above the ground (canopy,
roofs, lintels; 373 911): **0 % obstacle flags**, 75.7 % traversable (the rest is lethal for slope / step / surface
or unknown). Crops of `eval_products.py` (class map | hill-shaded ground + body-band obstacles | overhang height):

| spot (map box) | what it shows |
|---|---|
| `indoor_outdoor_door` (150..174, -52..-26) | covered walkway into the SE building: walls / planters lethal, the passage free under a 2-3 m roof (overhang, not obstacle) |
| `tree_lined_path` (3..27, -47..-23) | path between tree beds: crowns 3-8 m above the path are overhang, trunks / shrub beds lethal, ground under crowns next to the path costly (surface uncertain) |
| `curb_and_trunks` (-84..-60, -66..-42) | 12 m straight curb along the path (step band) and tree trunks |
| `curb_benches` (0..24, 26..46) | path on a hillside: vegetated embankments lethal (slope / step / rough), path free |
| `indoor_start_hall_columns` (85..101, -75..-59) | start / end hall: columns lethal under the ceiling, mirror floor handled |
| `ne_indoor_columns` (198..218, 28..50) | indoor arcade NE: columns and walls |

**v0001 compared with v0002** (cells within 15 m of the day keyframes, v0001 sampled through the day keyframes'
displacement between the versions: median 1.0 m, max 3.4 m of smooth GNSS reshaping): 924 149 cells, lethal /
not-lethal agreement 89.0 %; change rate 4.75 % within 3 m of the path, 9.8 % at 3-8 m, 15.1 % at 8-15 m (vegetation
and sparse far ground, plus what the night run added: 6.0 % lethal -> not lethal, 5.0 % the reverse); ground height
after the local vertical offset of the versions: median 1.6 cm, p90 7.9 cm; surface class agreement 76 %.

**Day and night reflectivity** (night un-mixed per 1 m block from v0001 = day only and v0002 = day + night, 9 652
blocks within 8 m of both runs): day median 5.67 (IQR 3.73-7.79), night 5.64 (3.54-7.27); Pearson r = 0.72, median
night / day ratio 0.96, median |difference| 1.0. The active LiDAR agrees day and night within the noise of the
un-mixing; the surface rule needs no day / night switch.

**Surface rule**: grown from the day run's cells, 84 % of the cells only the night run drove are paved (93 % of those
within 10 m of the day path), 1.0 % unpaved; grown from the night run, 41 % (95 % within 10 m; the day run went > 25 m
from any night path), 2.1 % unpaved. OSM `leisure=garden` interiors (eroded 1.6 m) within 15 m of the paths: 26 %
paved, 23 % unpaved, 51 % uncertain; OSM footway buffers: 44 % paved, 13 % unpaved, 42 % uncertain. OSM is a weak
reference here (29 % of the driven cells lie inside OSM garden polygons: paths drawn inside gardens, and the map / OSM
offset of a few meters), so 26 % is an upper bound of the leak into planting beds.

**Close-range rule, covered layer, semi-static cells.** The two sessions were regenerated with the surface stream
(identical keyframes) and the cells placed with v0002's own poses, so the comparison is on exactly the v0002 map; 78
hand-labeled patches are the ground truth (box majority):

| | close-range rule alone | with the close-range rule | base rule only |
|---|---|---|---|
| paved (42 boxes) | 42 / 42 | 40 / 42 | 35 / 42 |
| lawn (11) | 11 / 11 | **11 / 11** | 1 / 11 |
| soil (11) | 7 / 11 | 5 / 11 | 0 / 11 |
| planted bed (12) | 7 / 12 | 10 / 12 | 7 / 12 |
| gravel (2) | 1 / 2 | 1 / 2 | 0 / 2 |

- Driven cells: close data on 98.7 %, flagged 0.15 % (rough 0.09, band 0.06, vegetation 0), lethal 1.6 % with and
  without the rule (none for the surface). Within 10 m of the paths: paved +9.8 %, unpaved +28 %, uncertain -24 %.
- Per-session g(r) refits within 0.04 log of the logger's curve; day and night on 161 k common cells: reflectivity
  log-Pearson 0.92, night / day 0.98, texture 0.66, rule classes agree on 89 % (unpaved 93 %).
- Path graph: inferred centerlines on close-range unpaved cells 56 -> 30 m; walkable within 10 m of the paths +8.2 %
  (13.3 -> 14.4 k m²); driven length with p10 width < 1.5 m 29 % -> 18 %; heading change of the driven centerlines
  0.138 -> 0.130 rad/m; `force_track: narrow` changes nothing (the zigzags come from the walkable strip and from
  medial axes around tree pits in plazas, not from the forced track).
- False steps (`step_close_enable`, v0006) against a 5 cm ground built from all the raw scans of 25 stretches of 20 s of
  the 2026-12-04 day and night runs (90 k cells within 3 m of the path; people left out): no real edge (>= 0.08 m, three
  cells or more) loses all its lethal cells; lethal share of the cells on 0.08-0.10 m edges 86.4 -> 86.0 % (day) and
  80.2 -> 78.8 % (night), on 0.10-0.13 m edges 89.9 -> 89.9 % and 83.3 -> 81.7 %. Cells lethal only for a step:
  731 -> 149 driven, 1054 -> 453 within 1 m of them. The limits were chosen on these stretches. Replacing the voxel
  ground by `z_close` instead doubled the step cells beside the path (people).
- Covered layer: the lab corridor (first 55 m of both runs) 90-91 % covered by length, 99-100 % after the lab room;
  0 % of the tree-canopy cells; 16 edges cubierto, 2 interior.
- Semi-static: driven cells blocked 1.71 % -> 1.54 % (obstacles) -> 0.60 % (+ steps); driven edges with lethal cells
  in their swept path 37 (471 cells); the remaining ones are graph-geometry cases (centerline not on the track).
- No close-range unpaved indoors (`surface_close_unpaved_max_cover: 1`): hand boxes unchanged on the regenerated
  v0002 (the table above); v0005: 934 interior cells lethal -> traversable and 1226 costly -> free, none the other way;
  outside buildings only 73 cells uncertain -> paved (growth through doors); driven cells blocked, graph and driven
  conflicts unchanged (the lab corridor edge still sweeps the obstacle cells beside the track). Leaving all interior
  cells to the base rule (no close data at all) lost an indoor paved hand box (39 / 42) and turned 4147 indoor cells
  costly, hence only the unpaved decision is dropped.

**Path graph**

| | v0001 | v0002 |
|---|---|---|
| nodes / junctions / ends | 148 / 110 / 33 | 176 / 121 / 37 |
| edges (driven) | 188 (103) | 221 (121) |
| length driven / inferred | 1457 / 912 m | 1687 / 1223 m |
| components | 1 | 1 |
| trajectory points within 1 / 2 / 3 m of a driven edge | 75 / 95 / 99 % | day 67 / 91 / 97 %, night 63 / 89 / 96 % |
| p10 width driven edges p5 / median / p95 | 0.72 / 3.8 / 7.6 m | 1.0 / 4.2 / 10.5 m |
| driven edges with p10 width < 0.91 m | 6 | 3 |
| junction -> nearest OSM way, median / p90 | 2.9 / 9.8 m | 3.6 / 15.1 m |
| driven centerline -> OSM way, median / p90 | 3.0 / 25 m | 3.0 / 22 m |
| edges with > 5 % lethal cells (driven-trusted) | 24 | 24 |

Driven centerlines sit ~3 m (median) from the OSM ways: the map's georeference rests on GNSS without RTK (the map frame
is anchored to v0001's GNSS solution, a few meters) and OSM's own accuracy; p90 values include the robot's paths that
OSM does not have (indoor corridors, plazas). Render: `products/top_traversability.png`.

**Routes** (the same pairs on both versions, all found):

| route (map xy) | v0002 length (driven / inferred) | corridor min / median | v0001 length |
|---|---|---|---|
| west_to_se (-215, 5) -> (100, -110) | 687 m (673 / 9) | 0.60 / 3.0 m | 726 m |
| north_path (-140, 40) -> (60, 40) | 250 m (236 / 9) | 0.93 / 1.24 m | 242 m |
| plaza_east (165, -30) -> (230, 0) | 120 m (112 / 2) | 1.0 / 8.7 m | 103 m |
| sw_park (-200, -95) -> (-50, -60) | 181 m (169 / 0) | 0.60 / 3.0 m | 234 m |
| ne_to_centre (150, 90) -> (20, -35) | 441 m (412 / 27) | 0.93 / 4.9 m | 425 m |
| into_se_building (120, -20) -> (170, -80) | 118 m (104 / 11) | 1.8 / 3.7 m | 123 m |

CLI: `--from-latlon=38.276785,-0.692627 --to-latlon=38.275750,-0.689039` gives the west_to_se route (697 m) in 3.8 s
including loading; `--driven-only` 700 m with 0 m inferred; `--via` chains legs. Corridor 0.60 m = the
configuration-space minimum (passages the robot drove with a few cm to spare: doors, columns).

**Runtime, memory, sizes** (development PC, 2 threads): v0002 232 s (elevation 135 s, traversability 63 s, graph
24 s), peak RSS 2.3 GB; v0001 191 s, 2.2 GB; `--graph-only` 20-40 s. Sizes (v0002): elevation 17.5 MB,
traversability 16.9 MB (58 tiles each), costmap 0.68 MB, path graph 0.33 MB (GeoJSON 179 kB, YAML 148 kB); 42 MB per
version in total (the voxel tiles are 159 MB). Unit tests: 13 product tests (< 1 s) and 13 surface / cover tests,
Python 3.8 and 3.12.

## Files

| path | |
|---|---|
| `umh_map_builder/src/umh_map_builder/elevation.py` | grid, elevation layers, ground tracing |
| `.../traversability.py` | slope / step / roughness, surface layer (local + close-range rule), semi-static driven cells, classes and costs, footprint sweeps |
| `.../surface_map.py` | close-range surface cells of a version (`surface/`: per-session g(r) refit, map frame) and their rasterization |
| `.../covered.py` | covered / interior layer, edge cover classes, cover GeoJSON, fine-map zones |
| `.../navgrid.py` | navigation grid: passes, evidence, confidence, free width, files |
| `.../aerial.py` | orthophoto classifier, OSM layer and their joint table; limits of the campus |
| `.../pathgraph.py` | walkable mask, thinning, graph extraction, attributes, GeoJSON / YAML export and load |
| `.../routing.py` | route planner (errors: `RouteError` with code `snap` / `disconnected`) |
| `.../annotations.py` | map annotations (`<map_root>/annotations/pois.json`: GUI marked points with keyframe anchors, re-projection onto other versions, merge of robot / PC copies; `test/test_annotations.py`) |
| `.../products.py` | map-version driver: tiles in, blocks, product tiles, costmap, graph, renders, manifest |
| `umh_map_builder/scripts/umh_map_build.py products`, `scripts/umh_route.py` | CLIs |
| `umh_map_builder/config/products.yaml` | parameters (defaults, documented) |
| `umh_map_builder/tools/eval_products.py` | DEV: validation ([Validation](#validation-2026-11-30-day--night-runs-maps-v0001--day-v0002--day--night)) |
| `umh_map_builder/tools/osm_overpass.py` | one Overpass query for the map's bounding box (ways + `entrance` nodes), cached JSON (web products' OSM layer, sanity overlays) |
| `umh_map_builder/test/test_products.py`, `test/terrain_scenes.py` | 16 unit tests on synthetic scenes (curb, ramps 8 / 20 deg, wall + door lintel, tree with canopy, bench, grass, T-junction, mirror floor, centerline around a bin, links the track crossed off the centerline (short ones and across a plaza), exports) |
| `umh_map_builder/test/test_surface_cover.py` | 22 tests: close-range rule (lawn / bed / bright paving, the base rule's leak, absolute-only), false slopes on a ghost voxel layer (cleared; a real ramp kept, never raised, lawn not paved), indoor corridor with a textured floor strip (interior: base rule there, paved-like close evidence kept; `surface_close_unpaved_max_cover: 2` / no cover / cubierto keep the unpaved tests; driven cells never surface-lethal), rasterization, semi-static on a two-session scene + driven conflicts, covered corridor compared with canopy, zones / cover GeoJSON |

## Open issues

- **Map quality shows through.** The products are only as consistent as the map: the single-session stretch at
  (-102, 38) has two ground layers 0.3 m apart (false steps on the driven path), v0001's KISS glitch produced the
  same at (34, -35). A per-version check "driven cells blocked" (the table above, in `products/report.md`) flags
  such places; the builder could add a ground-consistency metric (two supported levels within 0.4 m in one cell).
- **Ground from the 0.2 m voxels.** The ground carries the voxels' +-5-8 cm layering (hence obstacle >= 0.15 m with
  two voxels, steps at 0.08 / 0.12 m). The close-range surface cues come from the sessions' surface stream; a finer
  ground (fine voxels in zones) is recorded but not used by the products.
- **Surface layer.** Without close-range data the rule is local only (it leaks into smooth planting beds of similar
  voxel-mean reflectivity: lawns 1 / 11 hand patches right) and says "uncertain" for paved areas never approached
  (> 25 m). The close-range rule separates lawns and beds where sessions carry the stream ([Validation](#validation-2026-11-30-day--night-runs-maps-v0001--day-v0002--day--night));
  bare soil and bright paving stay ambiguous for the LiDAR (5 / 11 soil patches), gravel / sand / wet ground are
  untested, one outing and one annotator. `uncertain_surface_lethal: true` remains the strict policy.
- **Inferred network quality** follows the surface layer: inferred edges reach into plazas and some planting beds
  (orange in the renders); routes prefer driven edges (x2 cost for inferred, x6 for tight inferred links). Inferred
  edges must be validated by driving them (the next session turns them into driven edges).
- **Thresholds near the limit**: doors / ramps with lips around 0.08-0.12 m appear as steps (the SE entrance at
  (163, -43)); the robot drove them. Decide per place (a per-edge allow list in the graph, or a smaller step test
  with a wheel-scale baseline once the ground is rebuilt from close-range scans).
- **Static map only**: people, parked bikes and doors in other states are whatever the sessions saw (dynamic removal
  as in the builder: a new fixed object enters with the second day that sees it); the local costmap (online layer) handles them. Glass walls / doors that return nothing are
  unknown, not obstacles.
- **Georeference**: GeoJSON lat/lon comes from the map's ENU origin (GNSS without RTK): a few meters against OSM;
  routes marked on an OSM frontend must be snapped to the graph (the planner does, <= 15 m).
- **Versions are not rigidly comparable**: v0002 moved parts of v0001 by up to 3.4 m (GNSS reshaping); routes stored
  in map coordinates of one version can be off by that much in another (store routes as graph edge sequences or
  lat/lon and re-snap).
- The route's corridor width is the edge's p10 width (2 x distance to non-walkable cells), not a per-pose width; tight
  junction regions can show short back-and-forth wiggles where the centerline passes a junction zone. The route manager
  shapes every route inside the walkable c-space and uses the real free space as its corridor
  (`nav_bringup/path_shape.py`, [nav_bringup.md](nav_bringup.md)); this planner's output is the unshaped graph route.
