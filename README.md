# Mobile Robot Target Finder

A MATLAB project in which a two-wheel differential-drive robot explores an unknown map on its own and finds three hidden targets using only the directions in which its camera sees them.

- **Sensors:** a laser scanner (270°) detects walls and obstacles, and a 1D camera (90°) detects the direction of targets.
- **Target localization:** the camera gives no distance, so each target's position is estimated where bearing lines observed from different positions intersect (triangulation).
- **End condition:** the run ends when all three targets are confirmed or there is nowhere left to explore. Hitting an obstacle is a failure.

## Quick Start

Open this folder as the current folder in MATLAB and run `main.m`.

```matlab
main
```

To change the map or options, edit `main.m` or run directly from the Command Window.

```matlab
cfg = default_config();
cfg.envId     = 4;      % map number in get_env.m (0-9)
cfg.draw      = true;   % false runs faster without drawing
cfg.drawEvery = 75;     % redraw every N steps (smaller is slower)
result = run_mission(cfg);
```

- When the run finishes, the Command Window shows the stop reason, the number of steps, the estimated target coordinates, and the error from the true positions.
- `시뮬 xxx s` is simulated time (steps × 0.1 s), and `실제 계산 xxx s` is the actual wall-clock time.
- The simulator adds noise, so results differ slightly between runs even with the same settings. To reproduce a run exactly, call `rng(0)` before running.

### Running All Maps at Once

```matlab
run_tests
```

Runs maps 0–9 in sequence without drawing, then prints a table of collisions, time, number of targets found, and mean error for each map.

## How It Works

The main loop in `run_mission.m` runs the following steps every step (0.1 s).

1. **Register targets as obstacles:** confirmed and candidate target positions are passed to the planner as `nav.known_obstacles` so that paths avoid them, since the laser cannot see targets.
2. **(Optional) Re-observation:** when `cfg.useReobs = true` and a candidate cannot be located because its bearing lines are nearly parallel, a viewpoint at a different angle is set as the goal.
3. **Global planning (`nav_plan`):** updates the occupancy grid map with the laser data, finds a path to the nearest frontier (boundary of unexplored space) with BFS, and passes the point 0.5 m ahead on the path as an intermediate goal.
4. **Local control (`nav_drive`):** selects a collision-free (v, ω) with DWA and converts it into wheel speeds.
5. **Spin in place:** every 4 m of travel, the robot turns a full circle in place so the camera can look in all directions.
6. **Simulator step:** the wheel speeds are sent to `update_robot_open` (or `update_robot`), which returns the new pose, laser scan, and camera image.
7. **Target observation (`tracker_update`):** when a target appears in the camera image, a bearing line in that direction is recorded.
8. **Target confirmation (`tracker_check`, every 25 steps):** target positions are estimated from bearing-line intersections, and a target is confirmed when it appears at the same place twice in a row.

## Files

| File | Role |
| --- | --- |
| `main.m` | Entry point. Sets the configuration and calls `run_mission` |
| `run_mission.m` | Main loop. Calls each module in order and collects the results and log |
| `default_config.m` | Shared settings (map number, drawing, robot specs, spin interval, option switches) |
| `run_tests.m` | Runs maps 0–9 in sequence and compares the results in a table |
| `get_env.m` | Ten test maps (walls, obstacles, true target positions) |
| `update_robot_open.p`, `update_robot.p` | Simulator (provided, not editable). `_open` uses the maps in `get_env.m`; `update_robot` uses the hidden demo map |
| **Exploration and driving** | |
| `nav_config.m` | Settings for the map, path planning, speed, and safety distances |
| `nav_init.m` | Creates the initial map and path state |
| `nav_plan.m` | Global planner: occupancy grid update, frontier selection, BFS path, dropping the goal when stuck |
| `nav_drive.m` | Local controller: DWA candidate evaluation, escape/follow modes when stuck, wheel speed conversion |
| `nav_read_sensors.m` | Extracts the pose and laser values from the simulator output |
| **Target finding** | |
| `tracker_init.m` | Creates the initial observation log and bearing-line grouping settings |
| `tracker_update.m` | Computes the target direction from the camera image, stores it as a bearing line, and groups consecutive lines that look at the same target |
| `estimate_targets.m` | Finds where bearing-line intersections cluster and computes target coordinates by least squares |
| `tracker_check.m` | Confirms a target when its estimate appears at the same place (within 0.5 m) twice in a row |
| `reobserve_step.m` | (Optional) Goes back to observe unconfirmed targets from a different angle |
| **Drawing** | |
| `draw_scene.m` | Draws the map, trajectory, laser, bearing lines, and estimated targets |
| `draw_nav.m` | Drawing function for the exploration and driving part only |

## Main Settings

### `default_config.m`

| Name | Default | Description |
| --- | --- | --- |
| `useOpen` | `true` | `true`: test on `get_env.m` maps / `false`: hidden demo map |
| `envId` | `1` | Map number in `get_env.m` |
| `maxSteps` | `inf` | Maximum number of steps |
| `draw`, `drawEvery` | `true`, `5` | Drawing on/off and redraw interval (75 in `main.m`) |
| `saveLog` | `false` | `true` saves the run log to a `.mat` file |
| `spinEvery`, `spinW` | `4` m, `1.5` rad/s | Distance between full spins and spin speed (set `spinEvery = inf` to turn off) |
| `targetObsRadius` | `0.0` m | Radius used to mark targets as obstacles |
| `useRayClip` | `false` | `true`: draw each bearing line only up to where the laser hits an obstacle |
| `useReobs` | `false` | `true`: re-observe candidates with nearly parallel bearing lines from a different angle |

- Bearing-line grouping is on by default. To turn it off, add `cfg.useRayGroup = false;`.

### `nav_config.m` (Exploration and Driving)

| Name | Default | Description |
| --- | --- | --- |
| `res` | `0.1` m | Size of one map grid cell |
| `inflate_margin` | `0.3` m | Distance paths keep from walls (retries with `inflate_margin_min` = 0.05 m if no path is found) |
| `replan_every` | `15` steps | Path replanning interval |
| `stuck_steps`, `stuck_move` | `60` steps, `0.15` m | Drops the current goal if the robot barely moves for this long |
| `lookahead` | `0.5` m | Distance ahead on the path used as the intermediate goal |
| `v_max`, `w_max` | `0.4` m/s, `1.5` rad/s | Maximum linear / angular speed |

- Values used only by `nav_drive.m` (1.5 s prediction horizon, 0.08 m minimum clearance, score weights, etc.) are stored as defaults in `drive_params` inside `nav_drive.m`. To change them without editing the file, add `cfg.drive.<name> = value;` to `nav_config.m`.
- Re-observation settings (`reobserve_step.m`) can be overridden the same way with `cfg.reobs.<name> = value;`.

## Test Maps (`get_env.m`)

| No. | Size | Description |
| --- | --- | --- |
| 0 | 10×10 | Course example (two rooms + a door) |
| 1 | 50×50 | Several rooms + doors (3 m wide) |
| 2 | 50×50 | Open space with scattered boxes |
| 3 | 50×50 | S-shaped corridor with many dead ends |
| 4 | 50×50 | Four rooms + narrow doors, targets against walls |
| 5 | 50×50 | Zigzag corridor + 2.5 m narrow passage |
| 6 | 50×50 | 18 small obstacles |
| 7 | 50×50 | Targets deep inside long dead-end bays |
| 8 | 50×50 | Two targets 2.5 m apart + a target inside a U shape |
| 9 | 50×50 | Open space with targets spread far apart |

On every map, the robot starts at (2, 5) facing +x.

## Reading the Figure

| Marker | Meaning |
| --- | --- |
| White / black / gray background | Free space / obstacle / unexplored (occupancy grid map) |
| Red rectangles | True walls and obstacles (for testing) |
| Black ✕ | True target positions (for testing) |
| Blue line, blue circle | Robot trajectory, current robot pose and heading |
| Orange dotted lines | Camera field of view (±45°) |
| Red dots | Current laser hit points |
| Cyan line, green star | Current path, current goal |
| Purple lines | Last 40 bearing lines |
| Magenta circle | Confirmed target |
| Green ✕ + coordinate label | Final estimated target position after the run |
