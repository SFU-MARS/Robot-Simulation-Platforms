# 02 Robot profile and unit conversion

Code: [`nav_core/robots/profile.py`](../nav_core/nav_core/robots/profile.py); configuration: [`robots/*.yaml`](../robots/)

Think of the robot profile as the shared contract between simulation, nominal controller and safety filter. Robot size, dynamics limits, sensor, control period and map resolution are all read from here, so that no module keeps its own copy of the parameters.

## 2.1 What a profile is

Each robot has one YAML file. Every parameter that changes the motion capability, the sensing range or the map scale should be read from the profile, not scattered over controllers or filters.

```yaml
# robots/burger.yaml
name: burger
status: ready                    # ready | placeholder
dynamics: dubins3d               # model name in FaST-BRT
phys:
  v: 0.1                         # m/s, constant forward speed
  w_max: 1.0                     # rad/s, turning radius v / w_max = 0.1 m
  track_width: 0.160             # m, wheel track (differential drive)
  wheel_v_max: 0.22              # m/s, per-wheel speed limit
footprint_radius: 0.124          # m, circle around the wheel-axle centre (the pose) enclosing the robot: the 14 cm base is centred 3.2 cm behind the axle, its rear corners are 0.1237 m from the axle centre
sensor:
  type: lidar2d                  # LDS-01
  range: 0.8                     # m, software cut-off (the hardware reaches 3.5 m)
  range_min: 0.12                # m, LDS-01 minimum range
  height: 0.17                   # m, scan plane above the floor
  fov: 6.283185307179586         # rad
  n_rays: 360
  rate_hz: 5.0                   # rate of the real LDS-01
ctrl_dt: 0.2                     # s, one scan per control period
map:
  origin: [-1.05, -1.05]         # m, lower-left corner of the map (walls inside the map)
  size: [2.1, 2.1]               # m
  resolution: 0.02               # m / cell → 105 × 105 cells
world: turtlebot3/turtlebot3_controls/hj_reach_target.world
base_value: fast-brt/results/v0/v0_dubins_3d_linear_alpha20_low.npz   # offline V0 (fetched by nav_core/scripts/fetch_v0.py)
```

Loading:

```python
from nav_core.robots import load_profile
p = load_profile("burger").require_ready()
```

`require_ready()` raises for a placeholder robot, so nothing runs on a pile of `null`s. The Crazyflie is a placeholder for now. The QBot (`dynamics: dubins4d`) is ready since 2026-11-23: its `phys` lists `v_min`, `v_max`, `a_max`, `w_max`; unit conversion gained speed and acceleration (`speed_to_model`, `accel_to_model`); `profile.model` is the robot model (`Dubins3D` / `Dubins4D` in `robots/dynamics.py`). See [15](15_qbot_dubins4d.md).

What `sensor.height` is for: in simulation, **only the collision boxes that cross the scan plane** are taken from the SDF world, so the floor and the goal sticker are filtered out automatically and the obstacles match what the LiDAR sees in Gazebo.

## 2.2 Unit conversion: physical ↔ model

The Dubins 3D model of FaST-BRT is **dimensionless**: `v = 1`, `|ω| ≤ 1`, so the turning radius is always 1.

For a real robot with speed `v` and turn-rate limit `w_max`:

```
1 model length unit = v / w_max metres   (exactly the turning radius)
1 model time unit   = 1 / w_max seconds
```

Burger (v = 0.1, w_max = 1.0): **1 unit = 0.1 m, 1 unit = 1.0 s**.

```python
U = p.units                      # Units(length=0.1, time=1.0)
U.pos_to_model([0.2, 0.4])       # -> [2.0, 4.0]
U.rate_to_model(0.5)             # rad/s -> rad / model time unit
```

All conversions live in `Units`. `SceneFilter` uses it to convert physical states / controls into the model units of `V₀`, and the filter output back into physical units; Dubins 4D also converts speed and acceleration (see [15](15_qbot_dubins4d.md)).

**Why dimensionless**: the same normalized dynamics can reuse the same `V₀`. This works directly only if the dynamics parameters scale together; switching from Dubins 3D to Dubins 4D, or changing the normalized acceleration / speed bounds, still needs a matching `V₀`.

## 2.3 Motion capability check `check_limits()`

This one bit us once. The TurtleBot3 Burger datasheet lists a maximum linear speed of 0.22 m/s and a maximum angular speed of 2.84 rad/s, but **the two are measured separately and cannot be reached at the same time**:

- 2.84 rad/s is the value when turning in place (v = 0);
- 0.22 m/s is the value when driving straight (ω = 0).

The real constraint of differential drive is that **the outer wheel stays within its speed limit**:

```
v + w_max × track_width / 2 ≤ wheel_v_max
```

| Setting | Outer wheel speed | Feasible? |
| --- | --- | --- |
| v=0.2, ω=2 | 0.36 m/s | ✗ |
| v=0.2, ω=1 | 0.28 m/s | ✗ |
| **v=0.1, ω=1** (current) | **0.18 m/s** | ✓ |

`load_profile` checks this automatically when loading a ready profile and raises `ValueError` if it fails.

What really decides whether the robot can avoid obstacles in the arena is the **turning radius R = v / w_max**, not v and ω on their own. The geometric path of a Dubins car does not depend on the time scale: halving the speed keeps the path shape exactly and only takes twice as long. So the Burger uses v = 0.1 / ω = 1, which keeps R = 0.1 m and satisfies the wheel-speed constraint.

**Why R cannot be 0.2 m**: in a 2 m square arena, with R = 0.2 m the loiter circle plus the body needs about 0.65 m of free space; the first scan at the start does not show a free area that large, so the backup certificate gives `init_failed` and the robot does not start.

## 2.4 Choosing parameters for a new robot

| Parameter | How to choose it |
| --- | --- |
| `v`, `w_max` | set by the dynamics and actuator limits; first make sure `check_limits()` passes |
| turning radius `v/w_max` | must be clearly smaller than half the narrowest passage, or the filter will not let the robot in |
| `sensor.range` | at least ≈ `footprint_radius + 2 × turning radius + margin`, or `unknown="occupied"` cannot start (about 0.34 m for the Burger) |
| `map.resolution` | sets the length-estimate accuracy (about 1 cell) and the clearance (1.5 cells by default) |
| `ctrl_dt` | aligned with the LiDAR rate; the Burger's LDS runs at 5 Hz, so 0.2 s |

The `sensor.range` rule is not yet a start-up check; it is in the TODO list.
