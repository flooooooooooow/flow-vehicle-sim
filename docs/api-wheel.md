# Wheel API

`libraries/physics/src/physics/wheel.flow` is a raycast wheel. One ray runs from a mount point on the chassis
along the suspension direction. The result tells a tire model what it needs: where the ground
is, how loaded the wheel is, and how fast the contact patch slides.

The helper does not model a tire and does not integrate the wheel spin. The caller owns both.

```
import physics.wheel { WheelSpec, WheelState, wheel_spec, wheel_update, wheel_apply_suspension, wheel_apply_tire_force, wheel_slip_long, wheel_slip_ratio, wheel_slip_angle }
```

## Frames and signs

All spec vectors are in chassis coordinates. All state vectors are in world coordinates.

- `up` is the negative of the suspension direction `down`, rotated into the world.
- `forward` is the chassis forward vector at zero steer, projected onto the ground plane.
- `lateral = cross(up, forward)`. For +y up and +z forward, lateral is +x.
- A positive steer angle turns the wheel about `up` by the right-hand rule, from forward toward
  lateral.
- Spin is positive when the wheel rolls forward.

## Types

```
struct WheelSpec {
    chassis: i32,            // body index of the chassis
    mount: Vec3,             // top of the suspension, chassis coordinates
    down: Vec3,              // unit direction the suspension extends
    forward: Vec3,           // unit forward direction at zero steer
    radius: f64,
    rest_length: f64,        // mount to wheel centre at rest
    min_length: f64,         // bump stop
    max_length: f64,         // full droop
    stiffness: f64,          // N/m
    damping_compress: f64,   // N s/m while compressing
    damping_rebound: f64     // N s/m while extending
}

struct WheelState {
    contact: bool,
    ground_body: i32,        // body index hit, -1 when airborne
    point: Vec3,             // contact point
    normal: Vec3,            // ground normal (up when airborne)
    center: Vec3,            // wheel centre, for drawing
    suspension_length: f64,  // mount to wheel centre, in [min_length, max_length]
    compression: f64,        // rest_length - suspension_length
    compression_speed: f64,  // m/s, positive when compressing
    normal_load: f64,        // N, spring plus damper, never below 0
    forward: Vec3,           // unit, in the ground plane, with steering applied
    lateral: Vec3,           // unit, in the ground plane
    vel_long: f64,           // contact patch speed along forward, m/s
    vel_lat: f64,            // contact patch speed along lateral, m/s
    friction: f64            // friction coefficient of the ground body
}
```

## Functions

```
wheel_spec(chassis, mount, down, forward, radius, rest_length, travel, stiffness, damping) -> WheelSpec
```
Builds a spec. `min_length = rest_length - travel` and `max_length = rest_length + travel`. Both
damping values start equal. Set `damping_compress` and `damping_rebound` on the struct to make
them differ.

```
wheel_update(w: ptr<World>, s: WheelSpec, steer: f64) -> WheelState
```
Casts the ray and fills the state. The ray starts at the mount and reaches
`max_length + radius`. A hit closer than `min_length + radius` clamps the length to
`min_length`. With no hit the wheel hangs at `max_length` and `contact` is false.

`vel_long` and `vel_lat` are the velocity of the chassis at the contact point relative to the
velocity of the ground body at that point, resolved on `forward` and `lateral`. They do not
include the wheel spin.

```
wheel_apply_suspension(w: ptr<World>, s: WheelSpec, st: WheelState) -> void
```
Applies `normal_load` along `up` to the chassis at the mount point, and the opposite force to
the ground body at the contact point. Does nothing when airborne.

```
wheel_apply_tire_force(w: ptr<World>, s: WheelSpec, st: WheelState, f_long: f64, f_lat: f64) -> void
```
Applies `f_long` along `st.forward` and `f_lat` along `st.lateral` to the chassis at the contact
point, with the opposite force on the ground body.

```
wheel_slip_long(s, st, spin) -> f64          // radius * spin - vel_long
wheel_slip_ratio(s, st, spin, floor) -> f64  // (radius * spin - vel_long) / max(|vel_long|, floor)
wheel_slip_angle(st, floor) -> f64           // atan2(vel_lat, max(|vel_long|, floor))
```

## Calling pattern

Forces accumulate on a body until the next `world_step` and are then cleared. Update every
wheel, apply the forces, then step.

```
for step in 0 to steps {
    for i in 0 to 4 {
        let st: WheelState = wheel_update(&w, specs[i], steer[i])
        wheel_apply_suspension(&w, specs[i], st)

        let slip_long: f64 = wheel_slip_long(specs[i], st, spin[i])
        let slip_lat: f64 = st.vel_lat
        let tire: TireForce = my_tire_model(st.normal_load, st.friction, slip_long, slip_lat)
        wheel_apply_tire_force(&w, specs[i], st, tire.long, tire.lat)

        // The caller integrates the wheel: spin += (drive - tire.long * radius - brake) / inertia * dt
        spin[i] = integrate_spin(spin[i], tire.long, specs[i].radius, dt)
    }
    world_step(&w, dt)
}
```

`tests/wheel.flow` runs this pattern with four wheels and no tire model. It checks that the
chassis settles at the static ride height, that the four loads add up to the weight, and that
the slip velocities match the chassis velocity for several steer angles.

## Limits

- One ray per wheel. There is no tire width, camber or contact patch shape.
- The ray hits planes, spheres, boxes, capsules and heightfields. A ray that starts inside a
  solid shape reports no hit for that shape.
- The suspension force acts along the suspension axis. On a steep slope the component along the
  ground normal is smaller than `normal_load` by the cosine of the angle between them.
- The bump stop is a clamp on the length. The spring force still follows the clamped
  compression, so a wheel that bottoms out is held by the spring and the damper.
- `compression_speed` comes from the relative velocity of the mount and the ground point along
  the ray. Ground that changes slope under the wheel does not add to it.
