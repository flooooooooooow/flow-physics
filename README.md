# Flow Physics

Rigid bodies with contacts and joints, a soft-body solver, shell deformation and a frame and truss solver, written in Flow.

**Status.** Version 0.1.4. The rigid-body world is covered by 25 tests against closed-form results (projectile, pendulum, incline, energy and momentum). The soft-body and shell solvers are checked against their own reference formulas and have not been compared with crash test data. Not safety qualified.

## Install

The repository is `flooooooooooow/flow-physics`. Add these lines to the `flow.toml` of your program:

```toml
[paths]
herbie = "flow_packages/herbie/src"
physics = "flow_packages/flow-physics/src/physics"
softbody = "flow_packages/flow-physics/src/softbody"
structure = "flow_packages/flow-physics/src/structure"
deform = "flow_packages/flow-physics/src/deform"

[dependencies]
herbie = { git = "https://github.com/flooooooooooow/herbie", rev = "318a75c8bf43ef5b1ddb6f8830faab3439990ebd" }
flow-physics = { git = "https://github.com/flooooooooooow/flow-physics", tag = "v0.1.4" }
```

Then run `flow pkg install`.

## Use

`examples/hello_physics.flow`:

```flow
# A box dropped on a floor. Prints its height each half second until it rests.
#   flow run examples/hello_physics.flow

import physics.math.vec3 { Vec3, vec3, vec3_zero }
import physics.math.quat { quat_identity }
import physics.shapes { shape_box, shape_plane }
import physics.world { World, world_new, world_add_body, world_add_static, world_step_frame, world_pos, world_is_sleeping }

function main() -> i32 {
    let mut w: World = world_new(8, 0)
    let floor: i32 = world_add_static(&w, shape_plane(vec3(0.0, 1.0, 0.0), 0.0), vec3_zero(), quat_identity())
    let box: i32 = world_add_body(&w, shape_box(0.5, 0.5, 0.5), vec3(0.0, 3.0, 0.0), quat_identity(), 400.0)
    for frame in 0 to 180 {
        world_step_frame(&w, 1.0 / 60.0, 4)
        if frame % 30 == 29 {
            let p: Vec3 = world_pos(&w, box)
            println("t", ((frame + 1) as f64) / 60.0, "s  height", p.y, "m")
        }
    }
    return if world_is_sleeping(&w, box) { 0 } else { 1 }
}
```

```
t 0.500000 s  height 1.763531 m
t 1.000000 s  height 0.495385 m
t 1.500000 s  height 0.495385 m
```

The box comes to rest 0.495 m above the floor, half its height less the contact slop.

## Modules

| Root | Owns | Modules | Lines |
|---|---|---|---|
| `physics` | Rigid body state, broad and narrow phase, contact solver, ball, hinge, distance and suspension joints, ray casts, a wheel | 23 | 5126 |
| `softbody` | Node and beam soft bodies with plastic beams, a passenger car skeleton, a crash rig, a JSON loader | 5 | 3946 |
| `structure` | Frame and truss finite elements, banded Cholesky, free-free modes, chassis and suspension models | 2 | 1957 |
| `deform` | A deformable shell coupled to a rigid chassis, panel meshes, a crash test rig | 4 | 2087 |

## Depends on

| Package | Why |
|---|---|
| `herbie` | `structure.struct_models` uses its stress, buckling and fatigue formulas (`herbie.structures`) |

## Test

```sh
tools/run_tests.sh            # rigid bodies: 25 programs
tools/run_soft_tests.sh       # soft bodies: 17 programs
tools/run_deform_tests.sh     # shell deformation: 8 programs
for t in tests/structure/*.flow; do flow run "$t"; done   # frames and trusses: 6 programs
```

56 test programs. Each returns 0 on success.

## Limits

- One soft-body world and one shell per process. Both solvers keep their state in module statics.
- The shell is stable only at 0.2 ms substeps, and its worst frame during an impact (7 to 36 ms) is over a 16.7 ms frame.
- The shell has no self collision. Folded panels pass through each other.
- The rebound of the shell is too high: 30 percent of the impact speed in the wall test.
- Soft-body wheels are rigid rings with no pressure.
- The frame solver is linear elastic with small displacements.

## Documents

- [Soft bodies](docs/softbody.md): the solver, results and a parity matrix.
- [Shell deformation](docs/shell-deformation.md): the model, timings and the faults found.
- [Aerodynamics and structure](docs/aero-structure.md): the structural half covers the frame solver and its validation.

## Licence

MIT. See `LICENSE`. The car body mesh used by the shell tests comes from Project Chrono (BSD 3-Clause), listed in `THIRD_PARTY_NOTICES.md`.
