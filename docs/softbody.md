# Soft-body vehicle physics

`libraries/physics/src/softbody` is a node-beam solver in the style of the soft-body vehicle simulators: a vehicle
is a few thousand mass nodes joined by spring-damper beams that can yield and break, with
triangles on top for collision, aerodynamics and tyre pressure, stepped at a fixed 0.5 ms (2000 Hz).
`docs/beamng-parity.md` lists what exists and what does not. This file describes the solver, the
tests and the results of the frontal crash test, including where the model does not agree with the
published ranges.

Run the tests with `tools/run_soft_tests.sh`. Each test prints its numbers and a PASS or FAIL line.
Names of tests start with `soft_` so they do not collide with other programs in the shared build
directory.

## Files

| File | Content |
| --- | --- |
| `libraries/physics/src/softbody/sbworld.flow` | The solver: storage, beam kinds, plasticity, aerodynamics, pressure, collision, thread pool, energy terms |
| `libraries/physics/src/softbody/sbshapes.flow` | Lattice blocks for tests |
| `libraries/physics/src/softbody/sbload.flow` | Reader for a JBeam-like JSON subset |
| `libraries/physics/src/softbody/sbcar.flow` | Procedural sedan with mass properties |
| `libraries/physics/src/softbody/sbcrash.flow` | Frontal barrier driver with the J211 filter and the energy ledger |
| `examples/softbody/crash_gif.flow` | Side view of the crash for `flow record` |
| `tools/plot_soft_crash.py` | Plots the pulse (matplotlib) |

## Model

All names start with `sb` because every Flow module compiles into one C namespace. Nodes are stored
as flat `f64` arrays (position, velocity, force, mass, radius, friction) and beams the same way
(end nodes, stiffness, damping, rest length, yield forces, break force). Hot loops use scalars over
those arrays, because each struct return in Flow costs a profiling call.

### Beams

A beam between nodes 1 and 2 with length l, rest length l0 and relative speed vr along the beam
applies F = Fs + c vr to node 1 along the beam direction (and the opposite to node 2).

| Kind | Spring force Fs |
| --- | --- |
| normal | k (l - l0) |
| anisotropic | k (l - l0) in tension, k2 (l - l0) in compression |
| bounded | zero while lo <= l <= hi, k (l - hi) above, k (l - lo) below. The damper acts always. |
| support | k (l - l0) in compression only |
| angle limiter | a bounded beam between the outer nodes. The length window follows from the two arm lengths by the law of cosines. |

Plasticity applies to normal and anisotropic beams. Let Fy be the yield force and H the hardening
ratio. When |Fs| exceeds Fy the rest length moves by dl = (|Fs| - Fy) / (k (1 + H)) in the direction
that relaxes the beam, and Fy grows by H k dl. This is the return map of one-dimensional plasticity
with linear isotropic hardening (Simo and Hughes, Computational Inelasticity, Springer 1998, section 2.3).
The energy removed from the elastic term in that step is dl (F_before + F_after) / 2 and is added to the plastic work tally.
Tension and compression have separate yield forces. A compressed beam cannot shorten below a fraction of
its original rest length (`minFrac`), which stops crushed beams from collapsing to zero length. A beam
whose spring force exceeds its break force is removed. Damping is clamped at load time to 0.9 of the
value that would remove all relative velocity in one step.

### Time integration and stability

The step is semi-implicit (symplectic) Euler: v += dt F / m, then x += dt v. For an undamped linear
system it is stable when w_max dt < 2, with w_max the largest angular frequency (Hairer, Lubich and
Wanner, Geometric Numerical Integration, Springer 2006, chapter VI). `sbFinalize` evaluates two
estimates of w_max for the matrix M^-1/2 K M^-1/2 built from the axial stiffness of every beam and the
contact stiffness of every collider node:

* an upper bound from the Gershgorin row sums, sum over beams of k (1/m_i + 1/sqrt(m_i m_j)), which
  gives the critical step `sbCritDt`;
* a power iteration with the true block stiffness (60 iterations), which approaches w_max from below
  and gives `sbCritDtEstimate`.

`sbCheckStep(dt)` returns 0 inside the bound, 1 between the bound and the estimate and 2 above both.
The sedan has a bound of 0.505 ms and an estimate of 0.929 ms at the 0.5 ms step.

The velocity of the scheme sits half a step ahead of the position. `sbStartLeapfrog` moves it back half
a step of acceleration so that an initial velocity means velocity at time zero. Without it the spring test
is off by 0.77 percent instead of 0.29.

### Parallel solve and determinism

A step has three parallel phases. Phase 1 gives every beam and every triangle its own force slot. Phase 2
gathers the slots of each node in a fixed order (the order of beam and triangle indices), adds gravity and
contact. Phase 3 integrates. The reaction of node-triangle contacts is applied serially in node order
between phases 2 and 3. No sum depends on how the work is split, so the result is bit-identical for any
thread count. The workers are persistent threads that wait on atomic counters, because `parallel for` runs
serially here and creating threads per phase costs more than the work. `soft_determinism` compares
positions and velocities bit for bit for 1, 2, 3, 4, 7 and 14 threads.

### Collision

* Static world: a plane (any normal), a height grid with the exact triangle under the node, and boxes.
  The example and tests build the grid from any height function. `libraries/game-engine/src/world` is not imported by the solver.
* Node-triangle: a uniform hash, rebuilt every step, lists each collidable triangle in every cell its bounding
  box touches. A node looks only at its own cell. The closest point on the triangle follows Ericson, Real-Time
  Collision Detection (2005), section 5.1.5. Hashing of this kind is described by Teschner et al., Optimized
  Spatial Hashing for Collision Detection of Deformable Objects (VMV 2003). Nodes of the same group collide only
  when self collision is on for that group, and then triangles that share a node or a beam neighbour with the node
  are skipped. The hash is not built when there is one group and no self collision.
* Response: penalty force k_c (r - d) plus a damper, both along the contact normal. The damper may pull, which gives
  the restitution e = exp(-z pi / sqrt(1 - z^2)) of a damped linear oscillator for the damping ratio z, and
  `sbSetContact` inverts it. Friction is Coulomb with mu = sqrt(mu_node mu_surface), limited to the force that would
  stop the sliding in one step so a resting node does not jitter. The reaction on a triangle is split over its three
  nodes by the barycentric weights.

The contact stiffness enters the stability check. Each node keeps up to four contacts per step.

### Aerodynamics and pressure

For a triangle with area A and unit normal n moving at velocity u relative to the air, the model uses the normal
component un = u . n. A windward face (un > 0) gets F = -1/2 rho A Cn un^2 n. A leeward face gets
+1/2 rho A Cn cshield un^2 n, so the wake side has a reduced suction. Tangential flow gives skin friction
-1/2 rho A Cf |ut| ut. This is a Newtonian impact model. It overstates drag on blunt faces and misses pressure
recovery and separation. Cn, cshield and Cf are inputs.

A pressure group is a closed set of triangles with outward normals. The volume is the divergence-theorem sum
V = sum over triangles of a . (b x c) / 6. The gas is isothermal, so p_abs V = p_abs0 V0, and each triangle receives
(p_abs - p_atm) A n spread over its nodes.

### Loader

`sbLoadJson(path, group, ox, oy, oz)` reads a file with the keys `nodes`, `beams`, `triangles` and `slots`. Slots
are parsed and ignored. Each list holds rows and option objects. An option object sets properties for the later rows of
its list.

```
{
  "nodes": [
    {"nodeWeight": 2.0, "frictionCoef": 0.9, "radius": 0.03, "collision": true, "fixed": false},
    ["a", 0.0, 0.0, 0.0],
    ["b", 1.0, 0.0, 0.0]
  ],
  "beams": [
    {"beamSpring": 50000, "beamDamp": 12.5, "beamDeform": 400, "beamDeformCompression": 250,
     "beamHardening": 0.1, "beamMinFraction": 0.1, "beamStrength": 3000},
    ["a", "b"],
    {"beamType": "BOUNDED", "beamLimitLo": 0.9, "beamLimitHi": 1.1}
  ],
  "triangles": [{"collide": true, "aero": true}, ["a", "b", "c"]]
}
```

The property names follow the public JBeam convention for the properties that exist in both. The parser, the
units and the beam kinds are our own, and no vehicle data from any game is used. Return codes: 0 ok, -1 file,
-2 syntax, -3 repeated node id, -4 unknown node id, -5 out of room. `soft_loader` covers the codes.
The builder calls (`sbAddNode`, `sbAddBeam`, `sbAddTri` and the setters) are the in-memory API.

### Procedural sedan

`sbCarBuild` makes a lattice of 24 x 7 x 9 grid points that follows a side profile (hood, windscreen, roof, rear
window, boot), with a taper of the plan at both ends and a narrowing of the greenhouse. Cells in the wheel arches are
removed. Each remaining cell holds edges and face diagonals (space diagonals are available through `spaceDiagonals`).
Four wheels are two rings of 12 nodes around a hub, joined to the body by six spring beams each. The default sedan has
1496 nodes, 10629 beams and 1252 skin triangles.

Parameters (`SbCarParams`): length, width, height, wheelbase, track, mass, frontWeight, cgHeight, yawGyration,
engineMass, unsprung, cell, kEdge, beamDamp, noseCrush, rootCrush, rearCrush, frontZone, rearZone, cabinFactor,
wheelRadius, wheelWidth, kSuspension, spaceDiagonals. The front and rear zones have yield forces that rise from
the outer end (noseCrush, rearCrush) to the root (rootCrush). The passenger cell has stiffness multiplied by
cabinFactor and does not yield.

Mass: wheels have fixed masses, the engine is a lump on the six body nodes nearest to its position, every body
node has a floor of 0.6 kg, and the rest is spread with weights w = exp(a xi + b eta + s zeta), where xi and eta are
scaled coordinates and zeta is the squared horizontal distance to the target centre of gravity. A Newton iteration
solves for a, b and s so that the x moment, the y moment and the yaw inertia match their targets. `soft_car` result for
1500 kg, 58 percent front weight, centre of gravity at 0.55 m and a yaw radius of gyration of 1.3 m:

| Quantity | Target | Result |
| --- | --- | --- |
| mass | 1500 kg | 1500.0000 kg |
| centre of gravity x | 0.2160 m | 0.2160 m |
| centre of gravity y | 0.5500 m | 0.5500 m |
| centre of gravity z | 0 | 0.00000 m |
| yaw inertia | 2535 kg m^2 | 2535.0 kg m^2 |
| roll inertia | none | 528.5 kg m^2 |
| pitch inertia | none | 2348.7 kg m^2 |

The roll and pitch inertia follow from the geometry. Only one inertia can be matched by this family of weights.
The static ride height after settling is about 0.10 m below the design height because the suspension beams are soft.

## Verification

Every row is a test that can fail. The run was made with `tools/run_soft_tests.sh` and all 16 pass.

| Test | What it checks | Result |
| --- | --- | --- |
| `soft_spring` | damped oscillator, closed form (Meirovitch, Fundamentals of Vibrations, 2001, section 2.2) | worst error 0.29 percent of the initial displacement (limit 0.5) |
| `soft_pendulum` | exact large-angle period at 60 degrees (Abramowitz and Stegun 17.3.11) | period error 0.003 percent (limit 0.05), energy drift 3.7e-4 of m g L |
| `soft_bounce` | restitution e = 0.3, 0.5, 0.8, rebound height e^2 h | errors 6.1, -2.7, -0.7 percent (limit 8) |
| `soft_friction` | slope speed g (sin a - mu cos a), sticking above tan a | error 0.03 percent (limit 3), sticking case moves 2.5 mm |
| `soft_stack` | 64-node block on a wavy height grid rests | max speed 2.5 mm/s, deepest penetration 0.2 mm beyond the radius |
| `soft_momentum` | two soft bodies collide, momentum in x | drift 1e-15 relative (limit 1e-9), kinetic energy never rises |
| `soft_plastic` | yield, hardening, permanent set, plastic work, crush floor | peak force and set exact to 4 digits, work 7.806 J against 7.800 J |
| `soft_buckling` | clamped-free lattice column against pi^2 EI / (4 L^2) | bending stiffness measured as 116.7 N m^2, load at which the column buckles 72.01 N against 72.00 N |
| `soft_pressure` | sealed gas volume under a lid, isothermal gas law | volume error 0.0005 percent (limit 0.1) |
| `soft_energy` | energy ledger of a block against a wall, five cases | residual 1.7, 1.7, 8.5, -8.4 and 3.1 percent of the initial kinetic energy |
| `soft_determinism` | bit-identical results for 1, 2, 3, 4, 7, 14 threads | 0 differing values |
| `soft_loader` | file contents, error codes | pass |
| `soft_car` | mass, centre of gravity, inertia, step check | table above, critical step 0.505 ms |
| `soft_aero` | plate against 1/2 rho A Cn v^2, shielded side | exact to 0.1 percent, sedan CdA 0.54 m^2 |
| `soft_soak` | 60 s at rest, then a 0.15 m kerb drop at 5 m/s | drift below 1e-5 m, no node above 11 m/s, no NaN, no breakage |
| `soft_crash` | sanity of the 56 km/h crash (see below) | pass |

Notes on the numbers.

* The buckling test finds the buckling load by bisection on a column with a small lateral force. The bending stiffness EI is
  measured from a tip-load deflection of the same column, so the test checks the geometric nonlinearity and the load
  application, and does not check the stiffness of a beam lattice against a continuum value. The axial-chain estimate
  k h^3 = 100 N m^2 is printed next to the measured 116.7.
* The energy ledger is the least exact result. Dampers act on the velocity at the start of the step, and a damper with
  c dt / m near 1 is integrated with an error of that order. The plastic case without damping closes to -8.4 percent, meaning the
  ledger credits more loss than the run removes. The tolerance of the test is 12 percent for the cases with dissipation and 3 percent
  for the elastic case.
* The aerodynamic check of the sedan prints a drag area for Cn = 0.3, chosen before the run. A passenger car has Cd near 0.3
  and a frontal area near 2.2 m^2 (Hucho, Aerodynamics of Road Vehicles, 1998), a drag area of about 0.66 m^2. The model
  gives 0.54 m^2. The agreement carries no weight, because Cn was an input and the model has no separation.

## Frontal barrier crash at 56 km/h

The test speed is the US NCAP full-width frontal speed of 35 mph (NHTSA). The car is the default sedan. It settles for 1.5 s,
then hits a rigid wall at 15.556 m/s with free-rolling wheels (wheel friction 0.02). The pulse is the mean longitudinal velocity of
60 floor nodes under the passenger cell, differenced and filtered with the SAE J211 channel class 60 filter (4-pole phaseless,
100 Hz corner). The wall contact uses a stiffness of 1e6 N/m and a restitution of 0.3.

| Quantity | Model | Expected range for a mid-size car |
| --- | --- | --- |
| peak cabin floor deceleration (CFC 60) | 50.1 g (raw 53.3) | 30 to 45 g |
| dynamic crush of the cabin floor | 0.793 m | 0.5 to 0.75 m |
| time from first contact to zero cabin velocity | 105 ms | about 100 ms |
| time from first contact to last wall contact | 154 ms | not specified |
| residual crush at the end | 0.271 m | not specified |
| rebound speed | 2.82 m/s (18 percent of the impact speed) | not specified |
| mean deceleration to zero velocity | 15.1 g | not specified |

The ranges come from the project brief. Textbooks report values of this size for full-width barrier tests (for example Huang,
Vehicle Crash Mechanics, CRC Press 2002), but no vehicle-specific data was retrieved, because network access failed during the work.
The model is above the range for peak deceleration and for crush, and inside it for the stopping time. The peak is 11 percent above the
upper end and the crush is 6 percent above.

Energy at the end of the run (J): kinetic in 181492. Out: kinetic 16226, beam elastic 15101 (vibration), plastic work 77663, beam damping 29021,
contact loss 33034, gravity 3442. The ledger is short by 8049 J, 4.4 percent of the kinetic energy in.

![pulse](media/softbody_crash_pulse.png)

![crash](media/softbody_crash.gif)

### What this comparison means

The crumple parameters were not independent of the outcome. The first design (beam stiffness 1e5 N/m, space diagonals, yield force
3 to 6 kN, cabin stiffness 1.5 times the base) gave a peak of 57 g, a crush of 1.32 m and a stopping time of 147 ms, because the lattice
cabin deformed elastically and was the weakest part. Two further rounds of sweeps changed the beam stiffness to 1.4e5 N/m, dropped the space
diagonals, raised the front yield forces to 4, 7 and 5 kN (nose, root, rear) and raised the cabin factor to 2.5. More than 40 crash runs were made in the
process. The default parameters are the result. So the agreement of the stopping time and the near agreement of peak and crush show that the
model can be brought into the right range. They do not validate it against any crash test.

Sensitivity. The tables list the results with the yield forces scaled (cabin factor 2.5) and with the cabin factor changed (default yield).

| Yield scale | Peak (g) | Crush (m) | Stop (ms) |
| --- | --- | --- | --- |
| 0.5 | 38.6 | 1.061 | 135.0 |
| 0.75 | 48.0 | 0.964 | 119.5 |
| 1.0 (default) | 50.1 | 0.793 | 105.0 |
| 1.5 | 51.4 | 0.794 | 109.5 |
| 2.0 | 51.4 | 0.837 | 123.0 |
| 3.0 | 51.4 | 0.899 | 158.0 |

| Cabin factor | Peak (g) | Crush (m) | Stop (ms) |
| --- | --- | --- | --- |
| 1.0 | 76.4 | 1.331 | 171.5 |
| 1.5 | 44.3 | 1.237 | 195.0 |
| 2.0 | 52.0 | 0.982 | 137.5 |
| 2.5 (default) | 50.1 | 0.793 | 105.0 |
| 3.0 | 54.0 | 0.832 | 127.0 |
| 3.5 | 56.6 | 0.809 | 107.5 |

The response is not smooth. Neighbouring settings change the crush by 0.1 m or more, so a single run carries a scatter of that size. The default is
among the best-looking points of the sweep.

### Known weaknesses of the crash model

* The lattice is solid, so the structure crushes as a foam. Real cars have rails, sheet metal folds and a stiff engine and driveline. The dynamics
  of a column folding (plastic hinges) is not represented, and a compressed beam has no buckling load.
* The pulse rings. The cabin floor shows several peaks of 20 to 40 g after the first one because the cabin vibrates elastically. The measured
  floor acceleration is an average over the floor. A real car reports a sensor at one point.
* Yield forces are the same in tension and compression up to a fixed ratio and there is no rate dependence.
* The 40 percent offset deformable barrier, the side pole and a rollover were not run. The wall is rigid and flat. No component (radiator, engine
  mounts, axle) can fail on its own.
* Skin triangles show the outer shape only. The GIF colours nodes by the largest plastic strain of their beams.

## Performance

`tests/softbody/soft_bench.flow` times the sedan (1496 nodes, 10629 beams) on an Apple M4 Max while other jobs were running (load average 33 to 47 during
the measurement). Times are the best of five runs of 2000 steps. Real time at 2000 Hz needs 0.5 ms per step.

| Threads | Rest: ms per step | Rest: steps per second | Impact: ms per step |
| --- | --- | --- | --- |
| 1 | 0.153 | 6519 | 0.189 |
| 2 | 0.236 | 4236 | 0.725 |
| 4 | 0.163 | 6146 | 2.064 |
| 8 | 0.145 | 6891 | 0.429 |
| 14 | 0.676 | 1479 | 0.726 |

One thread runs at 3.3 times real time at rest and 2.6 times real time in the impact, which includes the energy ledger and the sensors. More threads
gave no speed-up on this machine under this load. A step is about 0.1 ms of work in three phases, so the barrier cost of the thread pool is comparable to the
work, and a busy machine makes the spin waits worse. The numbers for 4, 8 and 14 threads are therefore noisy and a measurement on an idle machine is still
needed. The solver does meet the 2000 Hz target with headroom on one thread.

Optimisation. A sample profile of one thread at rest put 47 percent of the time in the beam kernel, 31 percent in the per-node gather and contact phase and 9 percent
in the integration. The gather phase was changed to use a precomputed sign array instead of a branch on the beam end, to reset the contact slots only for collider nodes,
and to test the plane distance before evaluating the contact function. Instructions retired for 21000 steps fell from 31.34 G to 28.06 G (10.5 percent).
Cycles stayed near 6.0 G in both versions, so the wall time did not improve measurably. The beam kernel (one square root and one division per beam and about 17 loads) is the next
target. Compiling with `FLOW_OPT_LEVEL=3` lowered the instruction count by a further 1.6 percent.

## Limits

* One world per process (module statics).
* The solver does not use `libraries/game-engine/src/world`, `libraries/vehicle-sim/src/vehicle` or `libraries/vehicle-sim/src/engine`. There is no coupling to the driveline.
* The wheels are rigid rings with no pressure. The tyre pressure code is tested on a box and is not used by the sedan.
* No terrain deformation, no fire, no component damage model, no sound, no editor.

## Compiler problems met

* `let p = f()` where `f` returns `ptr<Struct>` compiles, and the first use `p.field` then generates `p.field` in C instead of `p->field`, which clang rejects. Writing
  the type (`let p: ptr<SbCarParams> = f()`) fixes it. The struct must be imported by name.
* `a & b != 0` parses as `a & (b != 0)` and gives a type warning (the `&` operator needs matching types). The code uses parentheses.
* The language has no `continue`.
* `sed -i` on macOS needs a suffix, so edits in the build scripts use Python.
* `flow compile` of a program that uses `stdlib/gfx.flow` fails at the link step, as noted in `docs/compiler-notes.md`. `flow record` links the recorder.
* `flow run` programs must be started from the repository root for the relative data path of `soft_loader`.
