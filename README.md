# 2D Physics Engine

A C++20 rigid-body engine with a Raylib 5.5 simulation window. The physics core is independent of rendering and lives in `include/engine.h` and `src/engine.cpp`; scene setup, input, and drawing live in `src/main.cpp`.

The design is based on Majikayo Games' [CC0 simple_phys.js tutorial](https://github.com/majikayogames/physics-tutorial/blob/main/simple_phys.js). It includes circles, convex polygons, boxes, compound capsules, static/dynamic bodies, SAT collision detection, clipped contact manifolds, persistent contacts, friction, restitution, and revolute joints with limits and speed/target-angle motors.

## Build and run

Requires a C++20 compiler and CMake 3.15 or newer. The first demo configuration downloads Raylib 5.5 through CMake FetchContent.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j 4
./build/physics-engine
```

Run commands from the repository root. The old `objects.cpp` and experimental programs are retained as historical examples but are no longer linked into the demo.

## Controls

| Input | Action |
| --- | --- |
| Left click | Spawn a circle |
| Shift + left click | Spawn a box |
| Right click on a body | Apply an upward/rightward impulse at the clicked point |
| Space | Pause/resume |
| N while paused | Advance one physics step |
| R | Reset the scene |
| D | Show AABBs, centers of mass, contacts, and normals |
| M | Switch the hinge between target-angle and speed motors |
| W | Toggle warm starting |
| 1 / 2 / 3 | Select no stabilization / Baumgarte / soft stabilization |
| Escape | Close |

“No stabilization” still resolves collision velocities and friction; it disables positional error correction.

## Physics API and units

Use meters, kilograms, seconds, radians, and positive Y up. Density is mass per square meter. Raylib pixel scaling and the Y-axis flip happen only in `main.cpp`.

```cpp
#include "engine.h"

World world;
auto& ground = world.add_box(8, 0, 16, 0.5f, 1, true);
auto& box = world.add_box(8, 5, 1, 1, 2);
box.apply_impulse({1, 3}, box.pos + Vect2{0.4f, 0});

// Call from the render loop with elapsed seconds.
world.step(frameElapsed);
```

`World::step` accumulates elapsed time and defaults to 1/240-second physics steps, ten solver iterations, and at most ten catch-up steps. Excess elapsed time is discarded after long stalls. `step_fixed(dt)` runs exactly one step and is useful for deterministic tests. `update_state(elapsed)` forwards to `step`.

`Body::apply_impulse` is instantaneous and should be called once per event. Forces and torques are cleared after each fixed step. Apply sustained forces in `World::before_step`, so their strength is independent of the rendering frequency:

```cpp
world.before_step = [&box](World&, float) {
    box.apply_force({2, 0}, box.pos);  // two newtons
};
```

Remove or update callbacks that capture a body before removing that body. Do not remove bodies or clear the world inside `before_step`. `clear()` clears the callback as well as bodies, contacts, joints, and accumulated time.

Body positions are centers of mass. Shape coordinates are relative to that center; generic compound bodies take explicitly supplied mass and inertia. Polygon vertices must be strictly convex and counterclockwise, without duplicates or collinear edges. Factory dimensions and densities must be finite and positive, except capsule length may be zero. Capsule length is the distance between endpoint circle centers, and the input position is the combined center of mass. Contained endpoint disks reduce to a single circle.

`World` owns bodies and joints through stable pointers. Factory methods return references that remain valid across insertions. `remove_body(id)` removes attached joints and clears cached contacts before destroying the body; references to removed bodies/joints must no longer be used. IDs are not reused after `clear()`.

Revolute angles and limits are `bodyB.theta - bodyA.theta`, in radians; they are not relative to the initial joint angle. `set_motor_speed` takes radians per second and maximum torque. `set_motor_target_angle` supports frequency, damping, optional nearest-angle wrapping, and limit clamping. The total motor impulse is bounded by `maxMotorTorque * dt` across all solver iterations. `Constraint::settings` can override the world settings for an individual joint.

Collision filtering follows the tutorial: bodies must share a bit in `collisionMask`; a body's `collisionMaskIgnore` suppresses a partner when it contains all of that partner's mask bits. Static/static and self pairs are skipped. Setting a body's collision mask to zero disables its collisions.

## Tests

Headless tests do not require Raylib, a display, or dependency downloads:

```sh
cmake -S . -B build-headless -DPHYSICS_BUILD_DEMO=OFF -DCMAKE_BUILD_TYPE=Debug
cmake --build build-headless -j 4
ctest --test-dir build-headless --output-on-failure
```

Tests cover shape validation, impulses/forces, all collision pairings, containment and one-point clipping, compound offsets, filtering, capsule mass/centroid/inertia, resting stacks, friction, restitution, warm-start toggling, pendulum anchors, limits, motor torque bounds, servo convergence, stable ownership, removal, and identical results under 30/60/144 FPS frame schedules.

A short graphical smoke test runs 180 frames, saves `build/physics-smoke.png`, and closes the window:

```sh
./build/physics-engine --smoke-test
```

## Implementation notes

Each fixed step integrates forces, detects collisions, matches contact features, prepares every constraint before warm starting, solves velocity constraints, applies qualifying restitution impulses, then integrates positions. Bodies expose read-only shape geometry, and collision detection caches world geometry once per step.

This implementation corrects several tutorial details: contact warm starting honors its toggle; clipping safely handles one remaining point; contact keys preserve full IDs and feature indices; normals follow offset shapes; capsule moments integrate the 2D hull without double-counting overlaps; motor torque is limited per step; and soft-contact accumulated impulses use consistent mass scaling. See [Box2D's contact solver](https://github.com/erincatto/box2d/blob/main/src/contact_solver.c) for the soft-constraint formulation and [Raylib's reference](https://www.raylib.com/cheatsheet/cheatsheet.html) for drawing/input functions.

The engine uses discrete collisions and an O(n²) body-pair search. It has no continuous collision detection, sleeping, or concave-polygon decomposition. Very fast bodies can tunnel through thin geometry. Compound shapes generate contacts for each component pair and do not suppress internal seam contacts; use modest scene sizes and speeds for this educational implementation.
