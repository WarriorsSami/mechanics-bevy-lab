# Mechanics Bevy Lab

A physics simulation lab built from scratch in Rust + Bevy, using Verlet
integration. The goal is not a physics engine — it is a bench where the
*numerical method* is visible, measurable, and wrong in ways you can see.

Current state: a single particle in a box, with gravity, drag, wall contacts,
mouse throwing, and freeze-on-contact inspection. Target: a rope simulator with
distance constraints, substepping, and an analytic test suite.

---

## Quick start

```bash
cargo run
```

`Cargo.toml` needs only Bevy plus the profile split:

```toml
[dependencies]
bevy = "0.19.1"

# Your crate stays cheap to recompile; dependencies are fully optimised.
# Without this, a few thousand particles in a debug build feel broken
# when the physics is fine.
[profile.dev]
opt-level = 1

[profile.dev.package."*"]
opt-level = 3
```

On Linux, install `mold` and add `.cargo/config.toml` — the single biggest
iteration-speed win:

```toml
[target.x86_64-unknown-linux-gnu]
rustflags = ["-C", "link-arg=-fuse-ld=mold"]
```

On Apple silicon the default linker is already fine.

---

## Controls

| Input | Action |
|---|---|
| **LMB press** | Spawn the particle at the cursor, at rest |
| **LMB drag** | Particle follows the cursor |
| **LMB release** | Throw — velocity inferred from the drag |
| `Space` | Pause / resume |
| `.` | Advance one fixed step while paused |
| `B` | Toggle freeze-on-contact |
| `1` / `2` | Toggle gravity / drag |
| `[` / `]` | Contact vector zoom |
| `K` | Random impulse kick |
| `R` | Reset to the start state |

---

## The physics

### Verlet integration

Taylor-expand position forwards and backwards by one timestep:

```
x(t+h) = x + h·ẋ + ½h²·ẍ + ⅙h³·x⃛ + O(h⁴)
x(t−h) = x − h·ẋ + ½h²·ẍ − ⅙h³·x⃛ + O(h⁴)
```

Add them. Every odd term cancels:

```
x(t+h) = 2x(t) − x(t−h) + h²·a + O(h⁴)
```

Implemented as `pos + (pos - prev) + a*h*h`.

Three consequences read straight off the algebra:

- **Velocity vanished.** There is no velocity field in `Particle`. It is
  implied by the gap between `pos` and `prev`.
- **Error is O(h⁴), not O(h³).** The `h³` terms cancelled too — a free order of
  accuracy from the symmetry. Explicit Euler is O(h²).
- **No ½ on the acceleration.** The `½h²a` term appears in *both* expansions
  with the same sign, so adding gives `h²a`. Writing `0.5 * a * h * h` makes
  the particle fall at half gravity — plausible enough on screen to survive
  for days.

The scheme is also time-reversible, and therefore symplectic: energy
oscillates around the true value rather than drifting monotonically away.
Euler-integrated pendulums gain energy and eventually escape; this one
does not.

### Velocity lives in the gap

Since `v = (pos − prev) / h`, there are exactly three ways to touch the state,
and every interaction in the codebase is one of them:

| Operation | Effect on velocity | Used for |
|---|---|---|
| Move `pos` only | **Creates** velocity | Mouse dragging |
| Move `pos` and `prev` together | **Preserves** velocity | Teleporting |
| Move `prev` only | **Is an impulse** | Collisions, kicks |

This is why the mouse throw needs no velocity tracking at all. `step` sets
`prev = old_pos`; writing only `pos` widens the gap by exactly the cursor's
motion, and that gap *is* the throw velocity. Release simply stops overriding.

The impulse row is the impulse–momentum theorem with `v` eliminated:

```
J = mΔv   and   Δv = −Δprev/h   ⟹   prev -= J * inv_mass * h
```

### Forces

| Force | Law | Conservative |
|---|---|---|
| Gravity | `F = m·g` | yes — `U = −m(g·r)` |
| Linear drag | `F = −k·v` (Stokes) | no |

Forces accumulate in **newtons**; only the integrator divides by mass. Gravity
writes `m·g` and the integrator immediately divides by `m` — that apparent
circularity *is* Galileo's result appearing as an identity, and it is what lets
drag (which does **not** scale with mass) behave correctly alongside it.

Each force is stored in its own field rather than summed. A single net arrow
says the particle is being pulled somewhere; two colour-coded arrows say drag
is climbing toward cancelling gravity. Terminal velocity becomes something you
watch happen rather than a number you compare.

### Contact

Collisions are positional constraints, not an impulse solver. Push the particle
to the surface and let Verlet discover the bounce — `prev` is now on the wrong
side, so the next step naturally reverses the normal velocity.

Walls are data, not branches:

```rust
const WALLS: [(Vec2, f32); 4] = [ /* (outward normal, plane offset) */ ];
let gap = normal.dot(p.pos) - offset - RADIUS;
```

Nothing mentions `x` or `y`. Swap in a diagonal normal and every line still
works. The response decomposes the implied displacement by projection:

```rust
let d_normal  = normal * normal.dot(d);   // reversed and scaled by e
let d_tangent = d - d_normal;             // damped by friction
let response  = d_tangent * (1.0 - FRICTION) - d_normal * RESTITUTION;
prev = pos - response;
```

### Honest limits

Naming your approximations matters more than hiding them.

- **Friction is not Coulomb friction.** No normal force is ever computed, so
  `F ≤ μN` is not enforced. Heavy and light particles slide identically, which
  is wrong. It is tangential velocity damping that resembles friction.
- **Restitution is empirical.** `e` lumps plastic deformation, internal
  friction, sound and heat into one number, and real coefficients fall at
  higher impact speeds.
- **Drag is principled.** `F = −kv` has a stated validity range and a
  closed-form check: `v_term = mg/k`. If drag is wrong, a test will say so.
- **No rotation.** Particles are points with no moment of inertia.
- **Collisions lose energy even at `e = 1`**, because clamping discards the
  penetration depth. The deficit shrinks with `h`.
- **Tunnelling above `RADIUS / h`.** At 64 Hz with `RADIUS = 15` that is
  960 cm/s. Throws are capped just below it. Raise the cap and the particle
  crosses a wall between steps and escapes.

### Units

1 world unit = 1 cm, 1 mass unit = 1 kg, so `g ≈ 981`. Stated once at the top
of the file until Stage 7 replaces it with `uom`.

---

## Architecture

### Resources, not entities

Physics state lives in resources; Bevy's ECS handles the scene (camera,
obstacles, UI handles).

The constraint solver is the deciding argument. A distance constraint reads and
writes **two arbitrary positions**, which as ECS queries means aliasing two
`&mut Transform` from one query — Bevy correctly refuses, since it cannot prove
`a != b`. Every workaround rebuilds the array layout you would have had for
free, slower.

Identity also lives in the array index. Grab, drag, cut and pin are all
distance queries over `pos`, not ECS lookups. An entity mirror would be a
second copy of the truth that must be synced every frame and can drift.

At Stage 4 this becomes struct-of-arrays (`Vec<Vec2>` per field, not
`Vec<Particle>`), chiefly so the solver can hold disjoint field borrows:

```rust
let Particles { pos, net_force, .. } = &mut *particles;
```

### `Update` vs `FixedUpdate`

Anything that **accumulates state** goes in `FixedUpdate`; anything that
**observes or renders** goes in `Update`.

Physics must be fixed-rate for three reasons: determinism (otherwise the test
suite is meaningless), Verlet's derivation assumes constant `h`, and solver
stability is a function of `h` — physics that explodes when a background
process spikes your frame time is not physics.

Input is latched in `Update` and consumed in `FixedUpdate`. `just_pressed` is
true for one *frame*, and `FixedUpdate` may run zero times that frame, so
reading it from the fixed schedule silently drops clicks — and two fixed steps
in one frame would register a single click twice.

`apply_grab` is chained **after** `step`: the cursor must win against the wall
response, or the particle lags behind the pointer near a boundary.

### Gizmos

All rendering is immediate-mode `Gizmos` — no meshes, no materials, no assets.
Force arrows, contact normals and velocity vectors are transient state
recomputed every frame, which is exactly what gizmos are for. Spawned meshes
are for the scene itself, and will arrive when the rope needs a presentation
layer.

Note that Bevy keeps a **separate fixed-timestep gizmo buffer**
(`GizmoStorage<Config, Fixed>`, cleared in `FixedFirst` and propagated in
`Last`), so gizmos drawn from `FixedUpdate` do *not* flicker on frames where no
fixed step ran. Drawing from `Update` is a smoothness and latency choice, not a
correctness one.

---

## Validation

The simulation is assessed against numbers, not appearances.

**Free fall.** From rest, drop after 1.0 s must equal `½gt² = 490.5`. Verlet is
*exact* for constant acceleration — truncation error is O(h⁴) and the fourth
derivative of a quadratic is zero — so the error should be near machine
precision, not within 1%. Disable drag (`2`) for the clean number.

**Rate independence.** Change `FIXED_HZ` from 64 to 32. The drop must be
identical. This is the stronger test: a missing `h²` still prints *a* number,
just a frame-rate-dependent one.

**Restitution.** Freeze-on-contact prints the normal components:

```
contact  n_in = -6.1234  n_out = +5.5111  ratio = 0.9600  (e = 0.9600)
```

The ratio must equal `RESTITUTION`. A sign error shows up here and nowhere in
the picture.

**Galileo's odd numbers.** Log `y` at t = 1, 2, 3, 4 and difference the values.
Gaps go as 1 : 3 : 5 : 7, which checks the *shape* of the motion rather than a
single point.

---

## Roadmap

| Stage | Goal | New crates |
|---|---|---|
| 0 | Window, camera, cursor-tracking gizmo | — |
| 1 | One particle, free fall, the `½gt²` probe | — |
| 2 | Floor, restitution, friction, contact inspection | — |
| **3** | **Two particles, one distance constraint — a pendulum** | — |
| 4 | N particles, N−1 links, relaxation, stretch metric | — |
| 5 | Substeps, live energy plot, the substeps-vs-iterations experiment | `bevy_egui`, `egui_plot` |
| 6 | f64 migration, Parry collision geometry, obstacles | `parry2d-f64`, `nalgebra` |
| 7 | Units and `.ron` scene files | `uom`, `ron` |
| 8 | Analytic test suite in CI | `avian2d`, `diffsol`, `approx` (dev) |

Stages 0–2 are done. Each crate arrives only at the stage that needs it: you
hand-write collision response before Parry, and hand-write diagnostics before
`egui_plot`, so that by the time a crate takes over a job you have already done
that job badly once.

### Stage 3 — the exercise that matters

Recover the tension. It is known analytically — `T = mg·cos θ + mv²/L` — and it
can be extracted from the simulation, since the positional correction times
mass over `h²` is a force. When those two numbers agree, constraints and forces
stop being two topics and become one.

### Stage 4 — the gotcha ropes teach

Gauss-Seidel propagates a correction exactly **one link per pass**. A tug on the
free end of a 50-segment rope takes ~50 passes to reach the anchor. Alternating
sweep direction (symmetric Gauss-Seidel) roughly doubles propagation and removes
the bias where the anchor end is stiff and the tip is mushy.

### Stage 5 — the headline experiment

Halving `h` cuts integration error by 16× (O(h⁴)) *and* halves the distance an
error travels before correction. Doubling iterations only does the second. Hold
`substeps × iterations` constant at 16 and watch the stretch ratio:

| substeps | iterations | stretch |
|---|---|---|
| 1 | 16 | |
| 4 | 4 | |
| 16 | 1 | |

### Stage 8 — the catenary

A rope pinned at both ends under uniform gravity settles into
`y = a·cosh(x/a)` with `a = T₀/(ρg)` — **not** a parabola. (A suspension bridge
deck is a parabola, because its load is uniform per unit *horizontal* distance
rather than per unit *arc length*.) This is the only closed-form check available
for the rope as a whole, validating gravity, damping and solver simultaneously,
and it is the real reason a rope beats cloth as a first project.

---

## Why these crates, and why not others

**Avian / Rapier are deliberately not dependencies.** Avian *is* XPBD — the
direct descendant of what is being written here — so depending on it would hide
the method the project exists to expose. It enters at Stage 8 as a dev-dependency
oracle: same rope, same initial conditions, plot the divergence. Reading its
source after writing your own is worth a great deal; reading it first would make
you a transcriber.

**`uom` at the boundaries only.** It is generic over *scalar* storage types, and
`Vec2` is not one, so vectors will not carry dimensions. Scene files and config
in `uom`, raw `f64` in the hot loop, units on every readout.

**`diffsol` for reference solutions, not the sim loop.** It solves unconstrained
ODEs and none of its tableaus are symplectic. Useful for computing a
tight-tolerance reference the integrator can be measured against.

---

## Reading

Each item after the stage it corresponds to, never before — reading first turns
a discovery into a fact, and facts stick less well.

| After | Paper |
|---|---|
| Stage 4 | Jakobsen, *Advanced Character Physics* (GDC 2001) |
| Stage 5 | Macklin et al., *Small Steps in Physics Simulation* (2019) |
| Stage 6 | Müller et al., *Position Based Dynamics* (2007) |
| Stage 8 | Macklin et al., *XPBD* (2016) |
| Later | Hairer, Lubich & Wanner, *Geometric Numerical Integration* |