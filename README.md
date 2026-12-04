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

The repo is set up for fast incremental rebuilds rather than a vanilla build,
so the first `cargo run` needs a few things installed:

| Piece | Configured in | Why |
|---|---|---|
| Nightly Rust | `rust-toolchain.toml` | `-Zshare-generics` and per-profile codegen backends are unstable |
| Cranelift backend | `.cargo/config.toml` | This crate compiles with Cranelift in `dev`; dependencies stay on LLVM |
| `clang` + `mold` | `.cargo/config.toml` | Linker driver and linker. Linking dominates an incremental rebuild |
| `bevy/dynamic_linking` | `Cargo.toml` | Bevy links as a dylib, so a rebuild relinks only this crate |

The Cranelift backend is a rustup component:

```bash
rustup component add rustc-codegen-cranelift
```

The `clang` + `mold` block is scoped to `x86_64-unknown-linux-gnu`; other
targets use their default linker. The Cranelift settings apply everywhere.

`Cargo.toml` profiles:

- **`dev`**: `opt-level = 1` for this crate, `3` for dependencies. Without
  the split, a few thousand particles in a debug build feel broken when the
  physics is fine.
- **`release`**: one codegen unit and thin LTO.
- **`wasm-release`**: inherits `release`, optimises for size, strips debug
  info.

`dynamic_linking` is on unconditionally, so a `--release` build needs
`libbevy_dylib.so` and `libstd.so` shipped next to it. Remove the feature
before building anything to hand to someone else. The `log` dependency is
there only for its compile-time level caps (`max_level_debug`,
`release_max_level_warn`); the simulation itself prints with `println!`.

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

Pressing LMB, `K` or `R` also unpauses.

### What you see

Everything is drawn with gizmos, every frame.

| Gizmo | Meaning |
|---|---|
| Grey rectangle | The box, 1120 × 680 cm, centred on the origin |
| White circle | The particle, `RADIUS = 15` |
| Grey ghost *(paused only)* | Inertial prediction `pos + (pos − prev)`: where the next step goes before forces |
| Yellow ring and arrow *(while grabbed)* | The current gap as a velocity, drawn as 0.15 s of travel |
| Orange arrow, left of the particle | Gravity, at `FORCE_SCALE = 0.07` units per force unit |
| Green arrow, right of the particle | Drag, offset so it never hides under gravity |
| Tomato arrow into the contact point | Last contact: incoming displacement `pos − prev`, scaled by contact zoom |
| Blue arrow out of the contact point | Last contact: displacement after restitution and friction |
| Faint legs | Normal and tangential components of both |
| Lime dot | The contact point |

### Console output

| Line | When |
|---|---|
| `seed = …` | At startup. The kick RNG is xorshift64\* seeded from the clock. Replaying a seed means hard-coding it in `Rng::from_clock`; there is no flag yet |
| `t = 1.0000 s   drop = …` | Once, one second of simulated time after startup or `R` (the free-fall probe) |
| `contact  n_in = …` | Each time freeze-on-contact fires |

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

This is why dragging needs no velocity bookkeeping. `step` sets
`prev = old_pos`; writing only `pos` widens the gap by exactly the cursor's
motion, and that gap *is* the velocity. The yellow arrow reads it directly.

Release does one extra thing. A single step's gap is jittery, so `apply_grab`
averages the last `THROW_HISTORY = 4` cursor displacements, caps the result at
`MAX_SPEED`, and writes it back as `prev = pos − v·h`. That write is the third
row of the table.

The impulse row is the impulse–momentum theorem with `v` eliminated:

```
J = mΔv   and   Δv = −Δprev/h   ⟹   prev -= J / m * h
```

`K` applies a `KICK = 500` impulse in a random direction this way.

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

With the current `DRAG_K = 0.01`, though, `v_term = mg/k ≈ 98 000 cm/s`, far
beyond anything the box allows. At floor impact drag is about 1% of gravity, and
the green arrow stays under a pixel long. Raise `DRAG_K` to around 2
(`v_term ≈ 490 cm/s`) to actually watch it happen.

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
- **Throws are capped at `0.9 · RADIUS / h`**, which is 864 cm/s at 64 Hz.
  Above `RADIUS / h`, one step moves the particle further than its own radius.
  These walls cannot actually be tunnelled, though. Each is a half-space test
  (`gap < 0` anywhere past the plane), so any overshoot is projected back. A
  drop from `START` already reaches about 1050 cm/s at the floor, and kicks
  are not capped at all. What large steps cost here is energy, through the
  clamp above. Tunnelling becomes real with thin obstacles (Stage 6), where
  `RADIUS / h` is the threshold that matters.

### Units

1 world unit = 1 cm, 1 mass unit = 1 kg, so `g ≈ 981`. Stated once at the top
of the file until Stage 7 replaces it with `uom`.

Forces therefore come out in kg·cm/s², which is 0.01 N. The code and this
README call them newtons for short.

| Constant | Value | Meaning |
|---|---|---|
| `FIXED_HZ` | 64 | Physics rate, `H = 1/64` s |
| `GRAVITY` | (0, −981) | cm/s² |
| `DRAG_K` | 0.01 | Linear drag coefficient |
| `RESTITUTION` | 0.96 | Normal displacement ratio on contact |
| `FRICTION` | 0.02 | Fraction of tangential displacement removed per contact step |
| `MASS`, `RADIUS` | 1, 15 | kg, cm |
| `LEFT`/`RIGHT`, `BOTTOM`/`TOP` | ±560, ±340 | Box walls, cm |
| `START`, `START_VEL` | (−360, 240), (240, 0) | Reset state, cm and cm/s |
| `KICK` | 500 | Impulse magnitude for `K` |
| `MAX_SPEED` | `0.9 · RADIUS / H` = 864 | Throw speed cap, cm/s |
| `THROW_HISTORY` | 4 | Steps averaged when inferring a throw |

---

## Architecture

### Code map

Everything is in `src/main.rs`.

| Schedule | Systems, chained in order |
|---|---|
| `Startup` | `setup` spawns the `Camera2d` |
| `FixedUpdate` (64 Hz) | `step` → `apply_grab` |
| `Update` | `read_pointer` → `controls` → `draw_world` → `draw_forces` → `draw_contact` |

| Resource | Holds |
|---|---|
| `Particle` | `pos`, `prev`, `mass`. There is no velocity field |
| `Forces` | Gravity and drag, kept separately, plus their on/off toggles |
| `Sim` | Pause, single step, freeze-on-contact with edge detection, contact zoom |
| `Pointer` | Cursor in world space, latched press and release, throw history |
| `LastContact` | The last contact's point, normal, and incoming and outgoing displacement |
| `Probe` | Elapsed time for the one-shot free-fall probe |
| `Rng` | xorshift64\* state for kicks |

### Resources, not entities

Physics state lives in resources; Bevy's ECS handles the scene. Today that is
only the camera; obstacles and UI handles come later.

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

**Free fall.** From rest, the drop after 1.0 s should be `½gt² = 490.5`. Turn
drag off (`2`), then reset (`R`) for the clean number. The probe measures from
`START` and fires once per reset, so its number means nothing after a mouse
spawn.

Verlet's recurrence is *exact* for constant acceleration (truncation error is
O(h⁴), and the fourth derivative of a quadratic is zero), but only if both
starting points are exact. The start state seeds `prev = START − v₀·h`. That
drops the `½ah²` term of the backward expansion and acts as a stray initial
velocity of `½ah`. So the probe currently reports:

```
t = 1.0000 s   drop = 498.164   expected = 490.500   error = 7.66e0
```

The error is `½g·h·t`: first order in `h`, not machine precision. Seeding
`prev = START − v₀·h + ½·g·h²` makes it vanish.

**Rate independence.** Change `FIXED_HZ` from 64 to 32. Once the start is
seeded correctly, the drop must be identical. Today the error doubles to
`15.3`, and that is exactly what this test is for. A wrong start state, like a
missing `h²`, still prints *a* number, just a rate-dependent one.

**Restitution.** Freeze-on-contact prints the normal components:

```
contact  n_in = -6.1234  n_out = +5.8785  ratio = 0.9600  (e = 0.9600)
```

The ratio equals `RESTITUTION` by construction, so this checks the sign and
the projection, not the physics. A sign error shows up here and nowhere in the
picture. `n_in` is measured after the positional clamp, so the energy the clamp
discards does not show up in the ratio.

**Galileo's odd numbers.** Log `y` at equal intervals and difference the
values. Gaps go as 1 : 3 : 5 : 7, which checks the *shape* of the motion rather
than a single point. Use intervals of about 0.25 s: the box allows only about
1.07 s of fall from `START`. The startup offset above adds the same `½g·h·Δt`
to every gap, so this check also sharpens once the seed is fixed.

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