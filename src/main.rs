//! Mechanics Bevy Lab — a single particle, Verlet integration.
//!
//! Mouse
//!   LMB press    spawn the particle at the cursor, dead (pos == prev)
//!   LMB drag     particle follows the cursor
//!   LMB release  throw — the velocity is inferred from the drag, not computed
//!
//! Keys
//!   Space   pause / resume
//!   .       advance one fixed step while paused
//!   B       toggle freeze-on-contact
//!   1 / 2   toggle gravity / drag
//!   [ / ]   contact vector zoom
//!   K       random impulse kick
//!   R       reset to the start state

use bevy::color::palettes::css;
use bevy::prelude::*;
use std::collections::VecDeque;
use std::time::{SystemTime, UNIX_EPOCH};

// --- Units: 1 world unit = 1 cm, 1 mass unit = 1 kg ---------------------
const GRAVITY: Vec2 = Vec2::new(0.0, -981.0); // cm/s^2
const DRAG_K: f32 = 0.01;

/// Tangential damping on contact. 0.0 = frictionless, 1.0 = instant stop.
const FRICTION: f32 = 0.02;
/// e = v_out / v_in along the normal. Energy scales as e^2, so the NUMBER of
/// bounces before rest depends on this alone — not on how hard you throw.
const RESTITUTION: f32 = 0.96;

const TOP: f32 = 340.0;
const BOTTOM: f32 = -340.0;
const LEFT: f32 = -560.0;
const RIGHT: f32 = 560.0;

const MASS: f32 = 1.0;
const RADIUS: f32 = 15.0;
const FIXED_HZ: f64 = 64.0;
const H: f32 = 1.0 / FIXED_HZ as f32;

const START: Vec2 = Vec2::new(-360.0, 240.0);
const START_VEL: Vec2 = Vec2::new(240.0, 0.0);

const FORCE_SCALE: f32 = 0.07; // world units per newton
const KICK: f32 = 500.0; // N·s

/// Displacement per step is v*h. Once that exceeds RADIUS the particle can
/// cross a wall entirely between steps, the penetration test never fires, and
/// it escapes. 0.9 of the limit leaves a little headroom.
const MAX_SPEED: f32 = RADIUS / H * 0.9;

/// Steps averaged when inferring the throw. One raw step is jittery; too many
/// smears a flick into a nudge.
const THROW_HISTORY: usize = 4;

/// Walls as (outward normal, plane offset). Valid region is
/// `normal.dot(pos) - offset >= RADIUS`. Nothing here mentions x or y — swap
/// in a diagonal normal and every line still works.
const WALLS: [(Vec2, f32); 4] = [
    (Vec2::Y, BOTTOM),
    (Vec2::NEG_Y, -TOP),
    (Vec2::X, LEFT),
    (Vec2::NEG_X, -RIGHT),
];

// ---------------------------------------------------------------------------
// Resources
// ---------------------------------------------------------------------------

#[derive(Resource)]
struct Particle {
    pos: Vec2,
    prev: Vec2,
    mass: f32,
}

impl Default for Particle {
    fn default() -> Self {
        Self {
            pos: START,
            // Velocity lives in the gap. Displacing `prev` backwards by v*h
            // IS the initial velocity — there is nothing else to set.
            prev: START - START_VEL * H,
            mass: MASS,
        }
    }
}

impl Particle {
    /// Spawned dead: pos == prev means zero velocity.
    fn at(pos: Vec2) -> Self {
        Self {
            pos,
            prev: pos,
            mass: MASS,
        }
    }

    fn velocity(&self) -> Vec2 {
        (self.pos - self.prev) / H
    }

    /// J = mΔv, and v ∝ (pos - prev), so an impulse moves `prev` backwards
    /// and never touches `pos`.
    fn apply_impulse(&mut self, j: Vec2) {
        self.prev -= j / self.mass * H;
    }
}

/// One field per force, not a single sum. A single net arrow says the particle
/// is being pulled somewhere; two colour-coded arrows say drag is climbing
/// toward cancelling gravity.
#[derive(Resource, Default)]
struct Forces {
    gravity: Vec2,
    drag: Vec2,
    gravity_on: bool,
    drag_on: bool,
}

impl Forces {
    fn enabled() -> Self {
        Self {
            gravity_on: true,
            drag_on: true,
            ..default()
        }
    }

    fn net(&self) -> Vec2 {
        self.gravity + self.drag
    }
}

#[derive(Resource)]
struct Sim {
    paused: bool,
    step_once: bool,
    break_on_contact: bool,
    /// Edge detection. Without it, resuming from a freeze re-triggers on the
    /// next step (the particle is still on the surface) and Space feels broken.
    was_touching: bool,
    contact_zoom: f32,
}

impl Default for Sim {
    fn default() -> Self {
        Self {
            paused: false,
            step_once: false,
            break_on_contact: true,
            was_touching: false,
            contact_zoom: 4.0,
        }
    }
}

#[derive(Resource, Default)]
struct Pointer {
    world: Option<Vec2>,
    grabbed: bool,
    /// Latched in Update, consumed in FixedUpdate. `just_pressed` is true for
    /// one FRAME, and FixedUpdate may run zero times that frame — reading it
    /// directly from the fixed schedule drops clicks.
    press: bool,
    release: bool,
    history: VecDeque<Vec2>,
}

/// The last contact, kept so the renderer can draw it after the fact. Contact
/// vectors exist for one step; without this they are gone before you can look.
#[derive(Resource, Default)]
struct LastContact {
    active: bool,
    point: Vec2,
    normal: Vec2,
    /// `pos - prev` on arrival, before any response.
    incoming: Vec2,
    /// `pos - prev` after restitution and friction.
    outgoing: Vec2,
}

#[derive(Resource, Default)]
struct Probe {
    elapsed: f32,
    reported: bool,
}

/// xorshift64*. No dependency, and printing the seed makes any interesting run
/// reproducible — which matters more in a lab than convenience does.
#[derive(Resource)]
struct Rng {
    state: u64,
}

impl Rng {
    fn from_clock() -> Self {
        let seed = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0x2545_F491);
        println!("seed = {seed}");
        Self { state: seed | 1 }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.state = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    fn unit(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 / (1u64 << 24) as f32
    }

    fn range(&mut self, lo: f32, hi: f32) -> f32 {
        lo + (hi - lo) * self.unit()
    }
}

fn clamp_to_box(p: Vec2) -> Vec2 {
    Vec2::new(
        p.x.clamp(LEFT + RADIUS, RIGHT - RADIUS),
        p.y.clamp(BOTTOM + RADIUS, TOP - RADIUS),
    )
}

// ---------------------------------------------------------------------------

fn main() {
    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "Mechanics Bevy Lab — particle (Verlet)".to_string(),
                resolution: (1280, 800).into(),
                ..default()
            }),
            ..default()
        }))
        .insert_resource(ClearColor(Color::srgb(0.055, 0.06, 0.075)))
        .insert_resource(Time::<Fixed>::from_seconds(1.0 / FIXED_HZ))
        .insert_resource(Forces::enabled())
        .insert_resource(Rng::from_clock())
        .init_resource::<Particle>()
        .init_resource::<Sim>()
        .init_resource::<Pointer>()
        .init_resource::<LastContact>()
        .init_resource::<Probe>()
        .add_systems(Startup, setup)
        // Grab runs AFTER collisions: the cursor must win against the walls,
        // or the particle lags behind the pointer near a boundary.
        .add_systems(FixedUpdate, (step, apply_grab).chain())
        .add_systems(
            Update,
            (
                read_pointer,
                controls,
                draw_world,
                draw_forces,
                draw_contact,
            )
                .chain(),
        )
        .run();
}

fn setup(mut commands: Commands) {
    commands.spawn(Camera2d);
}

// ---------------------------------------------------------------------------
// Physics
// ---------------------------------------------------------------------------

fn step(
    mut p: ResMut<Particle>,
    mut f: ResMut<Forces>,
    mut sim: ResMut<Sim>,
    mut contact: ResMut<LastContact>,
    mut probe: ResMut<Probe>,
    ptr: Res<Pointer>,
    time: Res<Time<Fixed>>,
) {
    if sim.paused && !sim.step_once {
        return;
    }
    sim.step_once = false;

    let h = time.delta_secs();
    let v = (p.pos - p.prev) / h;

    // --- forces, each kept separately for the renderer ---
    f.gravity = if f.gravity_on {
        GRAVITY * p.mass
    } else {
        Vec2::ZERO
    };
    f.drag = if f.drag_on { -DRAG_K * v } else { Vec2::ZERO };

    // --- integrate ---
    //   x(t+h) = 2x - x(t-h) + h²a,  which is pos + (pos - prev) + a*h*h.
    //   No ½ on the acceleration: the ½h²a terms appear in BOTH Taylor
    //   expansions with the same sign, so adding them gives h²a.
    let a = f.net() / p.mass;
    let next = p.pos + (p.pos - p.prev) + a * h * h;
    p.prev = p.pos;
    p.pos = next;

    // --- contact ---
    let mut touching = false;
    for (normal, offset) in WALLS {
        let gap = normal.dot(p.pos) - offset - RADIUS;
        if gap >= 0.0 {
            continue;
        }
        touching = true;

        // 1. positional correction — put the particle on the surface
        p.pos += normal * -gap;

        // 2. velocity response, entirely by relocating `prev`
        let d = p.pos - p.prev;
        let d_normal = normal * normal.dot(d);
        let d_tangent = d - d_normal;
        let response = d_tangent * (1.0 - FRICTION) - d_normal * RESTITUTION;
        p.prev = p.pos - response;

        contact.active = true;
        contact.point = p.pos;
        contact.normal = normal;
        contact.incoming = d;
        contact.outgoing = response;

        // Freeze AFTER the response, so the frozen frame holds both vectors.
        // Suppressed while dragging, or scraping a wall freezes constantly.
        if sim.break_on_contact && !sim.was_touching && !ptr.grabbed {
            sim.paused = true;

            let n_in = normal.dot(d);
            let n_out = normal.dot(response);
            println!(
                "contact  n_in = {:+.4}  n_out = {:+.4}  ratio = {:.4}  (e = {:.4})",
                n_in,
                n_out,
                (n_out / n_in).abs(),
                RESTITUTION
            );
        }
    }
    sim.was_touching = touching;

    // --- free-fall probe (only meaningful with drag off and no bounce yet) ---
    probe.elapsed += h;
    if !probe.reported && probe.elapsed >= 1.0 {
        probe.reported = true;
        let drop = START.y - p.pos.y;
        let expected = 0.5 * GRAVITY.y.abs() * probe.elapsed * probe.elapsed;
        println!(
            "t = {:.4} s   drop = {:.3}   expected = {:.3}   error = {:.2e}",
            probe.elapsed,
            drop,
            expected,
            (drop - expected).abs()
        );
    }
}

/// Mouse spawn, drag, and throw.
///
/// The throw velocity is never computed from mouse tracking. `step` has just
/// set `prev = old_pos`; writing only `pos` widens the gap by exactly the
/// cursor's motion, and that gap IS the velocity. Release simply stops
/// overriding.
fn apply_grab(mut p: ResMut<Particle>, mut ptr: ResMut<Pointer>, mut sim: ResMut<Sim>) {
    let cursor = ptr.world.map(clamp_to_box);

    if ptr.press {
        ptr.press = false;
        if let Some(c) = cursor {
            *p = Particle::at(c);
            ptr.grabbed = true;
            ptr.history.clear();
            sim.paused = false;
            sim.was_touching = false;
        }
    }

    if ptr.release {
        ptr.release = false;
        if ptr.grabbed {
            ptr.grabbed = false;

            let n = ptr.history.len().max(1) as f32;
            let mut v = ptr.history.iter().copied().sum::<Vec2>() / n / H;
            if v.length() > MAX_SPEED {
                v = v.normalize_or_zero() * MAX_SPEED;
            }
            p.prev = p.pos - v * H;
        }
    }

    if ptr.grabbed {
        if let Some(c) = cursor {
            let before = p.pos;
            p.pos = c;

            ptr.history.push_back(c - before);
            while ptr.history.len() > THROW_HISTORY {
                ptr.history.pop_front();
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Input
// ---------------------------------------------------------------------------

fn read_pointer(
    camera: Single<(&Camera, &GlobalTransform)>,
    window: Single<&Window>,
    buttons: Res<ButtonInput<MouseButton>>,
    mut ptr: ResMut<Pointer>,
) {
    let (camera, cam_tf) = *camera;
    ptr.world = window
        .cursor_position()
        .and_then(|s| camera.viewport_to_world_2d(cam_tf, s).ok());

    if buttons.just_pressed(MouseButton::Left) {
        ptr.press = true;
    }
    if buttons.just_released(MouseButton::Left) {
        ptr.release = true;
    }
}

fn controls(
    keys: Res<ButtonInput<KeyCode>>,
    mut sim: ResMut<Sim>,
    mut f: ResMut<Forces>,
    mut p: ResMut<Particle>,
    mut probe: ResMut<Probe>,
    mut contact: ResMut<LastContact>,
    mut rng: ResMut<Rng>,
) {
    if keys.just_pressed(KeyCode::Space) {
        sim.paused = !sim.paused;
    }
    if keys.just_pressed(KeyCode::Period) {
        sim.step_once = true;
    }
    if keys.just_pressed(KeyCode::KeyB) {
        sim.break_on_contact = !sim.break_on_contact;
    }
    if keys.just_pressed(KeyCode::Digit1) {
        f.gravity_on = !f.gravity_on;
    }
    if keys.just_pressed(KeyCode::Digit2) {
        f.drag_on = !f.drag_on;
    }
    if keys.just_pressed(KeyCode::BracketLeft) {
        sim.contact_zoom = (sim.contact_zoom - 1.0).max(1.0);
    }
    if keys.just_pressed(KeyCode::BracketRight) {
        sim.contact_zoom = (sim.contact_zoom + 1.0).min(30.0);
    }
    if keys.just_pressed(KeyCode::KeyK) {
        let angle = rng.range(0.0, std::f32::consts::TAU);
        p.apply_impulse(Vec2::from_angle(angle) * KICK);
        sim.paused = false;
    }
    if keys.just_pressed(KeyCode::KeyR) {
        *p = Particle::default();
        *probe = Probe::default();
        *contact = LastContact::default();
        sim.paused = false;
        sim.was_touching = false;
    }
}

// ---------------------------------------------------------------------------
// Rendering — all from Update, at frame rate
// ---------------------------------------------------------------------------

fn draw_world(p: Res<Particle>, sim: Res<Sim>, ptr: Res<Pointer>, mut gizmos: Gizmos) {
    gizmos.rect_2d(
        Vec2::new((LEFT + RIGHT) * 0.5, (TOP + BOTTOM) * 0.5),
        Vec2::new(RIGHT - LEFT, TOP - BOTTOM),
        Color::srgb(0.25, 0.28, 0.34),
    );

    gizmos.circle_2d(p.pos, RADIUS, Color::WHITE);

    // Where the particle is about to go. Seeing the prediction before it
    // happens is the clearest confirmation the response was right.
    if sim.paused {
        gizmos.circle_2d(p.pos + (p.pos - p.prev), RADIUS * 0.7, css::GRAY);
    }

    // The throw vector, growing as you swing the mouse. Watching the particle
    // leave along exactly this arrow is the whole paradigm made visible.
    if ptr.grabbed {
        gizmos.circle_2d(p.pos, RADIUS + 6.0, css::YELLOW);
        gizmos.arrow_2d(p.pos, p.pos + p.velocity() * 0.15, css::YELLOW);
    }
}

fn draw_forces(p: Res<Particle>, f: Res<Forces>, mut gizmos: Gizmos) {
    // Gravity and drag are exactly antiparallel. From one origin they overlap
    // into a single arrow of ambiguous length, so offset them.
    let off = Vec2::new(RADIUS + 4.0, 0.0);

    if f.gravity.length_squared() > 1.0 {
        let base = p.pos - off;
        gizmos.arrow_2d(base, base + f.gravity * FORCE_SCALE, css::ORANGE);
    }
    if f.drag.length_squared() > 1.0 {
        let base = p.pos + off;
        gizmos.arrow_2d(base, base + f.drag * FORCE_SCALE, css::MEDIUM_SPRING_GREEN);
    }
}

fn draw_contact(c: Res<LastContact>, sim: Res<Sim>, mut gizmos: Gizmos) {
    if !c.active {
        return;
    }
    // A gap is one step's displacement — a few units. At 1:1 it is smaller
    // than the particle, hence the zoom.
    let s = sim.contact_zoom;
    let faint = Color::srgb(0.45, 0.47, 0.52);

    let start = c.point - c.incoming * s;
    let in_normal = c.normal * c.normal.dot(c.incoming);
    let in_tangent = c.incoming - in_normal;

    gizmos.line_2d(start, start + in_tangent * s, faint);
    gizmos.line_2d(start + in_tangent * s, c.point, faint);
    gizmos.arrow_2d(start, c.point, css::TOMATO);

    let out_normal = c.normal * c.normal.dot(c.outgoing);
    let out_tangent = c.outgoing - out_normal;
    gizmos.line_2d(c.point, c.point + out_tangent * s, faint);
    gizmos.line_2d(c.point + out_tangent * s, c.point + c.outgoing * s, faint);
    gizmos.arrow_2d(c.point, c.point + c.outgoing * s, css::DODGER_BLUE);

    gizmos.circle_2d(c.point, 3.0, css::LIME);
}