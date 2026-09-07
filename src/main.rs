use bevy::prelude::*;

// Units
const GRAVITY: Vec2 = Vec2::new(0.0, -981.0); // cm/s^2
const START: Vec2 = Vec2::new(0.0, 300.0);
const FIXED_HZ: f64 = 64.0;

#[derive(Resource)]
struct Particle {
    pos: Vec2,
    prev: Vec2,
}

impl Default for Particle {
    fn default() -> Self {
        Self {
            pos: START,
            prev: START,
        }
    }
}

#[derive(Resource, Default)]
struct Probe {
    elapsed: f32,
    reported: bool,
}

fn setup(mut commands: Commands) {
    commands.spawn(Camera2d);
}

// Verlet integration
fn step(mut p: ResMut<Particle>, mut probe: ResMut<Probe>, time: Res<Time<Fixed>>) {
    let h = time.delta_secs();

    let next = p.pos + (p.pos - p.prev) + GRAVITY * h * h;
    p.prev = p.pos;
    p.pos = next;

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

fn draw(p: Res<Particle>, mut gizmos: Gizmos) {
    gizmos.line_2d(
        Vec2::new(-600.0, START.y),
        Vec2::new(600.0, START.y),
        Color::srgb(0.25, 0.28, 0.34),
    );
    gizmos.circle_2d(p.pos, 8.0, Color::WHITE);
}

fn reset(keys: Res<ButtonInput<KeyCode>>, mut p: ResMut<Particle>, mut probe: ResMut<Probe>) {
    if keys.just_pressed(KeyCode::KeyR) {
        *p = Particle::default();
        *probe = Probe::default();
    }
}

fn main() {
    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "Mechanics Bevy Lab - Falling particle using Verlet integration".to_string(),
                resolution: (1280, 800).into(),
                ..default()
            }),
            ..default()
        }))
        .insert_resource(ClearColor(Color::srgb(0.055, 0.06, 0.075)))
        .insert_resource(Time::<Fixed>::from_seconds(1.0 / FIXED_HZ))
        .init_resource::<Particle>()
        .init_resource::<Probe>()
        .add_systems(Startup, setup)
        .add_systems(FixedUpdate, step)
        .add_systems(Update, (reset, draw))
        .run();
}
