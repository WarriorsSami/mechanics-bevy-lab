use bevy::prelude::*;

fn setup(mut commands: Commands) {
    commands.spawn(Camera2d);
}

fn draw(
    camera: Single<(&Camera, &GlobalTransform)>,
    window: Single<&Window>,
    mut gizmos: Gizmos
) {
    let (camera, camera_transform) = *camera;
    let Some(cursor) = window.cursor_position() else { return; };
    let Ok(world) = camera.viewport_to_world_2d(camera_transform, cursor) else { return; };
    gizmos.circle_2d(world, 20.0, Color::WHITE);
}

fn main() {
    App::new()
        .add_plugins(DefaultPlugins)
        .add_systems(Startup, setup)
        .add_systems(Update, draw)
        .run();
}
