//! A truck built from vehicle parts, on bumpy ground (`-- truck`, WIs 3623, 3631).
//!
//! It drives and draws the shipped craft [`BLUEPRINT`], which the workshop also opens. The rover core
//! drives it as it does in `-- rover`, and [`crate::vehicle_render`] places its parts from the simulated
//! wheels in each frame.
//!
//! Controls: `W`/`S` throttle and reverse · `A`/`D` steer · `Space` brake · `P` pause · middle-drag and
//! wheel look round. `-- truck demo` drives itself through [`demo_controls`].

use std::path::Path;

use bevy::asset::RenderAssetUsages;
use bevy::math::{Affine2, DQuat, DVec3};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::pbr::{DistanceFog, FogFalloff};
use bevy::prelude::*;

use sounding_sim::library;
use sounding_sim::powertrain::RoverPowertrain;
use sounding_sim::rover::{assemble_rover, Rover, SUBSTEP_DT};
use sounding_sim::sim::SimClock;
use sounding_sim::telemetry::RoverTelemetry;
use sounding_sim::terrain::Terrain;
use sounding_sim::voxel::VoxelCraft;

use crate::bus::GroundedRover;
use crate::rover_scene::{
    MAX_SUBSTEPS, ROVER_BRAKE_PER_KG, ROVER_GRAVITY, ROVER_STEER, STEER_RATE, STEER_SPEED_REF,
};
use crate::scene_cam::{orbit_follow_input, orbit_offset, OrbitFollowCam};
use crate::vehicle_render::{
    fill_meshes, load_catalogue_or_stop, Piece, Placer, RunningGear, VehicleDrawer, VehicleParts,
    VehicleRoot,
};
use crate::voxel_skin::load_repeat;

/// The shipped craft it drives, in the content folder.
const BLUEPRINT: &str = "blueprints/truck.json";

/// Seconds the demo stands still before it drives, while the parts load.
const DEMO_START: f64 = 5.0;
/// Seconds after its start that the demo brakes, and that it has stopped and is shown from all round.
const DEMO_BRAKE: f64 = 18.0;
const DEMO_STOPPED: f64 = 20.0;

/// Ground mesh: quads per wavelength, and how many wavelengths it reaches from the truck.
const GROUND_QUADS: i32 = 28;
const GROUND_REACH: i32 = 8;
const GROUND_TILE: f64 = 3.5;

const SKY: Color = Color::srgb(0.62, 0.70, 0.78);

/// What the driver asks for.
#[derive(Clone, Copy, Default)]
struct Controls {
    throttle: f64,
    steer: f64,
    brake: bool,
}

/// The craft, the rover it assembles into, and the ground.
#[derive(Resource)]
struct Truck {
    craft: VoxelCraft,
    rover: Rover,
    /// The vehicle part each wheel came from.
    wheel_parts: Vec<Option<u32>>,
    drive: Vec<usize>,
    steer: Vec<usize>,
    powertrain: RoverPowertrain,
    terrain: Terrain,
    /// The craft's centre of mass, in its own frame.
    com: DVec3,
    /// How far each wheel has turned (rad); the rover core keeps only the rate.
    spin: Vec<f64>,
    controls: Controls,
    steer_input: f64,
    accumulator: f64,
    /// Simulated seconds.
    time: f64,
}

/// Loads the shipped truck.
fn load_craft(content: &Path) -> Result<VoxelCraft, String> {
    let path = content.join(BLUEPRINT);
    library::load_craft(&path).map_err(|e| format!("{}: {e}", path.display()))
}

impl Truck {
    /// The craft just above `terrain` at the world's origin, turned `heading` radians to the left. An
    /// error if it is not a rover.
    fn new(craft: VoxelCraft, terrain: Terrain, heading: f64) -> Result<Self, String> {
        let com = craft.mass_properties().map(|mp| mp.center_of_mass);
        let com = com.ok_or("the truck is empty")?;
        let spawn = DVec3::new(0.0, terrain.height(0.0, 0.0) + com.y + 0.1, 0.0);
        let asm = assemble_rover(&craft, spawn, ROVER_GRAVITY).ok_or("the truck has no wheels")?;
        let mut rover = asm.rover;
        rover.body.orientation = DQuat::from_rotation_y(heading);
        Ok(Self {
            craft,
            spin: vec![0.0; rover.wheels.len()],
            rover,
            wheel_parts: asm.wheel_parts,
            drive: asm.drive,
            steer: asm.steer,
            powertrain: asm.powertrain,
            terrain,
            com,
            controls: Controls::default(),
            steer_input: 0.0,
            accumulator: 0.0,
            time: 0.0,
        })
    }

    /// The scene's ground: bumps about as long as four wheelbases, so an axle climbs one while the
    /// other comes off the last and the two twist against each other.
    fn ground() -> Terrain {
        Terrain {
            amplitude: 0.5,
            wavelength: 14.0,
            ..default()
        }
    }

    /// Runs the rover for `dt` seconds under the controls, as `-- rover` does.
    fn advance(&mut self, dt: f64) {
        let step = STEER_RATE * dt;
        self.steer_input += (self.controls.steer - self.steer_input).clamp(-step, step);
        let speed = self.rover.body.velocity.length();
        let lock = ROVER_STEER / (1.0 + speed / STEER_SPEED_REF);
        self.rover.set_steer(self.steer_input, lock, &self.steer);
        let brake = if self.controls.brake {
            self.rover.body.mass * ROVER_BRAKE_PER_KG
        } else {
            0.0
        };
        self.accumulator += dt;
        let mut substeps = 0;
        while self.accumulator >= SUBSTEP_DT && substeps < MAX_SUBSTEPS {
            let torque = self
                .powertrain
                .drive_torque(self.controls.throttle, SUBSTEP_DT);
            for (i, w) in self.rover.wheels.iter_mut().enumerate() {
                w.drive_torque = if self.drive.contains(&i) { torque } else { 0.0 };
                w.brake = brake;
            }
            self.rover.step(&self.terrain, SUBSTEP_DT);
            for (turn, w) in self.spin.iter_mut().zip(&self.rover.wheels) {
                *turn += w.spin * SUBSTEP_DT;
            }
            self.accumulator -= SUBSTEP_DT;
            self.time += SUBSTEP_DT;
            substeps += 1;
        }
    }

    /// The craft's frame in the world, drawn relative to the rover's centre of mass.
    fn root(&self) -> Transform {
        let q = self.rover.body.orientation;
        Transform {
            translation: -(q * self.com).as_vec3(),
            rotation: q.as_quat(),
            scale: Vec3::ONE,
        }
    }

    fn gear(&self) -> RunningGear {
        RunningGear::of(
            &self.craft,
            &self.rover,
            self.com,
            &self.wheel_parts,
            &self.spin,
        )
    }
}

/// What the demo's driver does `t` seconds after it starts, at `speed` (m/s): over the bumps at an angle,
/// a turn each way, over them again, and a stop.
fn demo_controls(t: f64, speed: f64) -> Controls {
    let (hold, steer) = match t {
        t if t < 0.0 => (0.0, 0.0),
        t if t < 4.0 => (5.0, 0.0),
        t if t < 8.0 => (4.0, 1.0),
        t if t < 12.0 => (4.0, -1.0),
        t if t < DEMO_BRAKE => (6.0, 0.0),
        _ => (0.0, 0.0),
    };
    Controls {
        throttle: if hold > 0.0 {
            (0.15 * (hold - speed)).clamp(-0.3, 0.3)
        } else {
            0.0
        },
        steer,
        brake: t >= DEMO_BRAKE,
    }
}

/// Where the demo looks from `t` seconds after it starts, as [`OrbitFollowCam`]'s yaw (from behind the
/// truck, turning with it), pitch and distance.
fn demo_view(t: f64) -> (f32, f32, f32) {
    match t {
        t if t < 4.0 => (2.5, 0.22, 7.5),
        t if t < 8.0 => (0.6, 0.30, 8.0),
        t if t < 12.0 => (-2.2, 0.16, 6.5),
        t if t < 15.0 => (1.57, 0.02, 5.5),
        t if t < DEMO_STOPPED => (0.3, -0.05, 4.5),
        t => {
            let turn = (t - DEMO_STOPPED) as f32;
            (0.3 + 0.7 * turn, 0.05 + 0.06 * turn, 5.5)
        }
    }
}

/// The scene. With `demo` it drives itself.
pub struct TruckScenePlugin {
    pub demo: bool,
}

#[derive(Resource)]
struct Demo(bool);

#[derive(Component)]
struct GroundMesh;

#[derive(Component)]
struct Hud;

impl Plugin for TruckScenePlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<VehicleParts>()
            .insert_resource(Demo(self.demo))
            .insert_resource(ClearColor(SKY))
            .insert_resource(OrbitFollowCam {
                yaw: 0.5,
                pitch: 0.25,
                dist: 8.0,
                yaw_sign: -1.0,
                pitch_limit: 1.4,
                dist_min: 3.0,
                dist_max: 40.0,
            })
            .add_systems(
                Startup,
                (load_catalogue_or_stop, load_truck, setup, draw_truck).chain(),
            )
            .add_systems(
                Update,
                (crate::pause::toggle_pause, crate::pause::step_scene)
                    .chain()
                    .in_set(crate::frame_order::FrameSystems::SceneInput),
            )
            .add_systems(
                Update,
                (
                    drive_input,
                    step_truck,
                    publish_rover,
                    fill_meshes,
                    pose_truck,
                    orbit_follow_input,
                    follow_camera,
                    update_hud,
                )
                    .chain()
                    .in_set(crate::frame_order::FrameSystems::Scene),
            );
        crate::frame_order::order_frame_systems(app);
    }
}

/// Loads the truck, and stops the scene if it cannot.
fn load_truck(mut commands: Commands, parts: Res<VehicleParts>) {
    let truck =
        load_craft(&parts.content).and_then(|craft| Truck::new(craft, Truck::ground(), 0.7));
    commands.insert_resource(truck.unwrap_or_else(|e| panic!("{e}")));
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    assets: Res<AssetServer>,
    truck: Res<Truck>,
) {
    commands.spawn((
        Camera3d::default(),
        AmbientLight {
            brightness: 500.0,
            ..default()
        },
        DistanceFog {
            color: SKY,
            falloff: FogFalloff::Linear {
                start: 40.0,
                end: 105.0,
            },
            ..default()
        },
    ));
    commands.spawn((
        DirectionalLight {
            illuminance: 9_000.0,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_xyz(2.0, 9.0, 7.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    commands.spawn((
        Text::default(),
        TextFont {
            font_size: FontSize::Px(18.0),
            ..default()
        },
        Node {
            position_type: PositionType::Absolute,
            top: Val::Px(10.0),
            left: Val::Px(12.0),
            ..default()
        },
        Hud,
    ));
    let map = |kind: &str, srgb| {
        Some(load_repeat(
            &assets,
            format!("materials/rocky_ground_{kind}.png"),
            srgb,
        ))
    };
    commands.spawn((
        Mesh3d(meshes.add(ground_mesh(&truck.terrain))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color_texture: map("albedo", true),
            normal_map_texture: map("normal", false),
            metallic_roughness_texture: map("metallic_roughness", false),
            occlusion_texture: map("occlusion", false),
            uv_transform: Affine2::from_scale(Vec2::splat(1.0 / GROUND_TILE as f32)),
            perceptual_roughness: 1.0,
            metallic: 1.0,
            ..default()
        })),
        GroundMesh,
    ));
}

fn draw_truck(mut drawer: VehicleDrawer, truck: Res<Truck>) {
    drawer.draw(&truck.craft, &truck.gear(), truck.root(), (), ());
}

/// The ground round the world's origin. The bumps repeat every wavelength, so the mesh follows the truck
/// by whole wavelengths and stays on the surface the wheels touch.
fn ground_mesh(terrain: &Terrain) -> Mesh {
    let half = GROUND_QUADS * GROUND_REACH;
    let step = terrain.wavelength / GROUND_QUADS as f64;
    let row = (2 * half + 1) as u32;
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut uvs = Vec::new();
    for i in -half..=half {
        for j in -half..=half {
            let (x, z) = (i as f64 * step, j as f64 * step);
            positions.push(DVec3::new(x, terrain.height(x, z), z).as_vec3().to_array());
            normals.push(terrain.normal(x, z).as_vec3().to_array());
            uvs.push([x as f32, z as f32]);
        }
    }
    let mut indices = Vec::new();
    for i in 0..row - 1 {
        for j in 0..row - 1 {
            let a = i * row + j;
            indices.extend([a, a + 1, a + row, a + row, a + 1, a + row + 1]);
        }
    }
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uvs)
    .with_inserted_indices(Indices::U32(indices))
    .with_generated_tangents()
    .expect("the ground has normals and UVs")
}

fn drive_input(keys: Res<ButtonInput<KeyCode>>, demo: Res<Demo>, mut truck: ResMut<Truck>) {
    let axis = |plus, minus| f64::from(keys.pressed(plus)) - f64::from(keys.pressed(minus));
    truck.controls = if demo.0 {
        demo_controls(truck.time - DEMO_START, truck.rover.body.velocity.length())
    } else {
        Controls {
            throttle: axis(KeyCode::KeyW, KeyCode::KeyS),
            steer: axis(KeyCode::KeyA, KeyCode::KeyD),
            brake: keys.pressed(KeyCode::Space),
        }
    };
}

fn step_truck(time: Res<Time>, mut clock: ResMut<SimClock>, mut truck: ResMut<Truck>) {
    if let Some(dt) = crate::pause::frame_step_dt(&mut clock, &time) {
        truck.advance(dt);
    }
}

fn publish_rover(truck: Res<Truck>, mut grounded: ResMut<GroundedRover>) {
    grounded.0 = Some(RoverTelemetry::from_rover(&truck.rover));
}

#[allow(clippy::type_complexity)]
fn pose_truck(
    truck: Res<Truck>,
    mut root: Query<&mut Transform, (With<VehicleRoot>, Without<Piece>, Without<GroundMesh>)>,
    mut pieces: Query<(&Piece, &mut Transform), Without<GroundMesh>>,
    mut ground: Query<&mut Transform, With<GroundMesh>>,
) {
    for mut tf in &mut root {
        *tf = truck.root();
    }
    let gear = truck.gear();
    let placer = Placer::new(&truck.craft, &gear);
    for (piece, mut tf) in &mut pieces {
        if let Some(at) = placer.place(piece) {
            *tf = at;
        }
    }
    let at = truck.rover.body.position;
    let wavelength = truck.terrain.wavelength;
    let tile = |v: f64| (v / wavelength).round() * wavelength;
    for mut tf in &mut ground {
        tf.translation = (DVec3::new(tile(at.x), 0.0, tile(at.z)) - at).as_vec3();
    }
}

fn follow_camera(
    truck: Res<Truck>,
    demo: Res<Demo>,
    mut cam: ResMut<OrbitFollowCam>,
    mut camera: Query<&mut Transform, With<Camera3d>>,
) {
    if demo.0 {
        (cam.yaw, cam.pitch, cam.dist) = demo_view(truck.time - DEMO_START);
    }
    let forward = truck.rover.body.orientation * DVec3::Z;
    let behind = (-forward.x).atan2(-forward.z) as f32;
    for mut tf in &mut camera {
        *tf = Transform::from_translation(orbit_offset(behind + cam.yaw, cam.pitch, cam.dist))
            .looking_at(Vec3::ZERO, Vec3::Y);
    }
}

fn update_hud(truck: Res<Truck>, clock: Res<SimClock>, mut hud: Query<&mut Text, With<Hud>>) {
    for mut text in &mut hud {
        let speed = truck.rover.body.velocity.length();
        let paused = crate::pause::paused_banner(&clock);
        text.0 = format!("{speed:4.1} m/s{paused}");
    }
}

#[cfg(test)]
mod tests;
