//! A truck made of separate part files, drawn over a rover (`-- truck`, WI 3623).
//!
//! The rover core drives as it does in `-- rover`: a voxel chassis and four wheel stations, with the
//! same powertrain, steering and brakes. The voxels are not drawn. The truck's parts are drawn in their
//! place, mounted by `assets/models/truck/truck.json`, and the running gear is placed from the simulated
//! wheels in each frame ([`Truck::pose`]): the rover's four wheels move on their own, and the truck has
//! solid axles, so each axle is drawn through its two hubs.
//!
//! **Truck axes:** metres from the ground under the truck's middle, +X left, +Y up, +Z forward. The part
//! files use them as they are, without the correction the mechanical kit needs
//! ([`crate::parts::part_up_correction`]).
//!
//! Controls: `W`/`S` throttle and reverse · `A`/`D` steer · `Space` brake · `P` pause · middle-drag and
//! wheel look round. `-- truck demo` drives itself through [`demo_controls`].

use bevy::asset::RenderAssetUsages;
use bevy::gltf::GltfAssetLabel;
use bevy::math::{Affine2, DQuat, DVec3};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::pbr::{DistanceFog, FogFalloff};
use bevy::prelude::*;
use serde::Deserialize;

use sounding_sim::powertrain::RoverPowertrain;
use sounding_sim::rover::{assemble_rover, Rover, SUBSTEP_DT};
use sounding_sim::sim::SimClock;
use sounding_sim::telemetry::RoverTelemetry;
use sounding_sim::terrain::Terrain;
use sounding_sim::voxel::{Material, Part, PartKind, SuspensionSpec, Voxel, VoxelCraft};

use crate::bus::GroundedRover;
use crate::editor::WheelPreset;
use crate::rover_scene::{
    MAX_SUBSTEPS, ROVER_BRAKE_PER_KG, ROVER_GRAVITY, ROVER_STEER, STEER_RATE, STEER_SPEED_REF,
};
use crate::scene_cam::{orbit_follow_input, orbit_offset, OrbitFollowCam};
use crate::voxel_skin::load_repeat;

/// Where the parts mount and how the running gear is laid out, as the truck's own project writes it.
const LAYOUT: &str = include_str!("../assets/models/truck/truck.json");

/// Voxel cell size (m). An off-road wheel station at this size has the truck's wheel radius.
const CELL: f64 = 0.3;
/// Mass (kg) of the chassis voxels, the cab voxels, and each wheel's rim and tyre.
const CHASSIS_MASS: f64 = 1_800.0;
const CAB_MASS: f64 = 300.0;
const RIM_MASS: f64 = 35.0;
const TIRE_MASS: f64 = 40.0;
/// How far below its mount a wheel's axle sits when the truck stands still (m).
const STANDING_DROP: f64 = 0.079;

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

#[derive(Deserialize)]
struct Layout {
    axles: Axles,
    hull: Vec<HullBox>,
    springs: Springs,
    shocks: Shocks,
    outputs: Outputs,
    parts: Vec<PartEntry>,
}

#[derive(Deserialize)]
struct Axles {
    front: f32,
    rear: f32,
    hub_height: f32,
    track: f32,
}

/// A box as `[forward, left, up]`: its size, and its centre.
#[derive(Deserialize)]
struct HullBox {
    size: [f64; 3],
    at: [f64; 3],
}

#[derive(Deserialize)]
struct Springs {
    side: f32,
    eye_height: f32,
    drop: f32,
}

#[derive(Deserialize)]
struct Shocks {
    side: f32,
    axle_forward: f32,
    axle_height: f32,
    frame_forward: f32,
    frame_height: f32,
}

#[derive(Deserialize)]
struct Outputs {
    front: f32,
    rear: f32,
    height: f32,
    pinion_forward: f32,
    pinion_height: f32,
}

#[derive(Deserialize)]
struct PartEntry {
    name: String,
    /// The file to use in place of `name`'s, for a part with two models.
    scripted: Option<String>,
    at: [f64; 3],
    /// Degrees about the truck's left.
    #[serde(default)]
    rotate: f32,
    #[serde(default = "one")]
    scale: f32,
    #[serde(default)]
    both_sides: bool,
}

fn one() -> f32 {
    1.0
}

/// `[forward, left, up]` in the truck's axes.
fn place(v: [f64; 3]) -> DVec3 {
    DVec3::new(v[1], v[2], v[0])
}

/// A part's file. The steering wheel is the mechanical kit's, which the app already ships.
fn part_path(name: &str) -> String {
    match name {
        "kit_steering_wheel" => "models/parts/steering_wheel.glb".to_owned(),
        _ => format!("models/truck/{name}.glb"),
    }
}

/// A part of the running gear, which moves with the wheels. A corner counts front left, front right,
/// rear left, rear right; an end is 0 at the front.
#[derive(Component, Clone, Copy, Debug)]
enum Gear {
    Wheel(usize),
    Axle(usize),
    Spring(usize),
    ShockBody(usize),
    ShockRod(usize),
    Shaft(usize),
}

/// +1 for a corner on the left, -1 on the right.
fn side(corner: usize) -> f32 {
    if corner.is_multiple_of(2) {
        1.0
    } else {
        -1.0
    }
}

/// What the driver asks for.
#[derive(Clone, Copy, Default)]
struct Controls {
    throttle: f64,
    steer: f64,
    brake: bool,
}

/// The rover, the ground, and the layout the parts are drawn by.
#[derive(Resource)]
struct Truck {
    layout: Layout,
    rover: Rover,
    drive: Vec<usize>,
    steer: Vec<usize>,
    powertrain: RoverPowertrain,
    terrain: Terrain,
    /// The rover's centre of mass in the truck's axes.
    com: DVec3,
    /// How far each wheel has turned (rad); the rover core keeps only the rate.
    spin: [f64; 4],
    controls: Controls,
    steer_input: f64,
    accumulator: f64,
    /// Simulated seconds.
    time: f64,
}

/// The rover's voxel craft over the layout's two hull boxes (the chassis, then the cab), and the point of
/// the truck's axes at the lattice's origin.
fn build_craft(layout: &Layout) -> (VoxelCraft, DVec3) {
    let boxes = [CHASSIS_MASS, CAB_MASS].iter().zip(&layout.hull);
    let chassis = &layout.hull[0];
    let half = place(chassis.size) / 2.0;
    let low = place(chassis.at) - half;
    // Whole cells either side of the middle, so the craft balances left and right.
    let origin = DVec3::new(-(half.x / CELL).ceil() * CELL, low.y, low.z);
    let mut craft = VoxelCraft::new(CELL);
    for (&mass, b) in boxes {
        let centre = place(b.at) - origin;
        let half = place(b.size) / 2.0;
        let (a, z) = (
            ((centre - half) / CELL).round().as_ivec3(),
            ((centre + half) / CELL).round().as_ivec3(),
        );
        let mut cells = Vec::new();
        for y in a.y..z.y {
            for x in a.x..z.x {
                for f in a.z..z.z {
                    // A box more than one cell high is hollow, open to the box below.
                    let wall = x == a.x || x == z.x - 1 || f == a.z || f == z.z - 1;
                    if y == z.y - 1 || wall {
                        cells.push(IVec3::new(x, y, f));
                    }
                }
            }
        }
        let material = Material {
            density: mass / (cells.len() as f64 * CELL.powi(3)),
            ..Material::STEEL
        };
        craft
            .voxels
            .extend(cells.into_iter().map(|cell| Voxel { cell, material }));
    }
    let a = &layout.axles;
    for corner in 0..4 {
        let front = corner < 2;
        let mount = DVec3::new(
            (side(corner) * a.track) as f64,
            a.hub_height as f64 + STANDING_DROP,
            if front { a.front } else { a.rear } as f64,
        ) - origin;
        let kinds = [
            (
                RIM_MASS,
                PartKind::Rim(WheelPreset::OffRoad.rim(CELL, front)),
            ),
            (TIRE_MASS, PartKind::Tire(WheelPreset::OffRoad.tire(CELL))),
            (
                0.0,
                PartKind::Suspension(SuspensionSpec::for_cell_size(CELL)),
            ),
        ];
        craft.parts.extend(kinds.map(|(mass, kind)| Part {
            mount,
            mass,
            kind,
            station: Some(corner as u32),
        }));
    }
    (craft, origin)
}

impl Truck {
    /// The truck just above `terrain` at the world's origin, turned `heading` radians to the left.
    fn new(terrain: Terrain, heading: f64) -> Self {
        let layout: Layout = serde_json::from_str(LAYOUT).expect("truck.json fits the layout");
        let (craft, origin) = build_craft(&layout);
        let com = craft
            .mass_properties()
            .expect("the craft has voxels")
            .center_of_mass
            + origin;
        let spawn = DVec3::new(0.0, terrain.height(0.0, 0.0) + com.y + 0.1, 0.0);
        let asm = assemble_rover(&craft, spawn, ROVER_GRAVITY)
            .expect("the craft has four complete wheel stations");
        let mut rover = asm.rover;
        rover.body.orientation = DQuat::from_rotation_y(heading);
        Self {
            layout,
            rover,
            drive: asm.drive,
            steer: asm.steer,
            powertrain: asm.powertrain,
            terrain,
            com,
            spin: [0.0; 4],
            controls: Controls::default(),
            steer_input: 0.0,
            accumulator: 0.0,
            time: 0.0,
        }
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

    /// The truck's axes in the world, drawn relative to the rover's centre of mass.
    fn root(&self) -> Transform {
        let q = self.rover.body.orientation;
        Transform {
            translation: -(q * self.com).as_vec3(),
            rotation: q.as_quat(),
            scale: Vec3::ONE,
        }
    }

    /// Where a wheel's hub is, in the truck's axes. The axle drops along the world's up, not the truck's.
    fn hub(&self, corner: usize) -> Vec3 {
        let w = &self.rover.wheels[corner];
        let down = self.rover.body.orientation.inverse() * (DVec3::NEG_Y * w.axle_drop);
        (self.com + w.mount + down).as_vec3()
    }

    /// The middle of an axle and its turn, from the two hubs it runs through.
    fn axle(&self, end: usize) -> (Vec3, Quat) {
        let (left, right) = (self.hub(2 * end), self.hub(2 * end + 1));
        let x = (left - right).normalize();
        let y = Vec3::Z.cross(x).normalize();
        let turn = Quat::from_mat3(&Mat3::from_cols(x, y, x.cross(y)));
        ((left + right) / 2.0, turn)
    }

    /// Where a part of the running gear is drawn, in the truck's axes.
    fn pose(&self, gear: Gear) -> Transform {
        let l = &self.layout;
        let ends = [l.axles.front, l.axles.rear];
        let ways = [1.0, -1.0];
        let about =
            |turned: bool| Quat::from_rotation_y(if turned { std::f32::consts::PI } else { 0.0 });
        match gear {
            Gear::Wheel(c) => {
                let (_, turn) = self.axle(c / 2);
                let w = &self.rover.wheels[c];
                Transform {
                    translation: self.hub(c),
                    rotation: turn
                        * Quat::from_rotation_y((w.steer + w.steer_bias) as f32)
                        * Quat::from_rotation_x(
                            self.spin[c].rem_euclid(std::f64::consts::TAU) as f32
                        )
                        * about(side(c) < 0.0),
                    scale: Vec3::ONE,
                }
            }
            Gear::Axle(end) => {
                let (middle, turn) = self.axle(end);
                Transform::from_translation(middle).with_rotation(turn * about(end == 0))
            }
            Gear::Spring(c) => {
                let (middle, turn) = self.axle(c / 2);
                let seat = middle + turn * Vec3::new(side(c) * l.springs.side, 0.0, 0.0);
                let eye = l.springs.eye_height;
                Transform::from_xyz(side(c) * l.springs.side, eye, ends[c / 2]).with_scale(
                    Vec3::new(1.0, ((eye - seat.y - 0.085) / l.springs.drop).max(0.1), 1.0),
                )
            }
            Gear::ShockBody(c) | Gear::ShockRod(c) => {
                let (middle, turn) = self.axle(c / 2);
                let (s, way) = (&l.shocks, ways[c / 2]);
                let x = side(c) * s.side;
                let low = middle + turn * Vec3::new(x, s.axle_height, way * s.axle_forward);
                let high = Vec3::new(x, s.frame_height, ends[c / 2] + way * s.frame_forward);
                let lean = Quat::from_rotation_arc(Vec3::Y, (high - low).normalize());
                let at = if matches!(gear, Gear::ShockBody(_)) {
                    low
                } else {
                    high
                };
                Transform::from_translation(at).with_rotation(lean)
            }
            Gear::Shaft(end) => {
                let (middle, turn) = self.axle(end);
                let o = &l.outputs;
                let from = Vec3::new(0.0, o.height, [o.front, o.rear][end]);
                let to =
                    middle + turn * Vec3::new(0.0, o.pinion_height, -ways[end] * o.pinion_forward);
                Transform {
                    translation: from,
                    rotation: Quat::from_rotation_arc(Vec3::Z, (to - from).normalize()),
                    scale: Vec3::new(1.0, 1.0, from.distance(to)),
                }
            }
        }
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

/// The truck's axes, which every part hangs from.
#[derive(Component)]
struct TruckRoot;

#[derive(Component)]
struct GroundMesh;

#[derive(Component)]
struct Hud;

impl Plugin for TruckScenePlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(Truck::new(Truck::ground(), 0.7))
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
            .add_systems(Startup, setup)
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
    commands
        .spawn((TruckRoot, truck.root(), Visibility::default()))
        .with_children(|root| spawn_parts(root, &assets, &truck));
}

fn spawn_parts(root: &mut ChildSpawnerCommands, assets: &AssetServer, truck: &Truck) {
    let scene = |name: &str| {
        WorldAssetRoot(assets.load(GltfAssetLabel::Scene(0).from_asset(part_path(name))))
    };
    for p in &truck.layout.parts {
        let file = p.scripted.as_deref().unwrap_or(&p.name);
        let sides: &[f32] = if p.both_sides { &[1.0, -1.0] } else { &[1.0] };
        for &s in sides {
            root.spawn((
                scene(file),
                Transform {
                    translation: place(p.at).as_vec3() * Vec3::new(s, 1.0, 1.0),
                    rotation: Quat::from_rotation_x(p.rotate.to_radians()),
                    scale: Vec3::new(s, 1.0, 1.0) * p.scale,
                },
            ));
        }
    }
    for corner in 0..4 {
        root.spawn((scene("wheel"), Gear::Wheel(corner), Transform::default()));
        root.spawn((
            scene("leaf_spring"),
            Gear::Spring(corner),
            Transform::default(),
        ));
        // The shock absorber's two halves move apart, so each is drawn on its own.
        for (i, gear) in [Gear::ShockBody(corner), Gear::ShockRod(corner)]
            .into_iter()
            .enumerate()
        {
            let mesh = GltfAssetLabel::Primitive {
                mesh: i,
                primitive: 0,
            };
            root.spawn((
                Mesh3d(assets.load(mesh.from_asset(part_path("shock")))),
                MeshMaterial3d::<StandardMaterial>(
                    assets.load(format!("{}#Material{i}/std", part_path("shock"))),
                ),
                gear,
                Transform::default(),
            ));
        }
    }
    for end in 0..2 {
        root.spawn((scene("axle"), Gear::Axle(end), Transform::default()));
        root.spawn((scene("drive_shaft"), Gear::Shaft(end), Transform::default()));
    }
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
    mut root: Query<&mut Transform, (With<TruckRoot>, Without<Gear>, Without<GroundMesh>)>,
    mut gear: Query<(&Gear, &mut Transform), (Without<TruckRoot>, Without<GroundMesh>)>,
    mut ground: Query<&mut Transform, (With<GroundMesh>, Without<TruckRoot>, Without<Gear>)>,
) {
    for mut tf in &mut root {
        *tf = truck.root();
    }
    for (piece, mut tf) in &mut gear {
        *tf = truck.pose(*piece);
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
