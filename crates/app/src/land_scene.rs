//! Land — craft↔terrain collision demo (`-- land`, WI 592).
//!
//! A craft is dropped above the textured ground with no thrust; gravity pulls it down and the
//! penalty contact response (`sounding_sim::contact`, via the WI 591 detection adapter) brings
//! it to rest on the surface — the first end-to-end collision slice. `R` re-drops the craft
//! and `1`/`2` select a low/high drop; the HUD shows the drop height, altitude, speed, and a
//! RESTING flag.

use bevy::camera::Exposure;
use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::light::{
    atmosphere::ScatteringMedium, light_consts::lux, Atmosphere, AtmosphereEnvironmentMapLight,
};
use bevy::math::DVec3;
use bevy::pbr::AtmosphereSettings;
use bevy::post_process::bloom::Bloom;
use bevy::prelude::*;
use sounding_sim::active::ActiveBody;
use sounding_sim::attitude::{AttitudeControl, AttitudePilot, ReactionWheels, Sas};
use sounding_sim::contact::body_contact;
use sounding_sim::control::ControlSystem;
use sounding_sim::flight::{flight_step, FlightCraft, FlightParams, GroundContact};
use sounding_sim::fluid::FluidMedium;
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::launch::LaunchPad;
use sounding_sim::medium::max_cross_section;
use sounding_sim::propulsion::Propulsion;
use sounding_sim::resource::ResourceGraph;
use sounding_sim::sim::CentralBody;
use sounding_sim::voxel::{Material, Voxel, VoxelCraft};

use crate::floating_origin::{AnchorCamera, FloatingOriginPlugin, WorldPlacement};
use crate::voxel_skin::{build_skin_mesh, pbr_material, VoxelSkin};

const BODY: CentralBody = CentralBody::EARTHLIKE;
const SUBSTEP_DT: f64 = 0.004;
const MAX_SUBSTEPS: u32 = 250;
/// Low and high drop heights, metres (selectable; `1`/`2`).
const LOW_DROP: f64 = 6.0;
const HIGH_DROP: f64 = 40.0;

/// A compact 2×2×2 composite cube of `cell`-metre cells — a stable flat base for resting.
fn composite_cube(cell: f64) -> VoxelCraft {
    let mut voxels = VoxelCraft::new(cell);
    for x in 0..2 {
        for y in 0..2 {
            for z in 0..2 {
                voxels.voxels.push(Voxel {
                    cell: IVec3::new(x, y, z),
                    material: Material::COMPOSITE,
                });
            }
        }
    }
    voxels
}

/// The dropped craft.
#[derive(Resource)]
struct LandWorld {
    body: ActiveBody,
    craft: FlightCraft,
    params: FlightParams,
    pad: LaunchPad,
    accumulator: f64,
    /// Current drop height (m); the height the next reset re-drops from.
    drop_height: f64,
}

impl LandWorld {
    fn new() -> Self {
        Self::with_craft(composite_cube(1.0))
    }

    /// The scene dropping `voxels` (non-empty) from the low height.
    fn with_craft(voxels: VoxelCraft) -> Self {
        let mp = voxels.mass_properties().expect("non-empty craft");
        let drag_area = max_cross_section(&voxels);
        let contact = body_contact(mp.mass, &voxels, SUBSTEP_DT);

        let propulsion = Propulsion {
            graph: ResourceGraph::default(),
            tank_mounts: vec![],
            engines: vec![],
            commands: vec![],
        };
        let attitude = AttitudePilot {
            sas: Sas::default(),
            manual: DVec3::ZERO,
            authority: 0.0,
            recapture_on_release: true,
            actuators: AttitudeControl {
                wheels: Some(ReactionWheels::new(0.0, 1.0)),
                rcs: None,
            },
        };

        // Start above the surface; a released pad so the craft free-falls (collision, not the
        // pad, brings it to rest).
        let surface = BODY.radius;
        let mut pad = LaunchPad::resting(surface);
        pad.released = true;
        let body = ActiveBody::new(
            DVec3::new(0.0, surface + LOW_DROP, 0.0),
            DVec3::ZERO,
            mp.mass,
            mp.inertia,
        );

        Self {
            drop_height: LOW_DROP,
            body,
            params: FlightParams {
                mu: BODY.mu,
                surface_radius: BODY.radius,
                medium: FluidMedium::EARTHLIKE,
                drag_area,
                drag_coefficient: 1.0,
                lift: None,
                ground: Some(GroundContact {
                    normal: DVec3::Y,
                    offset: surface,
                    contact,
                }),
            },
            craft: FlightCraft {
                dry_mass: mp.mass,
                dry_com: mp.center_of_mass,
                voxels,
                propulsion,
                attitude,
                control: ControlSystem::crewed_stabilized(),
                autopilot: None,
            },
            pad,
            accumulator: 0.0,
        }
    }

    fn render_world(&self) -> DVec3 {
        self.body.position - DVec3::new(0.0, BODY.radius, 0.0)
    }

    /// Render origin for the skin mesh: the mesh is in raw lattice coordinates while
    /// `body.position` is the CoM, so place the mesh's lattice origin at the physical lattice
    /// origin (`body.position − orientation·dry_com`) — where `flight_step`'s collision shape
    /// sits — so the hull coincides with the physics (no float/sink).
    fn mesh_origin(&self) -> DVec3 {
        self.render_world() - self.body.orientation * self.craft.dry_com
    }

    fn altitude(&self) -> f64 {
        self.body.position.length() - BODY.radius
    }

    /// Re-drop the craft from the current `drop_height` at rest (the reset button).
    fn reset(&mut self) {
        let mp = self
            .craft
            .voxels
            .mass_properties()
            .expect("non-empty craft");
        let surface = BODY.radius;
        self.body = ActiveBody::new(
            DVec3::new(0.0, surface + self.drop_height, 0.0),
            DVec3::ZERO,
            mp.mass,
            mp.inertia,
        );
        let mut pad = LaunchPad::resting(surface);
        pad.released = true;
        self.pad = pad;
        self.accumulator = 0.0;
    }
}

#[derive(Component)]
struct CraftMarker;
#[derive(Component)]
struct Hud;

/// The landing demo scene.
pub struct LandScenePlugin;

impl Plugin for LandScenePlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(FloatingOriginPlugin)
            .insert_resource(LandWorld::new())
            .add_systems(Startup, setup_scene)
            .add_systems(
                Update,
                (
                    land_input,
                    step_land,
                    track_craft,
                    follow_camera,
                    update_hud,
                )
                    .chain()
                    .in_set(crate::frame_order::FrameSystems::Scene),
            );
        crate::frame_order::order_frame_systems(app);
    }
}

fn setup_scene(
    mut commands: Commands,
    asset_server: Res<AssetServer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut scattering: ResMut<Assets<ScatteringMedium>>,
    world: Res<LandWorld>,
) {
    crate::ground::spawn_ground(&mut commands, &mut meshes, &mut materials, &asset_server);

    let mesh = meshes.add(build_skin_mesh(&world.craft.voxels, VoxelSkin::Hull));
    let material = pbr_material(Material::COMPOSITE, &asset_server, &mut materials);
    commands.spawn((
        Mesh3d(mesh),
        MeshMaterial3d(material),
        Transform::default(),
        WorldPlacement(WorldPos::new(FrameId::CENTRAL_BODY, world.mesh_origin())),
        CraftMarker,
    ));

    commands.spawn((
        DirectionalLight {
            illuminance: lux::RAW_SUNLIGHT,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_rotation(Quat::from_rotation_x(-0.5) * Quat::from_rotation_y(0.6)),
    ));

    commands.spawn((
        Text::new("land: dropping…"),
        TextFont {
            font_size: FontSize::Px(18.0),
            ..default()
        },
        TextColor(Color::srgb(0.9, 0.95, 1.0)),
        Node {
            position_type: PositionType::Absolute,
            top: Val::Px(10.0),
            left: Val::Px(12.0),
            ..default()
        },
        Hud,
    ));

    commands.spawn((
        Text::new("R reset (re-drop) · 1 low drop · 2 high drop"),
        TextFont {
            font_size: FontSize::Px(14.0),
            ..default()
        },
        TextColor(Color::srgb(0.7, 0.75, 0.8)),
        Node {
            position_type: PositionType::Absolute,
            bottom: Val::Px(10.0),
            left: Val::Px(12.0),
            ..default()
        },
    ));

    let cam = world.render_world() + DVec3::new(14.0, 6.0, 14.0);
    // No `Transform` on the atmosphere: Bevy then puts the planet centre `inner_radius` below
    // the render origin.
    commands.spawn(Atmosphere::earth(
        scattering.add(ScatteringMedium::default()),
    ));
    commands.spawn((
        Camera3d::default(),
        Transform::from_translation(cam.as_vec3()).looking_at(Vec3::new(0.0, 2.0, 0.0), Vec3::Y),
        AtmosphereSettings::default(),
        Exposure { ev100: 13.0 },
        Tonemapping::AcesFitted,
        Bloom::NATURAL,
        AtmosphereEnvironmentMapLight::default(),
        WorldPlacement(WorldPos::new(FrameId::CENTRAL_BODY, cam)),
        AnchorCamera,
    ));
}

/// R re-drops the craft; 1 / 2 select a low / high drop (and re-drop).
fn land_input(keys: Res<ButtonInput<KeyCode>>, mut world: ResMut<LandWorld>) {
    if keys.just_pressed(KeyCode::Digit1) {
        world.drop_height = LOW_DROP;
        world.reset();
    }
    if keys.just_pressed(KeyCode::Digit2) {
        world.drop_height = HIGH_DROP;
        world.reset();
    }
    if keys.just_pressed(KeyCode::KeyR) {
        world.reset();
    }
}

fn step_land(time: Res<Time>, mut world: ResMut<LandWorld>) {
    world.accumulator += time.delta_secs_f64();
    let mut n = 0;
    while world.accumulator >= SUBSTEP_DT && n < MAX_SUBSTEPS {
        let LandWorld {
            body,
            craft,
            params,
            pad,
            ..
        } = &mut *world;
        flight_step(body, craft, params, pad, SUBSTEP_DT);
        world.accumulator -= SUBSTEP_DT;
        n += 1;
    }
}

fn track_craft(
    world: Res<LandWorld>,
    mut craft: Query<(&mut WorldPlacement, &mut Transform), With<CraftMarker>>,
) {
    if let Ok((mut wp, mut tf)) = craft.single_mut() {
        wp.0 = WorldPos::new(FrameId::CENTRAL_BODY, world.mesh_origin());
        tf.rotation = world.body.orientation.as_quat();
    }
}

fn follow_camera(
    world: Res<LandWorld>,
    mut camera: Query<(&mut Transform, &mut WorldPlacement), With<AnchorCamera>>,
) {
    if let Ok((mut tf, mut placement)) = camera.single_mut() {
        let target = world.render_world();
        let eye = target + DVec3::new(14.0, 6.0, 14.0);
        placement.0 = WorldPos::new(FrameId::CENTRAL_BODY, eye);
        let look_dir = (target - eye).as_vec3().normalize_or_zero();
        if look_dir != Vec3::ZERO {
            tf.rotation = Transform::default().looking_to(look_dir, Vec3::Y).rotation;
        }
    }
}

fn update_hud(world: Res<LandWorld>, mut hud: Query<&mut Text, With<Hud>>) {
    if let Ok(mut text) = hud.single_mut() {
        let speed = world.body.velocity.length();
        let state = if speed < 0.1 { "RESTING" } else { "falling" };
        let drop = if world.drop_height >= HIGH_DROP {
            "high"
        } else {
            "low"
        };
        text.0 = format!(
            "land: {state}\ndrop:     {drop} ({h:.0} m)\naltitude: {alt:6.2} m\nspeed:    {speed:6.2} m/s",
            h = world.drop_height,
            alt = world.altitude(),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rest_probe::RestProbe;

    /// Steps `secs` of substeps as `step_land` does, calling `each(world, t)` after each.
    fn run(world: &mut LandWorld, secs: f64, mut each: impl FnMut(&mut LandWorld, f64)) {
        for k in 0..(secs / SUBSTEP_DT).round() as usize {
            let LandWorld {
                body,
                craft,
                params,
                pad,
                ..
            } = world;
            flight_step(body, craft, params, pad, SUBSTEP_DT);
            each(world, (k + 1) as f64 * SUBSTEP_DT);
        }
    }

    /// The coupling audit (WI 3121): the ground contact the scene gives its cube, scaled from 1 kg to
    /// 10 t, is within the margins.
    #[test]
    fn the_ground_contact_passes_the_coupling_audit() {
        use crate::coupling_sweep::{scaled, Audit, SWEEP_KG};
        use sounding_sim::contact::face_inverse_mass;
        use sounding_sim::coupling::body_coupling;
        let gravity = BODY.mu / (BODY.radius * BODY.radius);
        let mut audit = Audit::default();
        for kg in SWEEP_KG {
            let v = scaled(&composite_cube, 1.0, kg);
            let world = LandWorld::with_craft(v.clone());
            let m = world.body.mass;
            let inverse = face_inverse_mass(m, &v).expect("sizable");
            let contact = world.params.ground.expect("a ground plane").contact;
            audit.check(
                "land cube on the ground",
                m,
                body_coupling(&contact, &inverse, m, gravity, SUBSTEP_DT),
            );
        }
        audit.finish(SWEEP_KG.len());
    }

    /// A lone 0.1 m aluminium cube (2.7 kg) released 1 mm above its rest keeps still on the ground and
    /// is never thrown above its release (WI 3121).
    #[test]
    fn a_lone_light_cube_rests_on_the_ground() {
        let mut cube = VoxelCraft::new(0.1);
        cube.voxels.push(Voxel {
            cell: IVec3::ZERO,
            material: Material::ALUMINIUM,
        });
        let mut world = LandWorld::with_craft(cube);
        world.body.position = DVec3::new(0.0, BODY.radius + 0.051, 0.0);
        let mut probe = RestProbe::from(4.0);
        let mut top = f64::NEG_INFINITY;
        run(&mut world, 10.0, |w, t| {
            probe.sample(t, &w.body);
            top = top.max(w.altitude());
        });
        probe.assert_still("lone cube");
        assert!(top <= 0.052, "the cube rose to {top} m");
        assert!(world.body.position.is_finite());
    }

    /// The dropped cube, landed, keeps still on the ground (WI 3070): its capped friction does not
    /// reverse the slip every substep.
    #[test]
    fn the_dropped_craft_keeps_still_on_the_ground() {
        let mut world = LandWorld::new();
        let mut probe = RestProbe::from(4.0);
        run(&mut world, 14.0, |w, t| probe.sample(t, &w.body));
        probe.assert_still("landed cube");
    }

    /// Capped friction still stops a slide: kicked to 1 m/s along x at rest, the cube is below
    /// 1 cm/s within 0.5 s and then holds its place.
    #[test]
    fn friction_stops_a_sliding_craft() {
        let mut world = LandWorld::new();
        run(&mut world, 4.0, |_, _| {});
        world.body.velocity.x += 1.0;
        let mut stopped = None;
        let mut hold = RestProbe::from(0.5);
        run(&mut world, 3.0, |w, t| {
            let v = w.body.velocity;
            if stopped.is_none() && DVec3::new(v.x, 0.0, v.z).length() < 0.01 {
                stopped = Some(t);
            }
            hold.sample(t, &w.body);
        });
        let stopped = stopped.expect("the slide never stopped");
        assert!(stopped <= 0.5, "still sliding {stopped} s after the kick");
        assert!(
            hold.drift() <= 1e-3,
            "moved {} m after stopping",
            hold.drift()
        );
    }
}
