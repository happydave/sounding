//! The rover Test's meshes and gizmos.

use bevy::math::{DQuat, DVec3};
use bevy::prelude::*;

use sounding_sim::contact_surface::ContactSurface;
use sounding_sim::rover::Wheel;

use crate::parts::{device_face_normal, part_build_pose, part_face_normal, part_up_correction};
use crate::vehicle_render::VehicleRoot;
use crate::voxel_skin::{panel_render_pieces, pbr_material, skin_submeshes, VoxelSkin};

use super::markers::{
    RoverChassisMesh, RoverDeviceMesh, RoverFragmentMesh, RoverObstacleMesh, RoverPartMesh,
    RoverRampMesh, RoverWheelMesh, TestEntity,
};
use super::world::WorkshopWorld;

/// Where a wheel's mesh sits and how it aligns, given its suspension mount `hub` (world) and the body
/// `up`. For a quarter-car wheel (WI 631a) this is the **actual axle height** (`hub − axle_drop`
/// vertically), so the wheel visibly hops, squats under load, and droops when airborne — the ride
/// dynamics are seen, not re-derived. For a legacy wheel (no unsprung DOF) it falls back to the WI 630
/// rule: on the ground when in contact, else hanging at full suspension droop (so an airborne wheel
/// stays with the rover instead of shadowing the terrain). The returned normal aligns the axle: the
/// terrain normal when the tyre touches, the body up while airborne.
fn wheel_render_pose(
    w: &Wheel,
    hub: DVec3,
    terrain: &impl ContactSurface,
    up: DVec3,
) -> (DVec3, DVec3) {
    let ground = terrain.height(hub.x, hub.z);
    if w.unsprung_mass > 0.0 {
        let axle_y = hub.y - w.axle_drop;
        let center = DVec3::new(hub.x, axle_y, hub.z);
        let normal = if axle_y <= ground + w.radius + 1e-3 {
            terrain.normal(hub.x, hub.z)
        } else {
            up
        };
        (center, normal)
    } else {
        let contact_center = DVec3::new(hub.x, ground + w.radius, hub.z);
        let droop_center = hub - up * w.rest_length;
        if contact_center.y >= droop_center.y {
            (contact_center, terrain.normal(hub.x, hub.z))
        } else {
            (droop_center, up)
        }
    }
}

/// Positions the rover's solid meshes (WI 608) each frame, rover-anchored: the chassis skin at the
/// lattice origin, each tyre at its wheel (steered, riding the suspension), each cosmetic part at
/// its mount — all oriented with the body.
#[allow(clippy::type_complexity)]
pub(super) fn track_rover_meshes(
    world: Res<WorkshopWorld>,
    mut chassis_q: Query<
        &mut Transform,
        (
            With<RoverChassisMesh>,
            Without<RoverWheelMesh>,
            Without<RoverPartMesh>,
            Without<RoverObstacleMesh>,
        ),
    >,
    mut wheel_q: Query<
        (&RoverWheelMesh, &mut Transform),
        (
            Without<RoverChassisMesh>,
            Without<RoverPartMesh>,
            Without<RoverObstacleMesh>,
        ),
    >,
    mut part_q: Query<
        (&RoverPartMesh, &mut Transform),
        (
            Without<RoverChassisMesh>,
            Without<RoverWheelMesh>,
            Without<RoverObstacleMesh>,
        ),
    >,
    mut obstacle_q: Query<
        (&RoverObstacleMesh, &mut Transform),
        (
            Without<RoverChassisMesh>,
            Without<RoverWheelMesh>,
            Without<RoverPartMesh>,
        ),
    >,
    cam: Res<crate::replay::ReplayCam>,
) {
    // During replay (WI 648) the recorded poses drive the meshes — don't overwrite them with the live
    // rover state (which is frozen anyway).
    if cam.is_playback() {
        return;
    }
    let Some(rs) = &world.rover else {
        return;
    };
    if rs.fractured {
        return; // intact rover meshes are despawned; debris is posed by track_rover_debris (WI 629)
    }
    let body = &rs.rover.body;
    let anchor = body.position;
    let q = body.orientation;

    // Per-material chassis sub-meshes (WI 614) all share the chassis transform.
    for mut tf in &mut chassis_q {
        tf.translation = (-(q * rs.com)).as_vec3();
        tf.rotation = q.as_quat();
    }

    let up = q * DVec3::Y;
    let fwd = q * DVec3::Z;
    for (tag, mut tf) in &mut wheel_q {
        if let Some(w) = rs.rover.wheels.get(tag.0) {
            // A sheared-off wheel (WI 618) is hidden by collapsing its mesh to zero scale.
            if w.inert {
                tf.scale = Vec3::ZERO;
                continue;
            }
            // A blown tire runs on the smaller rim (WI 631b): shrink the mesh to the current radius
            // relative to the radius it was built at.
            tf.scale = Vec3::splat((w.radius as f32 / tag.1).clamp(0.05, 1.0));
            let hub = body.position + q * w.mount;
            let (center, align_normal) = wheel_render_pose(w, hub, &rs.ground, up);
            // Include the bent-rim steer/camber bias (WI 631b) so a damaged wheel visibly points off.
            let steer_rot = DQuat::from_axis_angle(up, w.steer + w.steer_bias);
            let heading = steer_rot * fwd;
            let forward = (heading - align_normal * heading.dot(align_normal)).normalize_or_zero();
            let axle = align_normal.cross(forward).normalize_or_zero();
            let align = Quat::from_rotation_arc(Vec3::Y, axle.as_vec3());
            let spin = Quat::from_axis_angle(axle.as_vec3(), rs.spin_angle[tag.0] as f32);
            tf.translation = (center - anchor).as_vec3();
            tf.rotation = spin * align;
        }
    }
    for (tag, mut tf) in &mut part_q {
        if let Some(part) = rs.lattice.parts.get(tag.0) {
            // Seat/orient the part on its chassis face (WI 654), then carry the body pose + the glb
            // up-correction. Scale was set at spawn and is preserved.
            let cell = rs.lattice.cell_size as f32;
            let normal = part_face_normal(&rs.lattice, part.mount);
            let (anchor_local, local_rot) =
                part_build_pose(part.kind, part.mount.as_vec3(), normal, cell);
            let world_pos = body.position + q * (anchor_local.as_dvec3() - rs.com);
            tf.translation = (world_pos - anchor).as_vec3();
            tf.rotation = q.as_quat() * local_rot * part_up_correction();
        }
    }
    // Obstacles are world-static; rover-anchored, they slide relative to the rover.
    for (tag, mut tf) in &mut obstacle_q {
        if let Some(obs) = rs.obstacles.get(tag.0) {
            tf.translation = (obs.body.position - anchor).as_vec3();
            tf.rotation = Quat::IDENTITY;
        }
    }
}

/// Poses the rover's device meshes (motor/battery/tank/…, WI 655) each frame: base-anchored in the
/// device cell (as Build does), carried with the body, with the glb up-correction. A separate system
/// from `track_rover_meshes` so it needs no shared-`Transform` query disjointness with it.
pub(super) fn track_device_meshes(
    world: Res<WorkshopWorld>,
    cam: Res<crate::replay::ReplayCam>,
    mut device_q: Query<(&RoverDeviceMesh, &mut Transform)>,
) {
    if cam.is_playback() {
        return; // replay drives the meshes (WI 648)
    }
    let Some(rs) = &world.rover else {
        return;
    };
    if rs.fractured {
        return; // device meshes are despawned on fracture (WI 629)
    }
    let body = &rs.rover.body;
    let q = body.orientation;
    let half = rs.lattice.cell_size * 0.5;
    for (tag, mut tf) in &mut device_q {
        if let Some(d) = rs.lattice.devices.get(tag.0) {
            // Sit on the cell's exposed face, protruding outward (WI 655) — as Build does.
            let normal = device_face_normal(&rs.lattice, d.cell);
            let cell_center = (d.cell.as_dvec3() + DVec3::splat(0.5)) * rs.lattice.cell_size;
            let anchor = cell_center + normal.as_dvec3() * half;
            tf.translation = (q * (anchor - rs.com)).as_vec3();
            tf.rotation =
                q.as_quat() * Quat::from_rotation_arc(Vec3::Y, normal) * part_up_correction();
        }
    }
}

/// On the first frame after a chassis fracture (WI 629), despawn the intact rover meshes (chassis /
/// wheels / parts / devices / vehicle parts) and spawn a skin mesh per debris fragment; obstacles and
/// the ramp stay.
#[allow(clippy::type_complexity)]
pub(super) fn reconcile_rover_debris(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    asset_server: Res<AssetServer>,
    world: Res<WorkshopWorld>,
    frag_q: Query<Entity, With<RoverFragmentMesh>>,
    rover_meshes: Query<
        Entity,
        Or<(
            With<RoverChassisMesh>,
            With<RoverWheelMesh>,
            With<RoverPartMesh>,
            With<RoverDeviceMesh>,
            With<VehicleRoot>,
        )>,
    >,
) {
    let Some(rs) = &world.rover else { return };
    if !rs.fractured || !frag_q.is_empty() {
        return; // not fractured, or debris meshes already spawned
    }
    for e in &rover_meshes {
        commands.entity(e).despawn();
    }
    for (i, (voxels, _)) in rs.fragments.iter().enumerate() {
        for (material, mesh) in skin_submeshes(voxels, VoxelSkin::Hull) {
            let mat = pbr_material(material, &asset_server, &mut materials);
            commands.spawn((
                Mesh3d(meshes.add(mesh)),
                MeshMaterial3d(mat),
                Transform::default(),
                RoverFragmentMesh(i),
                TestEntity,
            ));
        }
        // Fragment panels: none until WI 828; seam-correct when they arrive (WI 825).
        for (mesh, mat) in panel_render_pieces(voxels, &asset_server, &mut materials, &mut meshes) {
            commands.spawn((
                Mesh3d(mesh),
                MeshMaterial3d(mat),
                Transform::default(),
                RoverFragmentMesh(i),
                TestEntity,
            ));
        }
    }
}

/// Poses the chassis-fracture debris each frame (WI 629), rover-anchored on the debris centroid so it
/// stays framed by the fixed chase camera (which the gamepad free-look can still orbit, WI 665).
pub(super) fn track_rover_debris(
    world: Res<WorkshopWorld>,
    mut q: Query<(&RoverFragmentMesh, &mut Transform)>,
) {
    let Some(rs) = &world.rover else { return };
    if !rs.fractured || rs.fragments.is_empty() {
        return;
    }
    let anchor = rs.render_anchor();
    for (tag, mut tf) in &mut q {
        if let Some((voxels, body)) = rs.fragments.get(tag.0) {
            let com = voxels
                .mass_properties()
                .map(|mp| mp.center_of_mass)
                .unwrap_or(DVec3::ZERO);
            // Mesh lattice origin = physical origin (body CoM − orientation·com), rover-anchored.
            let world_pos = body.position - body.orientation * com;
            tf.translation = (world_pos - anchor).as_vec3();
            tf.rotation = body.orientation.as_quat();
        }
    }
}

/// Positions the world-static test ramp mesh (WI 630), rover-anchored, tilted to the incline so its
/// top face is the surface the wheels climb.
pub(super) fn track_ramp_mesh(
    world: Res<WorkshopWorld>,
    mut q: Query<&mut Transform, With<RoverRampMesh>>,
) {
    let Some(rs) = &world.rover else { return };
    let Some(r) = rs.ground.flat().and_then(|t| t.ramp) else {
        return;
    };
    let anchor = rs.render_anchor();
    // Centre of the inclined slab (base terrain is flat here, so y is half the peak height).
    let center = DVec3::new(
        r.center_x,
        0.5 * r.run * r.angle.tan(),
        r.start_z + 0.5 * r.run,
    );
    for mut tf in &mut q {
        tf.translation = (center - anchor).as_vec3();
        tf.translation.y -= 0.075; // sink half the slab thickness so the top face is the surface
        tf.rotation = Quat::from_rotation_x(-r.angle as f32);
    }
}

pub(super) fn draw_rover(mut gizmos: Gizmos, world: Res<WorkshopWorld>) {
    let Some(rs) = &world.rover else {
        return;
    };
    // Anchor on the wreck's centroid once fractured (WI 672) so the ground stays under the debris —
    // the terrain grid + trail are the only "world" the rover Test draws, so they must persist; only
    // the rover-specific gizmos (forward arrow, wheel spokes) are skipped when there's no rover.
    let body = &rs.rover.body;
    let anchor = rs.render_anchor();
    let to_render = |p: DVec3| (p - anchor).as_vec3();
    // Terrain grid, **world-locked** (snapped to world coordinates) so it scrolls under the rover as
    // it drives — a rover-relative grid looks identical everywhere on flat ground (the "feels like
    // sitting still" bug). Flat pad only: on a moon (WI 775) the streamed textured chunks are the
    // visible ground, so the wireframe grid is skipped.
    if let Some(terrain) = rs.ground.flat() {
        let step = 1.0;
        let n = 18;
        let base_x = (anchor.x / step).round() * step;
        let base_z = (anchor.z / step).round() * step;
        let grid = Color::srgb(0.30, 0.26, 0.22);
        for i in -n..=n {
            let mut row = Vec::new();
            let mut col = Vec::new();
            for j in -n..=n {
                let (xi, zj) = (base_x + i as f64 * step, base_z + j as f64 * step);
                let (xj, zi) = (base_x + j as f64 * step, base_z + i as f64 * step);
                row.push(to_render(DVec3::new(xi, terrain.height(xi, zj), zj)));
                col.push(to_render(DVec3::new(xj, terrain.height(xj, zi), zi)));
            }
            gizmos.linestrip(row, grid);
            gizmos.linestrip(col, grid);
        }
    }

    // Breadcrumb trail (world-space) — recedes behind the rover as it moves.
    if rs.track.len() > 1 {
        gizmos.linestrip(
            rs.track.iter().map(|p| to_render(*p)),
            Color::srgb(0.9, 0.7, 0.2),
        );
    }

    // The chassis, tyres, and parts are **solid meshes** (positioned by `track_rover_meshes`); the
    // gizmos here are just overlays. Once fractured there's no rover/wheels — skip the rover-specific
    // overlays but keep the world (grid + trail) above.
    if rs.fractured {
        return;
    }

    // Forward indicator: +Z in the body frame (cyan arrow).
    let fwd = body.orientation * DVec3::Z;
    gizmos.arrow(
        to_render(body.position),
        to_render(body.position + fwd * 3.0),
        Color::srgb(0.1, 0.8, 1.0),
    );

    // Spin spokes: a rotating cross on each tyre's outer face so the (rotationally symmetric) tyre
    // mesh visibly rolls.
    let up = body.orientation * DVec3::Y;
    for (i, w) in rs.plain_wheels() {
        // A sheared wheel has no tyre, so no spokes.
        if w.inert {
            continue;
        }
        let hub = body.position + body.orientation * w.mount;
        let (center, align_normal) = wheel_render_pose(w, hub, &rs.ground, up);
        let steer_rot = DQuat::from_axis_angle(up, w.steer);
        let heading = steer_rot * (body.orientation * DVec3::Z);
        let forward = (heading - align_normal * heading.dot(align_normal)).normalize_or_zero();
        let axle = align_normal.cross(forward).normalize_or_zero();
        let face = center + axle * (w.radius * 0.27); // just outside the tyre's outer face
        let spin = DQuat::from_axis_angle(axle, rs.spin_angle[i]);
        let a = spin * forward * (w.radius * 0.85);
        let b = spin * axle.cross(forward) * (w.radius * 0.85);
        // Spin-out indicator (WI 650, recalibrated WI 651): tint the spokes cool→hot by |slip| so
        // wheelspin (which at high spin aliases into a static-looking blur) reads at a glance. Gripping
        // (slip ≲ 0.3, incl. the low-speed-inflated launch metric) stays grey; clear wheelspin glows red.
        let slip = ((w.slip_ratio.abs() - 0.3) / 0.7).clamp(0.0, 1.0) as f32;
        let spoke = Color::srgb(0.55, 0.55, 0.6).mix(&Color::srgb(1.0, 0.25, 0.1), slip);
        gizmos.line(to_render(face - a), to_render(face + a), spoke);
        gizmos.line(to_render(face - b), to_render(face + b), spoke);
    }
}
