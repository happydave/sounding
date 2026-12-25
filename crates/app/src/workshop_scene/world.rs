//! The Test world: the craft or rover state and its stepping.

use bevy::math::DVec3;
use bevy::prelude::*;

use sounding_sim::active::ActiveBody;
use sounding_sim::breakage::fracture_on_impact;
use sounding_sim::collision::{
    craft_bounding_radius, craft_bounds, craft_collision_shape, ground_half_space, Bounds,
    CollisionShape,
};
use sounding_sim::contact::{
    body_contact, body_contact_wrench, ground_contact_wrench, pair_contact, ContactParams,
};
use sounding_sim::contact_surface::ContactSurface;
use sounding_sim::flight::{flight_step, FlightCraft, FlightParams, GroundContact};
use sounding_sim::fluid::FluidMedium;
use sounding_sim::launch::LaunchPad;
use sounding_sim::medium::max_cross_section;
use sounding_sim::powertrain::RoverPowertrain;
use sounding_sim::rover::{assemble_rover, Rover, RoverAssembly, Wheel};
use sounding_sim::voxel::VoxelCraft;
use sounding_sim::warp::safe_substep_dt;

use super::ground::TestGround;
use super::impact::{ImpactReport, ImpactWatch};
use super::lattice::{assemble_from_lattice, default_lattice, BODY};
#[cfg(test)]
use super::obstacles::{chassis_parts, rover_collision_shape};
use super::obstacles::{rover_obstacle_contact, rover_obstacles, Obstacle};

pub(super) const SUBSTEP_DT: f64 = 0.004;

const MAX_SUBSTEPS: u32 = 250;

/// Contact tolerance for the anti-tunnel substep cap, m.
const CONTACT_TOL: f64 = 0.1;

#[derive(PartialEq, Eq, Clone, Copy)]
pub(super) enum CraftState {
    Intact,
    Fractured,
}

/// The grounded workshop Test state for a **rover** build (WI 607): the assembled rover, its
/// ground (flat pad or a moon `SurfacePatch`, WI 775), the drivetrain groups, the source lattice (for
/// reset), and a substep accumulator. Present only when the build is a rover; the rocket path leaves it
/// `None`.
pub(super) struct RoverState {
    pub(super) rover: Rover,
    pub(super) ground: TestGround,
    pub(super) drive: Vec<usize>,
    pub(super) steer: Vec<usize>,
    pub(super) lattice: VoxelCraft,
    /// The drive power source (combustion / electric) — gates drive torque by fuel/charge (WI 609).
    pub(super) powertrain: RoverPowertrain,
    /// Throttle intent (−1..1), set by input and routed through the powertrain each frame.
    pub(super) throttle: f64,
    /// Brake torque magnitude applied to every wheel.
    pub(super) brake: f64,
    pub(super) accumulator: f64,
    /// Static obstacles on the pad the rover collides with (WI 610).
    pub(super) obstacles: Vec<Obstacle>,
    /// World-space breadcrumb trail the rover leaves, so motion is visible against the
    /// (otherwise self-similar, rover-anchored) flat ground.
    pub(super) track: Vec<DVec3>,
    /// Substep counter for sampling the trail.
    pub(super) record: u32,
    /// The lattice centre of mass (body frame) — for placing the chassis skin mesh.
    pub(super) com: DVec3,
    /// Accumulated wheel spin angle (rad) per wheel, for the rolling-wheel render.
    pub(super) spin_angle: Vec<f64>,
    /// The vehicle part each wheel came from, if it did (WI 3631).
    pub(super) wheel_parts: Vec<Option<u32>>,
    /// Whether a contact episode is open, and its peak closing speed so far (WI 618 diagnostic) —
    /// used to emit a "survived" report when a notable but non-shearing episode ends.
    pub(super) episode: Option<(f64, ImpactReport)>,
    /// Whether the open episode already logged a shear (so its end doesn't double-report).
    pub(super) episode_reported: bool,
    /// The last completed impact, shown on the HUD and logged to the console.
    pub(super) last_impact: Option<ImpactReport>,
    /// The in-progress post-impact watch, if any.
    pub(super) watch: Option<ImpactWatch>,
    /// Whether the rover is currently airborne (all wheels off the ground), for fall-damage detection.
    pub(super) airborne: bool,
    /// Peak downward speed (m/s) accumulated while airborne — the landing speed when it touches down.
    pub(super) fall_peak: f64,
    /// Smoothed steering input (−1..1): ramps toward the key target so a tap is a gentle correction.
    pub(super) steer_input: f64,
    /// Chassis fracture (WI 629): once a hard enough obstacle/landing impact breaks the chassis, the
    /// rover is replaced by tumbling debris stepped in the rover's local frame and driving ends.
    pub(super) fractured: bool,
    /// The debris fragment `(lattice, body)` pairs while `fractured`; empty otherwise.
    pub(super) fragments: Vec<(VoxelCraft, ActiveBody)>,
    /// The flat-ground height (local y) the debris rests on — the terrain height under the rover at
    /// the moment of fracture (the pad is flat; ramp-aware debris contact is deferred).
    pub(super) debris_ground_y: f64,
    /// The rover's radius about its CoM, wheels included, which sizes the chase camera (WI 3122).
    pub(super) view_radius: f64,
    /// Its contact with the pad obstacles ([`rover_obstacle_contact`]).
    obstacle_contact: ContactParams,
}

impl RoverState {
    /// The wheels to draw as plain tyres with spokes, by index. One that came from a vehicle part is drawn
    /// as that part (WI 3631).
    pub(super) fn plain_wheels(&self) -> impl Iterator<Item = (usize, &Wheel)> {
        let wheels = self.rover.wheels.iter().enumerate();
        wheels.filter(|(i, _)| self.wheel_parts[*i].is_none())
    }
}

impl RoverState {
    /// The rover's contact with the pad obstacles.
    pub(super) fn obstacle_contact(&self) -> ContactParams {
        self.obstacle_contact
    }

    /// The rover's collision shape as assembled, wheels included.
    #[cfg(test)]
    pub(super) fn collision_shape(&self) -> CollisionShape {
        let (boxes, convexes) = chassis_parts(&self.lattice);
        rover_collision_shape(&boxes, &convexes, &self.rover, self.com)
    }

    /// The point the rover-anchored render centres on: the live body while intact, the debris
    /// centroid once fractured (WI 672) — so the ground grid / ramp / debris all stay coherent
    /// around the wreck instead of the world vanishing with the (frozen) rover body.
    pub(super) fn render_anchor(&self) -> DVec3 {
        if self.fractured && !self.fragments.is_empty() {
            self.fragments
                .iter()
                .map(|(_, b)| b.position)
                .sum::<DVec3>()
                / self.fragments.len() as f64
        } else {
            self.rover.body.position
        }
    }
}

/// The grounded workshop Test state: one controllable craft, or its debris after a crash.
#[derive(Resource)]
pub(super) struct WorkshopWorld {
    pub(super) body: ActiveBody,
    pub(super) craft: FlightCraft,
    pub(super) params: FlightParams,
    pad: LaunchPad,
    accumulator: f64,
    pub(super) throttle: f64,
    pub(super) warp: f64,
    pub(super) state: CraftState,
    pub(super) fragments: Vec<(VoxelCraft, ActiveBody)>,
    pub(super) dirty: bool,
    /// When the build is a rover, its rover state; `None` for a rocket (the existing path).
    pub(super) rover: Option<RoverState>,
    /// The flight craft's bounding radius about its CoM, which sizes the follow camera (WI 3122).
    pub(super) view_radius: f64,
}

/// The contact between two fragments with contacts `a` and `b` (WI 3121).
pub(super) fn fragment_pair(a: &ContactParams, b: &ContactParams) -> ContactParams {
    pair_contact(a, b)
}

/// The Test craft's ground contact, sized on its dry mass: the contact is fixed at assembly and the
/// propellant burns, and a lighter body is stiffer on the same contact, so the empty craft is the
/// case the bound must hold for.
fn craft_contact(craft: &FlightCraft) -> ContactParams {
    body_contact(craft.dry_mass, &craft.voxels, SUBSTEP_DT)
}

/// A debris fragment's contact, sized to the fragment.
pub(super) fn fragment_contact(voxels: &VoxelCraft, body: &ActiveBody) -> ContactParams {
    body_contact(body.mass, voxels, SUBSTEP_DT)
}

impl WorkshopWorld {
    /// Wrap an assembled craft + body + pad into a fresh Test world (on the pad, intact).
    fn wrap(craft: FlightCraft, body: ActiveBody, pad: LaunchPad) -> Self {
        let contact = craft_contact(&craft);
        Self {
            params: FlightParams {
                mu: BODY.mu,
                surface_radius: BODY.radius,
                medium: FluidMedium::EARTHLIKE,
                drag_area: max_cross_section(&craft.voxels),
                drag_coefficient: 1.0,
                lift: None,
                ground: Some(GroundContact {
                    normal: DVec3::Y,
                    offset: BODY.radius,
                    contact,
                }),
            },
            body,
            pad,
            accumulator: 0.0,
            throttle: 0.0,
            warp: 1.0,
            state: CraftState::Intact,
            fragments: Vec::new(),
            dirty: true,
            rover: None,
            view_radius: craft_bounding_radius(&craft.voxels).unwrap_or(0.0),
            craft,
        }
    }

    /// A Test world flying the given built lattice (falling back to the default craft for an
    /// empty/unassemblable lattice).
    pub(super) fn from_lattice(voxels: &VoxelCraft) -> Self {
        match assemble_from_lattice(voxels) {
            Some((craft, body, pad)) => Self::wrap(craft, body, pad),
            None => Self::new(),
        }
    }

    pub(super) fn new() -> Self {
        let (craft, body, pad) =
            assemble_from_lattice(&default_lattice()).expect("default lattice is non-empty");
        Self::wrap(craft, body, pad)
    }

    /// A Test world **driving** an assembled rover (WI 607), resting on a flat pad terrain. The
    /// rocket fields carry a harmless placeholder craft (never stepped — the rover branch handles
    /// stepping/render/input); `rover` is `Some`.
    pub(super) fn rover(asm: RoverAssembly, lattice: VoxelCraft, ground: TestGround) -> Self {
        let mut world = Self::new();
        // Pad-only obstacles (WI 610) apply on the flat pad; the moon patch has none.
        let obstacles = if ground.is_moon() {
            Vec::new()
        } else {
            rover_obstacles()
        };
        let mut rover = asm.rover;
        let com = lattice
            .mass_properties()
            .map(|mp| mp.center_of_mass)
            .unwrap_or(DVec3::ZERO);
        // Rest the rover on the ground under the origin: place the CoM (`body.position`) high enough
        // that **both** every wheel hub sits at the length its strut starts at above the surface **and** the
        // chassis bottom clears the ground — so it never spawns partly underground (the "front falls
        // through" bug), then it settles a little under load. Use the **highest** terrain under any
        // wheel (not just the CoM), so on relief (a moon) no wheel spawns buried and knocks the rover
        // into a tumble (WI 776).
        let ground_h = rover
            .wheels
            .iter()
            .map(|w| ContactSurface::height(&ground, w.mount.x, w.mount.z))
            .fold(ContactSurface::height(&ground, 0.0, 0.0), f64::max);
        let wheel_drop = rover
            .wheels
            .iter()
            .map(|w| w.axle_drop + w.radius - w.mount.y)
            .fold(0.0_f64, f64::max);
        // Distance from the CoM down to the lowest chassis voxel (CoM-relative), so the chassis
        // bottom lands at/above the ground. Vehicle parts have boxes of their own, so a craft with them
        // goes by its bounds.
        let lowest = if lattice.vehicle_parts.is_empty() {
            lattice.voxels.iter().map(|v| v.cell.y).min().unwrap_or(0) as f64 * lattice.cell_size
        } else {
            craft_bounds(&lattice).map_or(0.0, |b| b.aabb_min.y)
        };
        let chassis_drop = com.y - lowest;
        let drop = wheel_drop.max(chassis_drop) + 0.05;
        rover.body.position = DVec3::new(0.0, ground_h + drop, 0.0);
        let spin_angle = vec![0.0; rover.wheels.len()];
        let view_radius = rover_view_radius(&lattice, &rover);
        let obstacle_contact = rover_obstacle_contact(&lattice, &rover, com);
        world.rover = Some(RoverState {
            rover,
            ground,
            drive: asm.drive,
            steer: asm.steer,
            lattice,
            powertrain: asm.powertrain,
            throttle: 0.0,
            brake: 0.0,
            accumulator: 0.0,
            obstacles,
            track: Vec::new(),
            record: 0,
            com,
            spin_angle,
            wheel_parts: asm.wheel_parts,
            episode: None,
            episode_reported: false,
            last_impact: None,
            watch: None,
            airborne: false,
            fall_peak: 0.0,
            steer_input: 0.0,
            fractured: false,
            fragments: Vec::new(),
            debris_ground_y: 0.0,
            view_radius,
            obstacle_contact,
        });
        world
    }

    /// Rebuild the *current* test craft on the pad (the Backspace reset). For a rover, re-assemble
    /// from its source lattice; otherwise re-assemble the flight craft from the lattice it flew.
    pub(super) fn reset(&mut self) {
        if let Some(rs) = &self.rover {
            let lattice = rs.lattice.clone();
            let ground = rs.ground;
            let gravity = rs.rover.gravity; // keep the moon's (or pad's) gravity across a reset
            if let Some(asm) = assemble_rover(&lattice, DVec3::ZERO, gravity) {
                *self = Self::rover(asm, lattice, ground);
                return;
            }
        }
        let voxels = self.craft.voxels.clone();
        *self = Self::from_lattice(&voxels);
    }

    fn render_of(&self, pos: DVec3) -> DVec3 {
        pos - DVec3::new(0.0, BODY.radius, 0.0)
    }

    /// Render position for a skin mesh: the mesh is built in **raw lattice coordinates** (cells,
    /// not centred on the CoM), while `body.position` is the **CoM**. Place the mesh's lattice
    /// origin at the physical lattice origin (`body.position − orientation·com`) — exactly where
    /// `flight_step`'s collision shape sits — so the rendered hull coincides with the physics
    /// (no float/sink), then rebase to render space.
    pub(super) fn mesh_origin(&self, body: &ActiveBody, com: DVec3) -> DVec3 {
        self.render_of(body.position - body.orientation * com)
    }

    pub(super) fn focus(&self) -> DVec3 {
        match self.state {
            CraftState::Intact => self.render_of(self.body.position),
            CraftState::Fractured => {
                if self.fragments.is_empty() {
                    DVec3::ZERO
                } else {
                    let sum: DVec3 = self.fragments.iter().map(|(_, b)| b.position).sum();
                    self.render_of(sum / self.fragments.len() as f64)
                }
            }
        }
    }

    pub(super) fn altitude(&self) -> f64 {
        self.body.position.length() - BODY.radius
    }

    fn gravity_force(body: &ActiveBody) -> DVec3 {
        let r = body.position;
        let r2 = r.length_squared();
        if r2 <= 0.0 {
            return DVec3::ZERO;
        }
        -BODY.mu * body.mass * r / (r2 * r2.sqrt())
    }

    fn ground_shape(&self) -> CollisionShape {
        ground_half_space(BODY.radius)
    }

    /// Advance the intact craft one substep through the live flight pipeline, capping the step
    /// near the surface (anti-tunnel). Returns `true` if the craft fractured.
    fn step_intact(&mut self, frame_dt: f64) -> bool {
        let radius = craft_bounding_radius(&self.craft.voxels).unwrap_or(0.0);
        let gap = self.body.position.y - BODY.radius - radius;
        let approach = -self.body.velocity.y;
        let dt = safe_substep_dt(gap, approach, frame_dt, CONTACT_TOL);

        let WorkshopWorld {
            body,
            craft,
            params,
            pad,
            ..
        } = self;
        flight_step(body, craft, params, pad, dt);

        let shape = craft_collision_shape(&self.craft.voxels);
        let bounds = craft_bounds(&self.craft.voxels);
        let ground = self.ground_shape();
        let contact = self.params.ground.map(|g| g.contact).unwrap_or_default();
        let (cf, _) = ground_contact_wrench(
            &self.body,
            &shape,
            bounds,
            self.craft.dry_com,
            &ground,
            &contact,
        );
        if let Some(frags) = fracture_on_impact(&self.craft.voxels, &self.body, cf) {
            self.fragments = frags;
            self.state = CraftState::Fractured;
            self.dirty = true;
            return true;
        }
        false
    }

    /// Advance the rocket Test (intact craft or its debris) by one frame of `frame_dt` seconds, in
    /// `SUBSTEP_DT` substeps scaled by the warp.
    pub(super) fn advance_rocket(&mut self, frame_dt: f64) {
        self.accumulator += frame_dt * self.warp;
        let mut n = 0;
        while self.accumulator >= SUBSTEP_DT && n < MAX_SUBSTEPS {
            match self.state {
                CraftState::Intact => {
                    if self.step_intact(SUBSTEP_DT) {
                        self.accumulator = 0.0;
                        break;
                    }
                }
                CraftState::Fractured => self.step_fragments(SUBSTEP_DT),
            }
            self.accumulator -= SUBSTEP_DT;
            n += 1;
        }
    }

    /// Advance the debris one substep: gravity + ground + pairwise contact, then integrate.
    fn step_fragments(&mut self, dt: f64) {
        let ground = self.ground_shape();
        let n = self.fragments.len();
        let params: Vec<ContactParams> = self
            .fragments
            .iter()
            .map(|(v, b)| fragment_contact(v, b))
            .collect();
        let shapes: Vec<CollisionShape> = self
            .fragments
            .iter()
            .map(|(v, _)| craft_collision_shape(v))
            .collect();
        let bounds: Vec<Option<Bounds>> = self
            .fragments
            .iter()
            .map(|(v, _)| craft_bounds(v))
            .collect();
        let coms: Vec<DVec3> = self
            .fragments
            .iter()
            .map(|(v, _)| {
                v.mass_properties()
                    .map(|mp| mp.center_of_mass)
                    .unwrap_or(DVec3::ZERO)
            })
            .collect();

        let mut acc = vec![(DVec3::ZERO, DVec3::ZERO); n];
        for i in 0..n {
            let (_, b) = &self.fragments[i];
            acc[i].0 += Self::gravity_force(b);
            let (gf, gt) =
                ground_contact_wrench(b, &shapes[i], bounds[i], coms[i], &ground, &params[i]);
            acc[i].0 += gf;
            acc[i].1 += gt;
        }
        for i in 0..n {
            for j in (i + 1)..n {
                let (_, bi) = &self.fragments[i];
                let (_, bj) = &self.fragments[j];
                let pair = fragment_pair(&params[i], &params[j]);
                let ((fa, ta), (fb, tb)) = body_contact_wrench(
                    bi, &shapes[i], bounds[i], coms[i], bj, &shapes[j], bounds[j], coms[j], &pair,
                );
                acc[i].0 += fa;
                acc[i].1 += ta;
                acc[j].0 += fb;
                acc[j].1 += tb;
            }
        }
        for (i, (_, b)) in self.fragments.iter_mut().enumerate() {
            b.integrate_wrench(acc[i].0, acc[i].1, dt);
        }
    }
}

/// The rover's radius about its CoM: the chassis's bounding radius, or a wheel's reach (mount,
/// suspension rest length and wheel radius) where that is farther.
fn rover_view_radius(lattice: &VoxelCraft, rover: &Rover) -> f64 {
    let chassis = craft_bounding_radius(lattice).unwrap_or(0.0);
    rover
        .wheels
        .iter()
        .map(|w| w.mount.length() + w.rest_length + w.radius)
        .fold(chassis, f64::max)
}
