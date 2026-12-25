//! The Test world: the craft or rover state and its stepping.

use bevy::math::{DQuat, DVec3};
use bevy::prelude::*;

use sounding_sim::active::ActiveBody;
use sounding_sim::breakage::fracture_on_impact;
use sounding_sim::collision::{
    craft_bounding_radius, craft_bounds, craft_collision_shape, ground_half_space, Bounds,
    BoxShape, CollisionShape, ConvexShape,
};
use sounding_sim::contact::{
    body_contact, body_contact_wrench, ground_contact_wrench, pair_contact, ContactParams,
};
use sounding_sim::contact_surface::ContactSurface;
use sounding_sim::debris::{Debris, Loose, Shape};
use sounding_sim::flight::{flight_step, FlightCraft, FlightParams, GroundContact};
use sounding_sim::fluid::FluidMedium;
use sounding_sim::launch::LaunchPad;
use sounding_sim::medium::max_cross_section;
use sounding_sim::rover::{assemble_rover, Rover, RoverAssembly, Wheel};
use sounding_sim::vehicle::gear::{RunningGear, WheelState};
use sounding_sim::voxel::VoxelCraft;
use sounding_sim::warp::safe_substep_dt;

use super::ground::TestGround;
use super::impact::{ImpactReport, ImpactWatch, LastImpact};
use super::lattice::{assemble_from_lattice, default_lattice, BODY};
use super::obstacles::{
    chassis_parts, rover_collision_shape, rover_obstacle_contact, rover_obstacles,
    vehicle_obstacles, Obstacle,
};

pub(super) const SUBSTEP_DT: f64 = 0.004;

const MAX_SUBSTEPS: u32 = 250;

/// Contact tolerance for the anti-tunnel substep cap, m.
const CONTACT_TOL: f64 = 0.1;

#[derive(PartialEq, Eq, Clone, Copy)]
pub(super) enum CraftState {
    Intact,
    Fractured,
}

/// The grounded workshop Test state for a **rover** build (WI 607): the craft as built, the rover it drives
/// as, what has come off it, and its ground (flat pad or a moon `SurfacePatch`, WI 775). Present only when
/// the build is a rover; the rocket path leaves it `None`.
pub(super) struct RoverState {
    /// The craft as it was built, which a reset gives back.
    pub(super) lattice: VoxelCraft,
    /// Its centre of mass as built, in its own frame. The view centres on this point of the craft, and it
    /// stays the same point when parts come off (WI 3633).
    pub(super) com: DVec3,
    /// Downward gravitational acceleration (m/s²).
    pub(super) gravity: f64,
    /// The rover it drives as; `None` once it is a wreck.
    pub(super) driven: Option<Driven>,
    /// What has come off, or all there is of a wreck.
    pub(super) debris: Debris,
    /// The wheels that have come off, as they last stood on the craft.
    pub(super) lost: Vec<WheelState>,
    pub(super) ground: TestGround,
    /// Throttle intent (−1..1), set by input and routed through the powertrain each frame.
    pub(super) throttle: f64,
    /// Brake torque magnitude applied to every wheel.
    pub(super) brake: f64,
    pub(super) accumulator: f64,
    /// Static obstacles on the pad the rover collides with (WI 610).
    pub(super) obstacles: Vec<Obstacle>,
    /// Whether the rover is in a hit on each obstacle that has been judged (WI 3633).
    pub(super) in_hit: Vec<bool>,
    /// World-space breadcrumb trail the rover leaves, so motion is visible against the
    /// (otherwise self-similar, rover-anchored) flat ground.
    pub(super) track: Vec<DVec3>,
    /// Substep counter for sampling the trail.
    pub(super) record: u32,
    /// Whether a contact episode is open, and its peak closing speed so far (WI 618 diagnostic) —
    /// used to emit a "survived" report when a notable but non-shearing episode ends.
    pub(super) episode: Option<(f64, ImpactReport)>,
    /// Whether the open episode already logged a shear (so its end doesn't double-report).
    pub(super) episode_reported: bool,
    /// The last completed impact, shown on the HUD.
    pub(super) last_impact: Option<LastImpact>,
    /// The in-progress post-impact watch, if any.
    pub(super) watch: Option<ImpactWatch>,
    /// Smoothed steering input (−1..1): ramps toward the key target so a tap is a gentle correction.
    pub(super) steer_input: f64,
    /// The flat-ground height (local y) a voxel wreck rests on: the terrain height under the rover when it
    /// fractured.
    pub(super) debris_ground_y: f64,
    /// The rover's radius about its CoM, wheels included, which sizes the chase camera (WI 3122).
    pub(super) view_radius: f64,
}

/// The rover under Test, and what goes with it.
pub(super) struct Driven {
    pub(super) asm: RoverAssembly,
    /// The craft it is made of: the one that was built, less what has come off.
    pub(super) craft: VoxelCraft,
    /// Its centre of mass, in the craft's frame.
    pub(super) com: DVec3,
    /// Accumulated wheel spin angle (rad) per wheel, for the rolling-wheel render.
    pub(super) spin_angle: Vec<f64>,
    /// Whether the rover is currently airborne (all wheels off the ground), for fall-damage detection.
    pub(super) airborne: bool,
    /// Peak downward speed (m/s) accumulated while airborne — the landing speed when it touches down.
    pub(super) fall_peak: f64,
    /// Its contact with the pad obstacles ([`rover_obstacle_contact`]).
    pub(super) obstacle_contact: ContactParams,
    /// Its chassis's boxes and convex hulls.
    chassis: (Vec<BoxShape>, Vec<ConvexShape>),
    /// What pushes the loose pieces.
    pub(super) pusher: Shape,
}

impl Driven {
    pub(super) fn new(asm: RoverAssembly, craft: VoxelCraft) -> Self {
        let com = com_of(&craft);
        Self {
            spin_angle: vec![0.0; asm.rover.wheels.len()],
            airborne: false,
            fall_peak: 0.0,
            obstacle_contact: rover_obstacle_contact(&craft, &asm.rover, com),
            chassis: chassis_parts(&craft),
            pusher: pusher(&asm, &craft, com),
            asm,
            craft,
            com,
        }
    }

    /// Its collision shape, with the wheels that are left (WI 631c).
    pub(super) fn collision_shape(&self) -> CollisionShape {
        rover_collision_shape(&self.chassis.0, &self.chassis.1, &self.asm.rover, self.com)
    }

    /// Routes the throttle through the powertrain, which burns fuel or charge over `dt`, to the wheels that
    /// drive, and brakes them all.
    pub(super) fn power(&mut self, throttle: f64, brake: f64, dt: f64) {
        let torque = self.asm.powertrain.drive_torque(throttle, dt);
        for (i, w) in self.asm.rover.wheels.iter_mut().enumerate() {
            let drives = self.asm.drive.contains(&i);
            w.drive_torque = if drives { torque } else { 0.0 };
            w.brake = brake;
        }
    }

    /// Takes wheels that have sheared off out of the drive and steer groups.
    pub(super) fn drop_wheels(&mut self, sheared: &[usize]) {
        self.asm.drive.retain(|i| !sheared.contains(i));
        self.asm.steer.retain(|i| !sheared.contains(i));
    }

    /// Takes a hit's or a landing's damage to the wheels into what pushes the loose pieces.
    pub(super) fn reshape(&mut self) {
        self.pusher = pusher(&self.asm, &self.craft, self.com);
    }

    /// The rover of the `rest` of this one's craft, going on from where this one is (WI 3633). Nothing if
    /// the rest has no wheel to go on.
    pub(super) fn going_on(&self, rest: &VoxelCraft) -> Option<Self> {
        // Each field is named, so that a new one is thought about.
        let Self {
            asm: was,
            craft,
            com: _,
            spin_angle,
            airborne,
            fall_peak,
            obstacle_contact: _,
            chassis: _,
            pusher: _,
        } = self;
        let asm = was.going_on(craft, rest)?;
        // A station's wheels never come off, and come before those that are vehicle parts.
        let rolled = |(i, part): (usize, &Option<u32>)| {
            let mut parts = was.wheel_parts.iter();
            let was = part.map_or(Some(i), |_| parts.position(|p| p == part));
            was.map_or(0.0, |i| spin_angle[i])
        };
        let spin_angle = asm.wheel_parts.iter().enumerate().map(rolled).collect();
        Some(Self {
            spin_angle,
            airborne: *airborne,
            fall_peak: *fall_peak,
            ..Self::new(asm, rest.clone())
        })
    }

    /// The wheels to draw as plain tyres with spokes, by index. One that came from a vehicle part is drawn
    /// as that part (WI 3631).
    pub(super) fn plain_wheels(&self) -> impl Iterator<Item = (usize, &Wheel)> {
        let wheels = self.asm.rover.wheels.iter().enumerate();
        wheels.filter(|(i, _)| self.asm.wheel_parts[*i].is_none())
    }
}

fn pusher(asm: &RoverAssembly, craft: &VoxelCraft, com: DVec3) -> Shape {
    Shape::of_rover(craft, &asm.rover, &asm.wheel_parts, com)
}

fn com_of(craft: &VoxelCraft) -> DVec3 {
    let mp = craft.mass_properties();
    mp.map_or(DVec3::ZERO, |mp| mp.center_of_mass)
}

/// Where the craft's frame is in the world.
#[derive(Clone, Copy, Debug)]
pub(super) struct CraftFrame {
    pub(super) at: DVec3,
    pub(super) turn: DQuat,
}

impl RoverState {
    /// Whether it is a voxel rover whose chassis has fractured (WI 629).
    pub(super) fn shattered(&self) -> bool {
        self.driven.is_none() && self.lattice.vehicle_parts.is_empty()
    }

    /// The piece the craft's root part is on, once there is no rover.
    pub(super) fn root_piece(&self) -> Option<&Loose> {
        let root = self.lattice.vehicle_root()?.id;
        let mut pieces = self.debris.pieces.iter();
        pieces.find(|p| p.craft.vehicle_part(root).is_some())
    }

    /// The frame of the craft as its root part has it: on the rover, or on the root's piece. A shattered
    /// voxel rover has none.
    pub(super) fn frame(&self) -> Option<CraftFrame> {
        if let Some(d) = &self.driven {
            let (at, turn) = (d.asm.rover.body.position, d.asm.rover.body.orientation);
            let at = at - turn * d.com;
            return Some(CraftFrame { at, turn });
        }
        let (at, turn) = self.root_piece()?.craft_frame();
        Some(CraftFrame { at, turn })
    }

    /// Where the wheels stand on the rover, the lost ones where they left it. Nothing without a rover.
    pub(super) fn gear(&self) -> RunningGear {
        let mut gear = self.driven.as_ref().map_or_else(RunningGear::default, |d| {
            let (rover, parts) = (&d.asm.rover, &d.asm.wheel_parts);
            RunningGear::of(&self.lattice, rover, d.com, parts, &d.spin_angle)
        });
        gear.wheels.extend(&self.lost);
        gear
    }

    /// The point the rover-anchored render centres on: the craft's centre of mass as built, on the rover or
    /// on the root's piece. A shattered voxel rover's is the middle of its pieces (WI 672), so the ground
    /// grid, the ramp and the debris stay together around the wreck.
    pub(super) fn render_anchor(&self) -> DVec3 {
        if let Some(d) = &self.driven {
            // Said from the body, so that a whole rover's is its position to the bit.
            let body = &d.asm.rover.body;
            return body.position + body.orientation * (self.com - d.com);
        }
        if let Some(f) = self.frame() {
            return f.at + f.turn * self.com;
        }
        let pieces = &self.debris.pieces;
        let sum: DVec3 = pieces.iter().map(|p| p.body.position).sum();
        sum / pieces.len().max(1) as f64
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
        } else if lattice.vehicle_parts.is_empty() {
            rover_obstacles()
        } else {
            vehicle_obstacles(&lattice)
        };
        let mut rover = asm.rover.clone();
        let com = com_of(&lattice);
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
        let view_radius = rover_view_radius(&lattice, &rover);
        world.rover = Some(RoverState {
            com,
            gravity: rover.gravity,
            driven: Some(Driven::new(RoverAssembly { rover, ..asm }, lattice.clone())),
            lattice,
            debris: Debris::default(),
            lost: Vec::new(),
            ground,
            throttle: 0.0,
            brake: 0.0,
            accumulator: 0.0,
            in_hit: vec![false; obstacles.len()],
            obstacles,
            track: Vec::new(),
            record: 0,
            episode: None,
            episode_reported: false,
            last_impact: None,
            watch: None,
            steer_input: 0.0,
            debris_ground_y: 0.0,
            view_radius,
        });
        world
    }

    /// Rebuild the *current* test craft on the pad (the Backspace reset). For a rover, re-assemble
    /// from its source lattice; otherwise re-assemble the flight craft from the lattice it flew.
    pub(super) fn reset(&mut self) {
        if let Some(rs) = &self.rover {
            let lattice = rs.lattice.clone();
            let ground = rs.ground;
            if let Some(asm) = assemble_rover(&lattice, DVec3::ZERO, rs.gravity) {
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
