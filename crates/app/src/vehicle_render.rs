//! Draws a craft's vehicle parts (WI 3631), wherever a scene shows them.
//!
//! [`pieces`] lists what is drawn: each model of each part the catalogue knows, and the boxes of the
//! others. [`Placer`] says where each piece is in the craft's frame, from the craft and its
//! [`RunningGear`]. The rover's wheels move on their own and a truck has solid axles, so an axle is
//! drawn through the hubs of its two wheels, and everything on it goes with it.
//!
//! The pieces are children of one [`VehicleRoot`], which the scene places as it does the craft.
//! Parts that are only being considered hang from a [`VehicleCopy`] instead, and are see-through.

use std::path::PathBuf;

use bevy::ecs::system::SystemParam;
use bevy::gltf::{GltfAssetLabel, GltfMesh};
use bevy::light::NotShadowCaster;
use bevy::math::{DMat3, DQuat, DVec3};
use bevy::prelude::*;

use sounding_sim::collision::BoxShape;
use sounding_sim::rover::{Rover, Wheel};
use sounding_sim::scenario::ScenarioRoots;
use sounding_sim::vehicle::catalogue::{
    End, Fit, Model, Motion, VehicleCatalogue, SHIPPED_CATALOGUE_ID,
};
use sounding_sim::vehicle::{Job, VehiclePart};
use sounding_sim::voxel::VoxelCraft;

/// The least a squashed model's height is, as a share of its built height.
const LEAST_SQUASH: f64 = 0.1;
/// The least built height of a gap (m) that squashes the model in it. One on its side is as built.
const LEAST_GAP: f64 = 0.01;

// ---- what is drawn ------------------------------------------------------------------------------

/// One drawn piece of a craft: a model of a part, or one of its boxes.
#[derive(Component, Clone, Debug, PartialEq)]
pub struct Piece {
    /// The part's id.
    pub part: u32,
    pub shape: Shape,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    Model(Model),
    Box(BoxShape),
}

/// What is drawn of a craft's vehicle parts, in the order of the parts.
pub fn pieces(craft: &VoxelCraft, catalogue: &VehicleCatalogue) -> Vec<Piece> {
    let of_part = |p: &VehiclePart| -> Vec<Piece> {
        let shapes: Vec<Shape> = match catalogue.entry(&p.name) {
            Some(entry) => entry.models.iter().cloned().map(Shape::Model).collect(),
            None => p.boxes.iter().copied().map(Shape::Box).collect(),
        };
        let piece = |shape| Piece { part: p.id, shape };
        shapes.into_iter().map(piece).collect()
    };
    craft.vehicle_parts.iter().flat_map(of_part).collect()
}

// ---- where it is --------------------------------------------------------------------------------

/// Where a craft's wheels are. A wheel it does not mention is as built, so the default is the whole craft
/// as built.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RunningGear {
    pub wheels: Vec<WheelState>,
}

/// A wheel, in the craft's frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelState {
    /// The vehicle part it is.
    pub part: u32,
    pub hub: DVec3,
    /// How far it is steered to the left (rad), a bent rim's lean included.
    pub steer: f64,
    /// How far it has rolled forward (rad).
    pub roll: f64,
    /// Its radius against the one it was built with.
    pub size: f64,
    pub lost: bool,
}

impl RunningGear {
    /// Reads it from a rover assembled from `craft`, whose centre of mass is `com`. `parts` and `rolled`
    /// go by wheel: the vehicle part each came from, and how far it has turned (rad).
    pub fn of(
        craft: &VoxelCraft,
        rover: &Rover,
        com: DVec3,
        parts: &[Option<u32>],
        rolled: &[f64],
    ) -> Self {
        // An axle drops along the world's up, not the craft's.
        let down = rover.body.orientation.inverse() * DVec3::NEG_Y;
        let wheels = rover.wheels.iter().zip(parts).zip(rolled);
        let state = |((w, part), roll): ((&Wheel, &Option<u32>), &f64)| {
            let part = craft.vehicle_part((*part)?)?;
            let Job::Wheel(built) = part.job else {
                return None;
            };
            Some(WheelState {
                part: part.id,
                hub: com + w.mount + down * w.axle_drop,
                steer: w.steer + w.steer_bias,
                roll: *roll,
                size: w.radius / (built.rim_radius + built.tire.profile),
                lost: w.inert,
            })
        };
        Self {
            wheels: wheels.filter_map(state).collect(),
        }
    }

    fn wheel(&self, part: u32) -> Option<&WheelState> {
        self.wheels.iter().find(|w| w.part == part)
    }
}

/// How an axle has moved since it was built: turned about `from`, which is now at `to`.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Moved {
    from: DVec3,
    to: DVec3,
    turn: DQuat,
}

impl Moved {
    const STILL: Self = Self {
        from: DVec3::ZERO,
        to: DVec3::ZERO,
        turn: DQuat::IDENTITY,
    };

    fn point(&self, at: DVec3) -> DVec3 {
        self.to + self.turn * (at - self.from)
    }
}

/// Places the pieces of one craft in one state of its running gear.
pub struct Placer<'a> {
    craft: &'a VoxelCraft,
    gear: &'a RunningGear,
    /// Each axle's id and movement.
    axles: Vec<(u32, Moved)>,
}

impl<'a> Placer<'a> {
    pub fn new(craft: &'a VoxelCraft, gear: &'a RunningGear) -> Self {
        let axles = craft
            .vehicle_parts
            .iter()
            .filter(|p| matches!(p.job, Job::Axle { .. }))
            .map(|p| (p.id, axle_movement(craft, gear, p)))
            .collect();
        Self { craft, gear, axles }
    }

    /// Where a piece is. Nothing for a part the craft does not have.
    pub fn place(&self, piece: &Piece) -> Option<Transform> {
        let part = self.craft.vehicle_part(piece.part)?;
        Some(match &piece.shape {
            Shape::Model(m) => self.model(part, m),
            Shape::Box(b) => self.block(part, b),
        })
    }

    /// How the axle a part is, or is on, has moved.
    fn axle(&self, part: &VehiclePart) -> Moved {
        let of = |id: u32| self.axles.iter().find(|(axle, _)| *axle == id);
        of(part.id)
            .or_else(|| of(part.mounting.as_ref()?.on))
            .map_or(Moved::STILL, |(_, moved)| *moved)
    }

    /// A wheel's hub, and its turn before it rolls. As built for a wheel with no state.
    fn hub(&self, part: &VehiclePart) -> (DVec3, DQuat, Option<&WheelState>) {
        let state = self.gear.wheel(part.id);
        let (hub, steer) = state.map_or((part.place, 0.0), |w| (w.hub, w.steer));
        let turn = self.axle(part).turn * DQuat::from_rotation_y(steer);
        (hub, turn, state)
    }

    fn model(&self, part: &VehiclePart, m: &Model) -> Transform {
        // A mirror image turns the other way about every axis but the one mirrored.
        let r = m.turn.rotation();
        let (side, r) = if part.mirrored {
            (-1.0, DQuat::from_xyzw(r.x, -r.y, -r.z, r.w))
        } else {
            (1.0, r)
        };
        let mirror = DVec3::new(side, 1.0, 1.0);
        let offset = part.turn * (m.place * mirror);
        let turn = part.turn * r;
        let scale = mirror * m.scale;
        match m.moves {
            Motion::Body => transform(part.place + offset, turn, scale),
            Motion::Axle => {
                let axle = self.axle(part);
                let at = axle.point(part.place + offset);
                transform(at, axle.turn * turn, scale)
            }
            Motion::Wheel => {
                let (hub, before, state) = self.hub(part);
                let (roll, size) = state.map_or((0.0, 1.0), |w| (w.roll, shown_size(w)));
                let wheel = before * DQuat::from_rotation_x(roll);
                transform(hub + wheel * offset * size, wheel * turn, scale * size)
            }
            Motion::Between { axle, body, fit } => {
                let at = |p: DVec3| part.place + part.turn * (p * mirror);
                let (axle, body) = (at(axle), at(body));
                self.between(part, axle, body, fit, mirror)
            }
        }
    }

    /// A model that fills the gap between a point of the axle and one of the body, both as built.
    fn between(
        &self,
        part: &VehiclePart,
        axle: DVec3,
        body: DVec3,
        fit: Fit,
        mirror: DVec3,
    ) -> Transform {
        let now = self.axle(part).point(axle);
        // The part's turn, then the shortest one that brings the model's `along` to `line`.
        let towards = |along: DVec3, line: DVec3| {
            let along = part.turn * along;
            let line = line.normalize_or(along);
            (DQuat::from_rotation_arc(along, line) * part.turn).normalize()
        };
        match fit {
            Fit::Stretched => {
                let line = now - body;
                let scale = mirror * DVec3::new(1.0, 1.0, line.length());
                transform(body, towards(DVec3::Z, line), scale)
            }
            Fit::Leaning(end) => {
                let at = match end {
                    End::Axle => now,
                    End::Body => body,
                };
                transform(at, towards(DVec3::Y, body - now), mirror)
            }
            Fit::Squashed => {
                let built = body.y - axle.y;
                let share = if built >= LEAST_GAP {
                    ((body.y - now.y) / built).max(LEAST_SQUASH)
                } else {
                    1.0
                };
                transform(body, part.turn, mirror * DVec3::new(1.0, share, 1.0))
            }
        }
    }

    /// A box of a part, for a cube 1 m on a side. The part's job says what it moves with.
    fn block(&self, part: &VehiclePart, b: &BoxShape) -> Transform {
        let size = 2.0 * b.half_extents;
        if part.is_wheel() {
            let (hub, turn, state) = self.hub(part);
            let shown = state.map_or(1.0, shown_size);
            let at = hub + turn * (b.center - part.place) * shown;
            return transform(at, turn, size * shown);
        }
        let axle = self.axle(part);
        transform(axle.point(b.center), axle.turn, size)
    }
}

/// The size a wheel is drawn at. A replay restores nothing but a piece's transform, so a wheel that is
/// gone is drawn at no size.
fn shown_size(w: &WheelState) -> f64 {
    if w.lost {
        0.0
    } else {
        w.size
    }
}

fn transform(at: DVec3, turn: DQuat, scale: DVec3) -> Transform {
    Transform {
        translation: at.as_vec3(),
        rotation: turn.as_quat().normalize(),
        scale: scale.as_vec3(),
    }
}

/// How an axle has moved: as a solid piece, so that the line through its two hubs as built comes to the
/// line through them now. A hub whose wheel is lost is as built.
fn axle_movement(craft: &VoxelCraft, gear: &RunningGear, axle: &VehiclePart) -> Moved {
    // The hub on each side, as built and now. The first wheel by id places its side, if it is still there.
    let on_side = |left: bool| {
        craft
            .vehicle_parts
            .iter()
            .filter(|p| p.is_wheel() && p.mounting.as_ref().is_some_and(|m| m.on == axle.id))
            .filter(|p| (p.place.x >= axle.place.x) == left)
            .min_by_key(|p| p.id)
    };
    let sides = [true, false].map(on_side);
    let now = sides.map(|p| {
        let p = p?;
        match gear.wheel(p.id) {
            Some(w) if w.lost => None,
            Some(w) => Some(w.hub),
            None => Some(p.place),
        }
    });
    // A side that never had a wheel is where the other's is, across the axle's middle.
    let across = |at: DVec3| DVec3::new(2.0 * axle.place.x - at.x, at.y, at.z);
    let built = match sides.map(|p| p.map(|p| p.place)) {
        [Some(left), Some(right)] => [left, right],
        [Some(left), None] => [left, across(left)],
        [None, Some(right)] => [across(right), right],
        [None, None] => return Moved::STILL,
    };
    let now = [0, 1].map(|i| now[i].unwrap_or(built[i]));
    let (Some(was), Some(is)) = (axle_axes(built), axle_axes(now)) else {
        return Moved::STILL;
    };
    Moved {
        from: (built[0] + built[1]) / 2.0,
        to: (now[0] + now[1]) / 2.0,
        turn: (is * was.inverse()).normalize(),
    }
}

/// The axes of an axle through a left and a right hub, its up square to the craft's forward. Nothing if
/// it points straight ahead.
fn axle_axes([left, right]: [DVec3; 2]) -> Option<DQuat> {
    let y = DVec3::Z.cross(left - right).try_normalize()?;
    let x = (left - right).normalize();
    Some(DQuat::from_mat3(&DMat3::from_cols(x, y, x.cross(y))))
}

// ---- drawing it ---------------------------------------------------------------------------------

/// The catalogue the parts are drawn from, and the folder it is loaded from.
#[derive(Resource)]
pub struct VehicleParts {
    pub content: PathBuf,
    pub catalogue: VehicleCatalogue,
    /// The vehicle parts last drawn, whose warning has been given.
    drawn: Vec<VehiclePart>,
}

impl VehicleParts {
    /// Not loaded yet. Its catalogue is empty.
    pub fn from_folder(content: PathBuf) -> Self {
        Self {
            content,
            catalogue: VehicleCatalogue::default(),
            drawn: Vec::new(),
        }
    }

    /// Loads the catalogue. Without one it stays empty, which draws every part as boxes.
    fn load(&mut self) -> Result<(), String> {
        let found = VehicleCatalogue::load(&self.content, SHIPPED_CATALOGUE_ID);
        self.catalogue = found.map_err(|e| e.to_string())?;
        Ok(())
    }

    /// The warning that names each part of a craft that is drawn as boxes, unless these parts were the
    /// last drawn.
    pub fn warning(&mut self, craft: &VoxelCraft) -> Option<String> {
        if craft.vehicle_parts == self.drawn {
            return None;
        }
        self.drawn.clone_from(&craft.vehicle_parts);
        let unknown = |p: &&VehiclePart| self.catalogue.entry(&p.name).is_none();
        let named = |p: &VehiclePart| format!("{} ({})", p.id, p.name);
        let boxed: Vec<String> = craft
            .vehicle_parts
            .iter()
            .filter(unknown)
            .map(named)
            .collect();
        (!boxed.is_empty()).then(|| {
            format!(
                "no models for vehicle parts {}: they are drawn as boxes",
                boxed.join(", ")
            )
        })
    }
}

impl Default for VehicleParts {
    fn default() -> Self {
        Self::from_folder(ScenarioRoots::default().content)
    }
}

/// Startup: loads the catalogue, and stops the scene if it cannot.
pub fn load_catalogue_or_stop(mut parts: ResMut<VehicleParts>) {
    if let Err(e) = parts.load() {
        panic!("{e}");
    }
}

/// Startup: loads the catalogue, and logs an error if it cannot.
pub fn load_catalogue(mut parts: ResMut<VehicleParts>) {
    if let Err(e) = parts.load() {
        error!("{e}: vehicle parts are drawn as boxes");
    }
}

/// The craft's frame, which its pieces hang from.
#[derive(Component)]
pub struct VehicleRoot;

/// Parts that are not on the craft, drawn see-through where they would go (WI 3632).
#[derive(Component)]
pub struct VehicleCopy;

/// A piece whose model is one mesh of its file, until that has loaded.
#[derive(Component)]
pub struct AwaitsMesh(Handle<GltfMesh>);

/// What it takes to draw a craft's vehicle parts.
#[derive(SystemParam)]
pub struct VehicleDrawer<'w, 's> {
    commands: Commands<'w, 's>,
    assets: Res<'w, AssetServer>,
    meshes: ResMut<'w, Assets<Mesh>>,
    materials: ResMut<'w, Assets<StandardMaterial>>,
    parts: ResMut<'w, VehicleParts>,
}

impl VehicleDrawer<'_, '_> {
    /// Draws the craft's vehicle parts under a new [`VehicleRoot`] with `tags`, each piece with
    /// `piece_tags`. Warns of the parts drawn as boxes. A craft with no vehicle parts gets nothing.
    pub fn draw(
        &mut self,
        craft: &VoxelCraft,
        gear: &RunningGear,
        root: Transform,
        tags: impl Bundle,
        piece_tags: impl Bundle + Clone,
    ) {
        if let Some(warning) = self.parts.warning(craft) {
            warn!("{warning}");
        }
        if craft.vehicle_parts.is_empty() {
            return;
        }
        let tags = (VehicleRoot, root, tags);
        self.draw_pieces(craft, gear, tags, piece_tags);
    }

    /// Draws these parts as built, see-through, under a new [`VehicleCopy`] with `tags`.
    pub fn draw_copy(&mut self, parts: &[VehiclePart], tags: impl Bundle) {
        let mut craft = VoxelCraft::new(1.0);
        craft.vehicle_parts = parts.to_vec();
        let gear = RunningGear::default();
        let tags = (VehicleCopy, Transform::default(), tags);
        self.draw_pieces(&craft, &gear, tags, ());
    }

    /// Draws the pieces of a craft's parts under a new entity with `tags`.
    fn draw_pieces(
        &mut self,
        craft: &VoxelCraft,
        gear: &RunningGear,
        tags: impl Bundle,
        piece_tags: impl Bundle + Clone,
    ) {
        let placer = Placer::new(craft, gear);
        let mut unit = None;
        let root = self.commands.spawn((Visibility::default(), tags)).id();
        for piece in pieces(craft, &self.parts.catalogue) {
            let Some(at) = placer.place(&piece) else {
                continue;
            };
            let mut e =
                self.commands
                    .spawn((at, Visibility::default(), ChildOf(root), piece_tags.clone()));
            match &piece.shape {
                Shape::Model(m) => match m.mesh {
                    None => {
                        let scene = GltfAssetLabel::Scene(0).from_asset(m.file.clone());
                        e.insert(WorldAssetRoot(self.assets.load(scene)));
                    }
                    Some(i) => {
                        let mesh = GltfAssetLabel::Mesh(i).from_asset(m.file.clone());
                        e.insert(AwaitsMesh(self.assets.load(mesh)));
                    }
                },
                Shape::Box(_) => {
                    let (mesh, material) = unit
                        .get_or_insert_with(|| {
                            let plain = StandardMaterial {
                                base_color: Color::srgb(0.45, 0.47, 0.50),
                                perceptual_roughness: 0.9,
                                ..default()
                            };
                            let cube = Mesh::from(Cuboid::from_length(1.0));
                            (self.meshes.add(cube), self.materials.add(plain))
                        })
                        .clone();
                    e.insert((Mesh3d(mesh), MeshMaterial3d(material)));
                }
            }
            e.insert(piece);
        }
    }
}

/// Gives each piece that waits for one mesh of a file that mesh, with its materials, once it has loaded.
pub fn fill_meshes(
    mut commands: Commands,
    assets: Res<AssetServer>,
    loaded: Res<Assets<GltfMesh>>,
    waiting: Query<(Entity, &AwaitsMesh)>,
) {
    for (e, wanted) in &waiting {
        let Some(mesh) = loaded.get(&wanted.0) else {
            continue;
        };
        commands.entity(e).remove::<AwaitsMesh>();
        for p in &mesh.primitives {
            // The engine keeps a `StandardMaterial` beside each glTF one, under its label.
            let material = p.material.as_ref().and_then(|m| m.path());
            let material = material.map(|path| format!("{path}/std"));
            let material: Handle<StandardMaterial> =
                material.map_or_else(Handle::default, |path| assets.load(path));
            commands.spawn((Mesh3d(p.mesh.clone()), MeshMaterial3d(material), ChildOf(e)));
        }
    }
}

const COPY_COLOUR: Color = Color::srgba(0.35, 0.80, 1.0, 0.35);

/// Makes each mesh that has come under a [`VehicleCopy`] see-through and keeps it from casting a shadow.
/// Run it after scenes spawn and before the frame's visibility is worked out.
pub fn make_copies_see_through(
    mut commands: Commands,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut see_through: Local<Option<Handle<StandardMaterial>>>,
    copies: Query<(), With<VehicleCopy>>,
    parents: Query<&ChildOf>,
    mut meshes: Query<
        (Entity, &mut MeshMaterial3d<StandardMaterial>),
        Added<MeshMaterial3d<StandardMaterial>>,
    >,
) {
    for (e, mut material) in &mut meshes {
        if !parents.iter_ancestors(e).any(|a| copies.contains(a)) {
            continue;
        }
        let see_through = see_through.get_or_insert_with(|| {
            materials.add(StandardMaterial {
                base_color: COPY_COLOUR,
                alpha_mode: AlphaMode::Blend,
                ..default()
            })
        });
        material.0 = see_through.clone();
        commands.entity(e).insert(NotShadowCaster);
    }
}

#[cfg(test)]
pub mod tests;
