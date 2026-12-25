//! The vehicle part catalogue (WI 3631): the parts a craft can be given, as a runtime-loaded content
//! document (`content/catalogs/<id>.ron`).
//!
//! An entry holds a part's numbers, its models and how each moves, and the mounting points it offers.
//! [`VehicleCatalogue::fit`] copies the numbers into the craft, so the catalogue is needed to place
//! parts and to draw them and never to drive them: a later change to it does not change a saved
//! vehicle.
//!
//! The models are data here. Nothing in this crate opens one.

use super::{needs_axle, part_fault, Job, Mounting, VehiclePart, REACH};
use crate::collision::BoxShape;
use crate::voxel::VoxelCraft;
use glam::{DMat3, DQuat, DVec3};
use serde::Deserialize;
use std::collections::HashSet;
use std::fmt;
use std::path::{Component, Path, PathBuf};

/// Version of the document's format. A document of another version is refused.
pub const CATALOGUE_FORMAT_VERSION: u32 = 1;
/// The id of the shipped document (`content/catalogs/vehicle-parts.ron`).
pub const SHIPPED_CATALOGUE_ID: &str = "vehicle-parts";
/// The folder under the content root that catalogues are in.
const CATALOGUE_DIR: &str = "catalogs";

/// The scales a model may have.
const MODEL_SCALES: std::ops::RangeInclusive<f64> = 1.0e-3..=1.0e3;
/// The least distance between the two points a model moves between (m).
const MIN_SPAN: f64 = 0.01;

/// A kind of part, as the document gives it. Places are in the part's own frame.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CatalogueEntry {
    /// What a craft calls the part ([`VehiclePart::name`]).
    pub name: String,
    pub display_name: String,
    /// The kind of point it goes on; `None` for a root.
    #[serde(default)]
    pub fits: Option<String>,
    /// Mass (kg).
    pub mass: f64,
    /// The force (N) its joint holds; `None` for a joint that does not fail by itself.
    #[serde(default)]
    pub strength: Option<f64>,
    pub boxes: Vec<BoxShape>,
    pub job: Job,
    pub models: Vec<Model>,
    #[serde(default)]
    pub points: Vec<MountingPoint>,
}

/// A point of a part that another part goes on.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MountingPoint {
    pub name: String,
    /// What goes here: the parts that fit this kind.
    pub kind: String,
    pub place: DVec3,
    #[serde(default)]
    pub turn: Turn,
    /// Whether what goes here is the mirror image, left for right, of what goes on its partner.
    #[serde(default)]
    pub mirrored: bool,
    /// The point on the other side of the same part.
    #[serde(default)]
    pub partner: Option<String>,
}

/// A turn in degrees: about X, then Y, then Z.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Turn {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// One drawn piece of a part.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Model {
    /// The `.glb`, from the asset folder.
    pub file: String,
    /// The mesh in the file, by index; `None` for all of them.
    #[serde(default)]
    pub mesh: Option<usize>,
    #[serde(default)]
    pub place: DVec3,
    #[serde(default)]
    pub turn: Turn,
    #[serde(default = "one")]
    pub scale: f64,
    #[serde(default)]
    pub moves: Motion,
}

fn one() -> f64 {
    1.0
}

/// What a model moves with.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum Motion {
    /// The vehicle's body.
    #[default]
    Body,
    /// The axle its part is, or is on.
    Axle,
    /// Its wheel.
    Wheel,
    /// Both ends of a gap: `axle` is a point the axle carries and `body` one the body carries, each in
    /// the part's frame as built.
    Between { axle: DVec3, body: DVec3, fit: Fit },
}

/// How a model fills a gap.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Fit {
    /// From the body's end, its +Z to the axle's end, lengthened to reach it. The model is 1 m long.
    Stretched,
    /// At one end, its +Y along the line from the axle's end to the body's, its length kept.
    Leaning(End),
    /// At the body's end, not turned, its height scaled with the gap's.
    Squashed,
}

/// An end of the gap a model fills.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum End {
    Axle,
    Body,
}

impl Turn {
    /// The rotation. A half turn comes out exact.
    pub fn rotation(self) -> DQuat {
        let about = |axis: DVec3, degrees: f64| {
            if degrees.abs() == 180.0 {
                DQuat::from_xyzw(axis.x, axis.y, axis.z, 0.0)
            } else {
                DQuat::from_axis_angle(axis, degrees.to_radians())
            }
        };
        about(DVec3::Z, self.z) * about(DVec3::Y, self.y) * about(DVec3::X, self.x)
    }
}

/// The document, checked.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VehicleCatalogue {
    entries: Vec<CatalogueEntry>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Document {
    #[allow(dead_code)] // read by the probe
    format: u32,
    parts: Vec<CatalogueEntry>,
}

/// What is wrong with a document's text.
#[derive(Clone, Debug, PartialEq)]
pub enum CatalogueError {
    /// It is not a document of the expected shape.
    Parse(String),
    /// It is of another format version.
    Format { found: u32 },
    /// An entry does not hold together.
    Entry { name: String, fault: String },
    /// No entry is a root, so nothing can be built.
    NoRoot,
}

impl fmt::Display for CatalogueError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CatalogueError::Parse(e) => write!(f, "it does not parse: {e}"),
            CatalogueError::Format { found } => write!(
                f,
                "its format is {found}, not the supported {CATALOGUE_FORMAT_VERSION}"
            ),
            CatalogueError::Entry { name, fault } => write!(f, "part `{name}`: {fault}"),
            CatalogueError::NoRoot => write!(f, "no part is a root: each fits a kind of point"),
        }
    }
}

/// Why a catalogue did not load.
#[derive(Clone, Debug, PartialEq)]
pub enum CatalogueLoadError {
    Missing {
        path: PathBuf,
    },
    Io {
        path: PathBuf,
        error: String,
    },
    Invalid {
        path: PathBuf,
        error: CatalogueError,
    },
}

impl fmt::Display for CatalogueLoadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CatalogueLoadError::Missing { path } => {
                write!(f, "vehicle part catalogue {} is missing", path.display())
            }
            CatalogueLoadError::Io { path, error } => {
                write!(f, "vehicle part catalogue {}: {error}", path.display())
            }
            CatalogueLoadError::Invalid { path, error } => {
                write!(f, "vehicle part catalogue {}: {error}", path.display())
            }
        }
    }
}

impl std::error::Error for CatalogueLoadError {}

impl VehicleCatalogue {
    /// Loads `<content_root>/catalogs/<id>.ron`.
    pub fn load(content_root: &Path, id: &str) -> Result<Self, CatalogueLoadError> {
        let path = content_root.join(CATALOGUE_DIR).join(format!("{id}.ron"));
        if !path.exists() {
            return Err(CatalogueLoadError::Missing { path });
        }
        let text = match std::fs::read_to_string(&path) {
            Ok(text) => text,
            Err(e) => {
                let error = e.to_string();
                return Err(CatalogueLoadError::Io { path, error });
            }
        };
        Self::from_ron(&text).map_err(|error| CatalogueLoadError::Invalid { path, error })
    }

    /// Reads and checks a document's text.
    pub fn from_ron(text: &str) -> Result<Self, CatalogueError> {
        #[derive(Deserialize)]
        struct Probe {
            format: u32,
        }
        let parse = |e: ron::error::SpannedError| CatalogueError::Parse(e.to_string());
        let probe: Probe = ron::from_str(text).map_err(parse)?;
        if probe.format != CATALOGUE_FORMAT_VERSION {
            return Err(CatalogueError::Format {
                found: probe.format,
            });
        }
        let document: Document = ron::from_str(text).map_err(parse)?;
        Self::checked(document.parts)
    }

    /// A catalogue of these entries, if they hold together.
    pub fn checked(entries: Vec<CatalogueEntry>) -> Result<Self, CatalogueError> {
        let mut names = HashSet::new();
        for e in &entries {
            let fault = if names.insert(e.name.as_str()) {
                entry_fault(e, &entries)
            } else {
                Some("its name is used twice".to_owned())
            };
            if let Some(fault) = fault {
                let name = e.name.clone();
                return Err(CatalogueError::Entry { name, fault });
            }
        }
        if entries.iter().all(|e| e.fits.is_some()) {
            return Err(CatalogueError::NoRoot);
        }
        Ok(Self { entries })
    }

    /// The entries, in the document's order.
    pub fn entries(&self) -> &[CatalogueEntry] {
        &self.entries
    }

    /// The entry with this name.
    pub fn entry(&self, name: &str) -> Option<&CatalogueEntry> {
        self.entries.iter().find(|e| e.name == name)
    }

    /// Puts the part `name` on a craft and gives its id: on the point `on` (a part's id and the point's
    /// name), or as the root. A refusal says why, and changes nothing.
    pub fn fit(
        &self,
        craft: &mut VoxelCraft,
        name: &str,
        on: Option<(u32, &str)>,
    ) -> Result<u32, String> {
        let part = self.fitted(craft, name, on)?;
        let id = part.id;
        craft.vehicle_parts.push(part);
        Ok(id)
    }

    /// Puts the part `name` on a craft as [`VehicleCatalogue::fit`] does, and with `both_sides` another
    /// on the partner of the point, if it has one that is free. Gives their ids, that of the part on `on`
    /// first.
    pub fn fit_sides(
        &self,
        craft: &mut VoxelCraft,
        name: &str,
        on: Option<(u32, &str)>,
        both_sides: bool,
    ) -> Result<Vec<u32>, String> {
        let mut added = vec![self.fit(craft, name, on)?];
        if let (true, Some((id, point))) = (both_sides, on) {
            let of = craft.vehicle_part(id).and_then(|p| self.entry(&p.name));
            let point = of.and_then(|e| e.points.iter().find(|p| p.name == point));
            if let Some(partner) = point.and_then(|p| p.partner.as_deref()) {
                added.extend(self.fit(craft, name, Some((id, partner))));
            }
        }
        Ok(added)
    }

    /// The part `name` at every place on a craft where [`VehicleCatalogue::fit`] would put it now, in the
    /// order of the craft's parts and of their points. Each has the id it would get by going on next, so
    /// they share one.
    pub fn places(&self, craft: &VoxelCraft, name: &str) -> Vec<VehiclePart> {
        let points = craft.vehicle_parts.iter().flat_map(|p| {
            let points = self.entry(&p.name).map(|e| e.points.as_slice());
            let points = points.unwrap_or_default().iter();
            points.map(|point| Some((p.id, point.name.as_str())))
        });
        std::iter::once(None)
            .chain(points)
            .filter_map(|on| self.fitted(craft, name, on).ok())
            .collect()
    }

    /// The part `name` as it would be on a craft, or why it cannot go there.
    fn fitted(
        &self,
        craft: &VoxelCraft,
        name: &str,
        on: Option<(u32, &str)>,
    ) -> Result<VehiclePart, String> {
        let refuse = |why: String| match on {
            Some((id, point)) => Err(format!(
                "cannot put `{name}` on point `{point}` of part {id}: {why}"
            )),
            None => Err(format!("cannot put `{name}` down as the root: {why}")),
        };
        let Some(entry) = self.entry(name) else {
            return refuse("the catalogue has no such part".into());
        };
        let highest = craft.vehicle_parts.iter().map(|p| p.id).max();
        let Some(id) = highest.unwrap_or(0).checked_add(1) else {
            return refuse("no id is left".into());
        };
        let part = match on {
            None => {
                if let Some(fits) = &entry.fits {
                    return refuse(format!("it goes on a point of kind `{fits}`"));
                }
                if let Some(root) = craft.vehicle_root() {
                    return refuse(format!("the craft has a root, part {}", root.id));
                }
                entry.part(id, None, Pose::default())
            }
            Some((on, point)) => {
                let Some(parent) = craft.vehicle_part(on) else {
                    return refuse("the craft has no such part".into());
                };
                let points = self.entry(&parent.name).map(|e| e.points.as_slice());
                let Some(p) = points.unwrap_or_default().iter().find(|p| p.name == point) else {
                    return refuse(format!("`{}` has no such point", parent.name));
                };
                if entry.fits.as_ref() != Some(&p.kind) {
                    return refuse(format!("the point is for kind `{}`", p.kind));
                }
                // The craft keeps its own numbers, so its part need not have the job the catalogue gives it.
                if needs_axle(&entry.job) && !matches!(parent.job, Job::Axle { .. }) {
                    return refuse(format!(
                        "it must be on an axle, and `{}` is not one",
                        parent.name
                    ));
                }
                let taken = |q: &&VehiclePart| {
                    let m = q.mounting.as_ref();
                    m.is_some_and(|m| m.on == on && m.point == point)
                };
                if let Some(there) = craft.vehicle_parts.iter().find(taken) {
                    return refuse(format!("part {} ({}) is on it", there.id, there.name));
                }
                let mounting = Mounting {
                    on,
                    point: point.to_owned(),
                    strength: entry.strength,
                };
                entry.part(id, Some(mounting), Pose::of(parent).then(p))
            }
        };
        if let Some(fault) = part_fault(&part) {
            return refuse(fault.into());
        }
        Ok(part)
    }
}

/// Where a part is, how it is turned, and whether it is its own mirror image.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Pose {
    place: DVec3,
    turn: DQuat,
    mirrored: bool,
}

impl Pose {
    fn of(part: &VehiclePart) -> Self {
        Self {
            place: part.place,
            turn: part.turn,
            mirrored: part.mirrored,
        }
    }

    /// Where a point of the part's own frame is in the craft's.
    fn point(&self, at: DVec3) -> DVec3 {
        self.place + self.turn * mirror_if(self.mirrored, at)
    }

    /// The pose of what goes on `point` of a part with this pose.
    fn then(&self, point: &MountingPoint) -> Self {
        // A mirror image turns the other way about every axis but the one mirrored.
        let r = point.turn.rotation();
        let turn = if self.mirrored {
            DQuat::from_xyzw(r.x, -r.y, -r.z, r.w)
        } else {
            r
        };
        Self {
            place: self.point(point.place),
            turn: (self.turn * turn).normalize(),
            mirrored: self.mirrored != point.mirrored,
        }
    }
}

fn mirror_if(mirrored: bool, at: DVec3) -> DVec3 {
    if mirrored {
        DVec3::new(-at.x, at.y, at.z)
    } else {
        at
    }
}

impl CatalogueEntry {
    /// The part as a craft holds it, each box being the one square to the craft's axes that encloses it.
    fn part(&self, id: u32, mounting: Option<Mounting>, pose: Pose) -> VehiclePart {
        let turn = DMat3::from_quat(pose.turn);
        let boxes = self.boxes.iter().map(|b| BoxShape {
            center: pose.point(b.center),
            half_extents: turn.x_axis.abs() * b.half_extents.x
                + turn.y_axis.abs() * b.half_extents.y
                + turn.z_axis.abs() * b.half_extents.z,
        });
        VehiclePart {
            id,
            name: self.name.clone(),
            mounting,
            place: pose.place,
            turn: pose.turn,
            mirrored: pose.mirrored,
            mass: self.mass,
            boxes: boxes.collect(),
            job: self.job,
        }
    }
}

/// What is wrong with an entry among `all`, if anything.
fn entry_fault(e: &CatalogueEntry, all: &[CatalogueEntry]) -> Option<String> {
    let mounting = e.fits.as_ref().map(|_| Mounting {
        on: 0,
        point: String::new(),
        strength: e.strength,
    });
    if let Some(fault) = part_fault(&e.part(1, mounting, Pose::default())) {
        return Some(fault.into());
    }
    if e.models.is_empty() {
        return Some("it has no models".into());
    }
    if let Some(fault) = e.models.iter().find_map(|m| model_fault(m, &e.job)) {
        return Some(fault.into());
    }
    let offering = |kind: &str| -> Vec<&CatalogueEntry> {
        let offers = |o: &&CatalogueEntry| o.points.iter().any(|p| p.kind == kind);
        all.iter().filter(offers).collect()
    };
    if let Some(kind) = &e.fits {
        let on = offering(kind);
        if on.is_empty() {
            return Some(format!("no part has a point of kind `{kind}`"));
        }
        if needs_axle(&e.job) {
            if let Some(o) = on.iter().find(|o| !matches!(o.job, Job::Axle { .. })) {
                return Some(format!(
                    "it must be on an axle, and `{}` has a point of kind `{kind}`",
                    o.name
                ));
            }
        }
    } else if needs_axle(&e.job) {
        return Some("it must be on an axle".into());
    }
    for (i, p) in e.points.iter().enumerate() {
        let fault = |what: &str| Some(format!("its point `{}`: {what}", p.name));
        if e.points[..i].iter().any(|q| q.name == p.name) {
            return fault("the name is used twice");
        }
        if !within_reach(p.place) || !turn_is_finite(p.turn) {
            return fault("its place and turn must be finite, and within 1 km");
        }
        if !all.iter().any(|o| o.fits.as_ref() == Some(&p.kind)) {
            return fault(&format!("no part fits kind `{}`", p.kind));
        }
        let Some(partner) = &p.partner else { continue };
        let there = e.points.iter().find(|q| &q.name == partner);
        match there {
            _ if partner == &p.name => return fault("it is its own partner"),
            None => return fault(&format!("its partner `{partner}` is not on this part")),
            Some(q) if q.kind != p.kind => {
                return fault(&format!("its partner `{partner}` is of another kind"))
            }
            Some(q) if q.partner.as_ref() != Some(&p.name) => {
                return fault(&format!("its partner `{partner}` does not name it back"))
            }
            Some(_) => {}
        }
    }
    None
}

/// What is wrong with a model of a part with this job, if anything.
fn model_fault(m: &Model, job: &Job) -> Option<&'static str> {
    if !is_model_path(&m.file) {
        return Some("a model's file must be a `.glb` under `models/`");
    }
    if !MODEL_SCALES.contains(&m.scale) {
        return Some("a model's scale must be from 0.001 to 1000");
    }
    if !within_reach(m.place) || !turn_is_finite(m.turn) {
        return Some("a model's place and turn must be finite, and within 1 km");
    }
    match m.moves {
        Motion::Wheel if !matches!(job, Job::Wheel(_)) => {
            Some("a model moves with its wheel, and the part is not one")
        }
        Motion::Body if matches!(job, Job::Wheel(_) | Job::Axle { .. }) => {
            Some("a model of a wheel or an axle must say what it moves with")
        }
        Motion::Between { axle, body, fit } => {
            if m.place != DVec3::ZERO || m.turn != Turn::default() || m.scale != 1.0 {
                return Some("a model between two points has no place, turn or scale of its own");
            }
            if !within_reach(axle) || !within_reach(body) {
                return Some("a model's two points must be finite, and within 1 km");
            }
            let up = body - axle;
            let wrong_way = match fit {
                Fit::Stretched => up.z >= 0.0,
                Fit::Leaning(_) => up.y <= 0.0,
                Fit::Squashed => up.y < MIN_SPAN,
            };
            if up.length() < MIN_SPAN {
                Some("a model's two points must be at least 1 cm apart")
            } else if wrong_way {
                Some("a model's two points are the wrong way round for how it fills the gap")
            } else {
                None
            }
        }
        _ => None,
    }
}

fn within_reach(at: DVec3) -> bool {
    at.is_finite() && at.abs().max_element() <= REACH
}

fn turn_is_finite(t: Turn) -> bool {
    t.x.is_finite() && t.y.is_finite() && t.z.is_finite()
}

/// Whether a path names a `.glb` inside the asset folder's `models/`, with nothing in it that an asset
/// server reads as another source or as a label.
fn is_model_path(file: &str) -> bool {
    let mut parts = Path::new(file).components();
    parts.next() == Some(Component::Normal("models".as_ref()))
        && parts.all(|c| matches!(c, Component::Normal(_)))
        // `Path::extension` reads past what trails it: `a.glb/`, `a.glb/.`.
        && file.ends_with(".glb")
        && !file.contains(['\\', ':', '#'])
}

#[cfg(test)]
mod tests;
