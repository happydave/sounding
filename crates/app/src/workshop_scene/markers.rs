//! Marker components of the Test entities.

use bevy::prelude::*;

/// Tags every entity owned by Test mode (despawned on leaving Test).
#[derive(Component)]
pub(super) struct TestEntity;

/// The rover Test chase camera, orbited by the gamepad free-look (WI 665).
#[derive(Component)]
pub(super) struct RoverTestCam;

#[derive(Component)]
pub(super) struct CraftMarker;

#[derive(Component)]
pub(super) struct FragmentMarker(pub(super) usize);

#[derive(Component)]
pub(super) struct TestHud;

/// The rover Test's solid chassis skin mesh (WI 608).
#[derive(Component)]
pub(super) struct RoverChassisMesh;

/// A rover Test wheel (tyre) mesh: wheel index, plus the radius it was built at (WI 608); the second
/// field lets the render shrink the mesh when a tire blows and the wheel runs on its smaller rim
/// (WI 631b).
#[derive(Component)]
pub(super) struct RoverWheelMesh(pub(super) usize, pub(super) f32);

/// A rover Test cosmetic part (seat/antenna/solar/bumper) mesh by part index (WI 608).
#[derive(Component)]
pub(super) struct RoverPartMesh(pub(super) usize);

/// A rover Test device (motor/battery/tank/…) mesh by device index (WI 655) — visible while driving.
#[derive(Component)]
pub(super) struct RoverDeviceMesh(pub(super) usize);

/// A rover chassis-fracture debris fragment mesh by fragment index (WI 629).
#[derive(Component)]
pub(super) struct RoverFragmentMesh(pub(super) usize);

/// A rover Test obstacle box mesh by obstacle index (WI 610).
#[derive(Component)]
pub(super) struct RoverObstacleMesh(pub(super) usize);

/// The rover Test wedge-ramp mesh (WI 630 test affordance).
#[derive(Component)]
pub(super) struct RoverRampMesh;
