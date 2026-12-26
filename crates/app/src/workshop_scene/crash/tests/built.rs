//! A truck put together with the mouse, saved and opened again, against the shipped one: the same parts under
//! other ids and in another order.

use std::collections::BTreeMap;

use sounding_sim::vehicle::VehiclePart;

use super::seen::{scene, state};
use super::*;
use crate::vehicle_render::{Piece as Drawn, VehicleRoot};
use crate::workshop_scene::vehicle::tests::{hold, rover};
use crate::workshop_scene::vehicle_build::tests::{built_truck, path_of};

/// The craft with its ids given out in reverse, listed in the order of the new ones.
fn renumbered(mut craft: VoxelCraft) -> VoxelCraft {
    let last = craft.vehicle_parts.iter().map(|p| p.id).max().unwrap();
    for p in &mut craft.vehicle_parts {
        p.id = last + 1 - p.id;
        if let Some(m) = &mut p.mounting {
            m.on = last + 1 - m.on;
        }
    }
    craft.vehicle_parts.reverse();
    craft
}

fn at<'a>(craft: &'a VoxelCraft, path: &str) -> &'a VehiclePart {
    let mut parts = craft.vehicle_parts.iter();
    let found = parts.find(|p| path_of(craft, p.id) == path);
    found.unwrap_or_else(|| panic!("nothing at {path}"))
}

fn trucks() -> [(&'static str, VoxelCraft); 3] {
    let shipped = shipped_truck();
    let trucks = [
        ("shipped", shipped.clone()),
        ("built", built_truck()),
        ("renumbered", renumbered(shipped.clone())),
    ];
    for (which, craft) in &trucks[1..] {
        for id in [REAR_BUMPER, CAB, FRONT_LEFT] {
            assert_ne!(at(craft, &path_of(&shipped, id)).id, id, "{which}");
        }
    }
    trucks
}

struct Crash {
    what: &'static str,
    speed: f64,
    drop: f64,
    obstacles: fn(&RoverState) -> Vec<Obstacle>,
    /// Parts that come off in it.
    takes: &'static [&'static str],
}

fn crashes() -> [Crash; 8] {
    let crash = |what, speed, takes| Crash {
        what,
        speed,
        drop: 0.0,
        obstacles: |_| Vec::new(),
        takes,
    };
    [
        Crash {
            obstacles: |rs| vec![wall(rs, GAP)],
            ..crash("the wall, gently", 7.0, &[])
        },
        Crash {
            obstacles: |rs| vec![wall(rs, GAP)],
            ..crash(
                "the wall",
                18.0,
                &["/bumper_front", "/cab", "/bed", "/side_tank"],
            )
        },
        Crash {
            obstacles: |rs| vec![rock(rs, GAP)],
            ..crash("a rock on the left", 9.0, &["/front_axle/hub_left"])
        },
        Crash {
            obstacles: |rs| vec![rock(rs, GAP)],
            ..crash("a rock on the left, faster", 14.0, &["/front_axle"])
        },
        Crash {
            obstacles: |rs| {
                let mut rock = rock(rs, GAP);
                rock.body.position.x *= -1.0;
                vec![rock]
            },
            ..crash("a rock on the right", 9.0, &["/front_axle/hub_right"])
        },
        Crash {
            obstacles: |rs| {
                let mut half = wall(rs, GAP);
                half.body.position.x += 2.3;
                vec![half]
            },
            ..crash("half a wall", 16.0, &["/bumper_front"])
        },
        Crash {
            obstacles: |rs| {
                let z = driven(rs).asm.rover.body.position.z - 4.0;
                let wall = DVec3::new(2.0, 1.5, 0.25);
                vec![Obstacle::new(DVec3::new(0.0, 1.5, z), wall)]
            },
            ..crash("backwards into a wall", -9.0, &["/bumper_rear"])
        },
        Crash {
            drop: 4.0,
            ..crash(
                "a drop",
                0.0,
                &["/front_axle/hub_right", "/rear_axle/hub_left"],
            )
        },
    ]
}

impl Crash {
    /// The craft in its last moment before it.
    fn start(&self, craft: &VoxelCraft) -> RoverState {
        let mut rs = on_the_pad(craft.clone());
        (rs.obstacles, rs.in_hit) = (Vec::new(), Vec::new());
        run(&mut rs, 1.0);
        rs.obstacles = (self.obstacles)(&rs);
        rs.in_hit = vec![false; rs.obstacles.len()];
        driven_mut(&mut rs).asm.rover.body.position.y += self.drop;
        go(&mut rs, self.speed);
        rs
    }
}

/// The paths of a piece's parts, in order.
fn on(piece: &VoxelCraft, craft: &VoxelCraft) -> Vec<String> {
    let parts = piece.vehicle_parts.iter();
    let mut on: Vec<_> = parts.map(|p| path_of(craft, p.id)).collect();
    on.sort();
    on
}

/// What came off in a substep: which, the parts of the piece, and its velocity at the end of it.
type CameOff = (usize, Vec<String>, DVec3);

#[test]
fn a_built_truck_breaks_as_the_shipped_one() {
    let trucks = trucks();
    for c in crashes() {
        let [shipped, others @ ..] = trucks.each_ref().map(|(which, craft)| {
            let mut rs = c.start(craft);
            let (mut off, mut said): (Vec<CameOff>, Vec<String>) = (Vec::new(), Vec::new());
            for substep in 0..(1.5 / SUBSTEP_DT) as usize {
                let had = rs.debris.pieces.len();
                step(&mut rs);
                if said.last() != Some(&line(&rs)) {
                    said.push(line(&rs));
                }
                let new = rs.debris.pieces[had..].iter();
                off.extend(new.map(|p| (substep, on(&p.craft, craft), p.body.velocity)));
            }
            off.sort_by(|a, b| (a.0, &a.1).cmp(&(b.0, &b.1)));
            let rest = rs.driven.as_ref().map(|d| d.asm.rover.body.position);
            (which, off, said, rest)
        });
        let (_, off, said, rest) = shipped;
        println!("{}: {} pieces, {said:?}", c.what, off.len());
        assert_eq!(off.is_empty(), c.takes.is_empty(), "{}", c.what);
        for path in c.takes {
            assert!(
                off.iter().any(|(_, on, _)| on.contains(&path.to_string())),
                "{path}"
            );
        }
        for (which, its_off, its_said, its_rest) in others {
            let what = format!("{}, {which}", c.what);
            assert_eq!(its_off.len(), off.len(), "{what}");
            for ((substep, on, velocity), (then, had_on, was)) in its_off.iter().zip(&off) {
                assert_eq!((substep, on), (then, had_on), "{what}");
                assert!(
                    velocity.distance(*was) < 0.01,
                    "{what}: {on:?}, {velocity} {was}"
                );
            }
            assert_eq!(its_said, said, "{what}");
            assert_eq!(its_rest.is_some(), rest.is_some(), "{what}");
            let apart = its_rest.zip(rest).map_or(0.0, |(a, b)| a.distance(b));
            assert!(apart < 1.0e-3, "{what}: {apart} m");
        }
    }
}

/// The paths of the wheels a truck goes on with, and of those that are pulled.
fn wheels_of(rs: &RoverState, craft: &VoxelCraft) -> [Vec<String>; 2] {
    let asm = &driven(rs).asm;
    let wheels = asm.wheel_parts.iter().zip(&asm.rover.wheels);
    let mut wheels: Vec<_> = wheels
        .map(|(p, w)| (path_of(craft, p.unwrap()), w.drive_torque > 0.0))
        .collect();
    wheels.sort();
    let pulled = wheels.iter().filter(|(_, pulled)| *pulled);
    let pulled = pulled.map(|(p, _)| p.clone()).collect();
    [wheels.into_iter().map(|(p, _)| p).collect(), pulled]
}

/// What the parts of the shipped truck that are not on a loose piece give, and what the truck goes on with.
fn assert_goes_on_as_its_parts_say(
    what: &str,
    craft: &VoxelCraft,
    crash: &Crash,
) -> Option<Vec<String>> {
    let shipped = shipped_truck();
    let mut rs = crash.start(craft);
    rs.throttle = 1.0;
    step(&mut rs);
    assert_eq!(wheels_of(&rs, craft)[1].len(), 4, "{what}");
    for _ in 0..(1.5 / SUBSTEP_DT) as usize {
        step(&mut rs);
        let Some(d) = &rs.driven else { break };
        let has = |path| on(&d.craft, craft).iter().any(|p| p == path);
        if !(has("/powertrain") && has("/side_tank")) {
            assert_eq!(wheels_of(&rs, craft)[1], [""; 0], "{what}");
        }
    }

    let mut left = on(&shipped, &shipped);
    for piece in &rs.debris.pieces {
        for path in on(&piece.craft, craft) {
            let found = left.iter().position(|p| *p == path);
            left.remove(found.unwrap_or_else(|| panic!("{what}: {path} twice")));
        }
    }
    let has = |path: &str| left.iter().any(|p| p == path);
    assert!(
        !crash.takes.iter().any(|path| has(path)),
        "{what}: {left:?}"
    );
    let Some(d) = &rs.driven else {
        assert_eq!(left, [""; 0], "{what}");
        return None;
    };
    assert_eq!(on(&d.craft, craft), left, "{what}");
    let mass: f64 = left.iter().map(|p| at(&shipped, p).mass).sum();
    let hung: f64 = d.asm.rover.wheels.iter().map(|w| w.unsprung_mass).sum();
    let its = d.asm.rover.body.mass + hung;
    assert!((its - mass).abs() < 1.0e-6, "{what}: {its} kg of {mass}");

    let on_axles = |axles: &[&str]| -> Vec<String> {
        let of = |axle: &&str| ["hub_left", "hub_right"].map(|hub| format!("{axle}/{hub}"));
        let hubs = axles.iter().flat_map(of);
        hubs.filter(|hub| has(hub)).collect()
    };
    let [wheels, pulled] = wheels_of(&rs, craft);
    assert_eq!(wheels, on_axles(&["/front_axle", "/rear_axle"]), "{what}");
    let steered = d.asm.steer.iter().map(|&i| d.asm.wheel_parts[i].unwrap());
    let mut steered: Vec<_> = steered.map(|id| path_of(craft, id)).collect();
    steered.sort();
    assert_eq!(steered, on_axles(&["/front_axle"]), "{what}");
    let mut with_shaft = vec!["/front_axle", "/rear_axle"];
    with_shaft.retain(|axle| has(&format!("{axle}/pinion")));
    let powered = has("/powertrain") && has("/side_tank");
    let due = if powered {
        on_axles(&with_shaft)
    } else {
        Vec::new()
    };
    println!("{what}: {} parts left, {due:?} pulled", left.len());
    assert_eq!(pulled, due, "{what}");
    Some(pulled)
}

const THREE_WHEELS: [&str; 3] = [
    "/front_axle/hub_right",
    "/rear_axle/hub_left",
    "/rear_axle/hub_right",
];

#[test]
fn what_is_left_of_a_built_truck_is_what_its_parts_say() {
    for (which, craft) in &trucks()[1..] {
        let pulled = crashes().map(|c| {
            let what = format!("{}, {which}", c.what);
            assert_goes_on_as_its_parts_say(&what, craft, &c)
        });
        let [gently, wall, rock, .., drop] = &pulled;
        assert_eq!(gently.as_ref().map(Vec::len), Some(4));
        assert_eq!(wall.as_deref(), Some(&[][..]));
        assert_eq!(rock.as_ref().unwrap(), &THREE_WHEELS);
        assert_eq!(drop, &None);
        assert_eq!(pulled.iter().flatten().count(), 7);
    }
}

#[test]
fn a_built_truck_drives_on_without_the_wheel_a_rock_took() {
    let craft = built_truck();
    let crashes = crashes();
    let rock = &crashes[2];
    assert_eq!(rock.takes, ["/front_axle/hub_left"]);
    // How far it goes and turns in 2 s from a straight start.
    let goes_on = |rs: &mut RoverState| {
        (rs.obstacles, rs.in_hit) = (Vec::new(), Vec::new());
        let body = &mut driven_mut(rs).asm.rover.body;
        body.orientation = DQuat::IDENTITY;
        (body.velocity, body.angular_momentum) = (DVec3::Z * 4.0, DVec3::ZERO);
        let from = body.position;
        rs.throttle = 1.0;
        run(rs, 2.0);
        let body = &driven(rs).asm.rover.body;
        let turned = (body.orientation * DVec3::Z).x;
        println!("{:.2} m on, {turned:.3}", from.distance(body.position));
        (from.distance(body.position), turned)
    };
    let whole = goes_on(&mut on_the_pad(craft.clone()));
    assert!(whole.1.abs() < 0.01, "{whole:?}");

    let mut rs = rock.start(&craft);
    run(&mut rs, 0.1);
    assert_eq!(rs.debris.pieces.len(), 1);
    let (far, turned) = goes_on(&mut rs);
    let [wheels, pulled] = wheels_of(&rs, &craft);
    assert_eq!(
        (&wheels[..], &pulled[..]),
        (&THREE_WHEELS.map(String::from)[..], &wheels[..])
    );
    // Its left is at +X.
    assert!(far > 2.0 && turned > 0.05, "{far} {turned}");
}

/// Where a truck is and how it goes, what it has, and each thing drawn of it.
#[derive(Clone)]
struct Seen {
    /// Its place, its speed, and the way its left and its front point.
    body: [DVec3; 4],
    fuel: f64,
    /// Each wheel's spin, steer and radius.
    wheels: BTreeMap<String, [f64; 3]>,
    /// By the path of the part and the model, in the craft's frame.
    drawn: BTreeMap<String, Transform>,
    root: Transform,
}

fn seen(app: &mut App) -> Seen {
    let rs = rover(app);
    let d = driven(rs);
    let b = &d.asm.rover.body;
    let craft = rs.lattice.clone();
    let wheels = d.asm.wheel_parts.iter().zip(&d.asm.rover.wheels);
    let of_wheel = |(id, w): (&Option<u32>, &sounding_sim::rover::Wheel)| {
        (path_of(&craft, id.unwrap()), [w.spin, w.steer, w.radius])
    };
    let mut seen = Seen {
        body: [
            b.position,
            b.velocity,
            b.orientation * DVec3::X,
            b.orientation * DVec3::Z,
        ],
        fuel: d.asm.powertrain.reservoir.amount,
        wheels: wheels.map(of_wheel).collect(),
        drawn: BTreeMap::new(),
        root: Transform::IDENTITY,
    };
    let world = app.world_mut();
    let mut roots = world.query_filtered::<&Transform, With<VehicleRoot>>();
    seen.root = *roots.single(world).unwrap();
    let mut pieces = world.query::<(&Drawn, &Transform)>();
    for (piece, tf) in pieces.iter(world) {
        let name = format!("{} {:?}", path_of(&craft, piece.part), piece.shape);
        let twice = seen.drawn.insert(name.clone(), *tf);
        assert!(twice.is_none(), "{name}");
    }
    seen
}

/// How far two things drawn are apart: in place and size (m), and in turn (the length of the difference of
/// their axes).
fn apart(a: &Transform, b: &Transform) -> (f32, f32) {
    let place = a.translation.distance(b.translation) + a.scale.distance(b.scale);
    let axes = |t: &Transform| [t.rotation * Vec3::X, t.rotation * Vec3::Y];
    let ([ax, ay], [bx, by]) = (axes(a), axes(b));
    (place, ax.distance(bx) + ay.distance(by))
}

#[test]
fn a_built_truck_drives_and_is_drawn_as_the_shipped_one() {
    let shipped = shipped_truck();
    let mut runs: Vec<Vec<Seen>> = Vec::new();
    for (_, craft) in trucks() {
        let id = |id| at(&craft, &path_of(&shipped, id)).id;
        let (rear_right, front_left) = (id(REAR_RIGHT), id(FRONT_LEFT));
        let mut app = scene(craft);
        let rs = &mut *state(&mut app);
        (rs.obstacles, rs.in_hit) = (Vec::new(), Vec::new());
        let mut run = vec![seen(&mut app)];
        // From here over swells, onto which it falls.
        let rs = &mut *state(&mut app);
        rs.ground = TestGround::Flat(Terrain::default());
        driven_mut(rs).asm.rover.body.position.y += 1.5;
        hold(&mut app, KeyCode::KeyW);
        hold(&mut app, KeyCode::KeyA);
        (0..120).for_each(|_| app.update());
        run.push(seen(&mut app));
        {
            let rs = &mut *state(&mut app);
            let d = driven_mut(rs);
            let wheel = d
                .asm
                .wheel_parts
                .iter()
                .position(|p| *p == Some(rear_right));
            blow(&mut d.asm.rover, wheel.unwrap());
        }
        (0..60).for_each(|_| app.update());
        run.push(seen(&mut app));
        take_off(&mut state(&mut app), &[front_left]);
        (0..60).for_each(|_| app.update());
        run.push(seen(&mut app));
        runs.push(run);
    }
    let [rest, used, blown, lost] = &runs[0][..] else {
        panic!()
    };

    // The shipped truck has done something in each of them.
    println!(
        "{:.3?}, {:.4} of {:.4} left",
        used.body, used.fuel, rest.fuel
    );
    assert!(used.body[0].distance(rest.body[0]) > 1.0);
    assert!(used.body[3].distance(rest.body[3]) > 0.05);
    assert!(used.fuel < rest.fuel);
    assert!(used.wheels["/front_axle/hub_left"][1] > 0.05);
    for path in [
        "/front_axle",
        "/rear_axle",
        "/front_axle/hub_right",
        "/rear_axle/hub_left",
        "/rear_axle/spring_left",
        "/rear_axle/shock_left",
        "/rear_axle/pinion",
    ] {
        let its = |name: &str| name.starts_with(&format!("{path} "));
        let mut its = used.drawn.iter().filter(|(name, _)| its(name));
        let moved = |(name, tf): (&String, &Transform)| {
            let (place, turn) = apart(tf, &rest.drawn[name]);
            place > 1.0e-3 || turn > 0.01
        };
        assert!(its.any(moved), "{path} is drawn as at rest");
    }
    let blew = "/rear_axle/hub_right";
    assert!(blown.wheels[blew][2] < used.wheels[blew][2] - 0.01);
    let size = |s: &Seen| {
        let mut its = s
            .drawn
            .iter()
            .filter(|(n, _)| n.starts_with(&format!("{blew} ")));
        its.next().unwrap().1.scale.min_element()
    };
    assert!(size(blown) < size(used) - 0.01);
    assert_eq!((blown.wheels.len(), lost.wheels.len()), (4, 3));

    // The furthest the trucks are apart: what they do, and what is drawn.
    let mut worst = [0.0_f64; 2];
    for (which, run) in [("built", &runs[1]), ("renumbered", &runs[2])] {
        for (stage, (its, was)) in run.iter().zip(&runs[0]).enumerate() {
            let what = format!("{which}, stage {stage}");
            for (a, b) in its.body.iter().zip(&was.body) {
                assert!(a.distance(*b) < 1.0e-6, "{what}: {a} {b}");
                worst[0] = worst[0].max(a.distance(*b));
            }
            assert!((its.fuel - was.fuel).abs() < 1.0e-6, "{what}");
            assert!(its.wheels.keys().eq(was.wheels.keys()), "{what}");
            for (path, now) in &its.wheels {
                for (a, b) in now.iter().zip(was.wheels[path]) {
                    assert!((a - b).abs() < 1.0e-6, "{what}: {path} {a} {b}");
                    worst[0] = worst[0].max((a - b).abs());
                }
            }
            assert!(its.drawn.keys().eq(was.drawn.keys()), "{what}");
            let drawn = its
                .drawn
                .iter()
                .map(|(name, tf)| (name, tf, &was.drawn[name]));
            let root = "the whole".to_string();
            for (name, a, b) in drawn.chain([(&root, &its.root, &was.root)]) {
                let (place, turn) = apart(a, b);
                assert!(
                    place < 1.0e-4 && turn < 1.0e-4,
                    "{what}: {name} {place} {turn}"
                );
                worst[1] = worst[1].max(place.max(turn).into());
            }
        }
    }
    println!("at most {:.1e}, drawn {:.1e}", worst[0], worst[1]);
}
