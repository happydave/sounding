//! The merge ladder (WI 548): settings, base packs and override sets composed
//! into one `Catalog`, with the provenance of every field.

use super::catalog::{Catalog, Entry, FieldProvenance, ProvValue, Provenance, Shadow, SourceRef};
use super::error::ContentError;
use super::fields::{field_names, peek, slot, Slot};
use super::overrides::{Op, OverridePhase, RawOverrideSet, RawSettings, SetValue, Setting, Target};
use super::raw::{RawPack, RawRecord};
use super::resolve::{merge_chain, validate};
use super::CONTENT_FORMAT_VERSION;
use crate::bodygen;
use serde::Deserialize;
use std::collections::{BTreeMap, HashMap, HashSet};

/// Field names that overrides may never target: record identity and
/// inheritance topology are definitions, not tunables.
const STRUCTURAL_FIELDS: [&str; 6] = ["id", "parent", "abstract", "class", "shape", "layer_type"];

/// Order a set of sources topologically by their declared dependencies,
/// smallest-id-first among ready nodes (deterministic Kahn).
fn topo_order(
    deps: &BTreeMap<String, Vec<String>>, // source id -> depends-on ids
) -> Result<Vec<String>, ContentError> {
    for (source, ds) in deps {
        for d in ds {
            if !deps.contains_key(d) {
                return Err(ContentError::UnknownDependency {
                    source: source.clone(),
                    depends_on: d.clone(),
                });
            }
        }
    }
    let mut remaining: BTreeMap<String, HashSet<String>> = deps
        .iter()
        .map(|(id, ds)| (id.clone(), ds.iter().cloned().collect()))
        .collect();
    let mut order = Vec::with_capacity(deps.len());
    while !remaining.is_empty() {
        // Smallest id whose dependencies are all placed.
        let ready = remaining
            .iter()
            .find(|(_, ds)| ds.is_empty())
            .map(|(id, _)| id.clone());
        let Some(id) = ready else {
            // Every remaining node waits on another: a cycle exists. Name the
            // smallest still-blocked source for determinism (it is either a
            // cycle member or depends on one).
            let source = remaining.keys().next().expect("non-empty").clone();
            return Err(ContentError::DependencyCycle { source });
        };
        remaining.remove(&id);
        for ds in remaining.values_mut() {
            ds.remove(&id);
        }
        order.push(id);
    }
    Ok(order)
}

/// Does `id`'s inheritance chain reach `base`? (Existence of all parents has
/// been validated; a visited set guards against cycles, which error later.)
fn chain_reaches(id: &str, base: &str, raws: &BTreeMap<String, RawRecord>) -> bool {
    let mut seen = HashSet::new();
    let mut cur = id;
    while let Some(parent) = raws.get(cur).and_then(|r| r.parent()) {
        if !seen.insert(parent.to_string()) {
            return false; // cycle — reported by inheritance resolution
        }
        if parent == base {
            return true;
        }
        cur = parent;
    }
    false
}

/// Expand an override/scalar target to concrete record ids, deterministically
/// (sorted-id order — `raws` is an ordered map). Shared by the settings bake
/// and the override ladder so selector semantics cannot drift apart.
fn expand_target(
    target: &Target,
    raws: &BTreeMap<String, RawRecord>,
) -> Result<Vec<String>, ContentError> {
    Ok(match target {
        Target::Id(id) => {
            if !raws.contains_key(id) {
                return Err(ContentError::UnknownTarget {
                    target: target.describe(),
                });
            }
            vec![id.clone()]
        }
        Target::Kind(kind) => raws
            .iter()
            .filter(|(_, r)| r.kind() == *kind)
            .map(|(id, _)| id.clone())
            .collect(),
        Target::Base(base) => {
            if !raws.contains_key(base) {
                return Err(ContentError::UnknownTarget {
                    target: target.describe(),
                });
            }
            raws.keys()
                .filter(|id| chain_reaches(id, base, raws))
                .cloned()
                .collect()
        }
    })
}

/// Apply one op to one record's field, updating the provenance ledger.
fn apply_op(
    rec: &mut RawRecord,
    field: &str,
    op: &Op,
    source: &SourceRef,
    defining_pack: &str,
    prov: &mut HashMap<(String, String), FieldProvenance>,
) -> Result<(), ContentError> {
    let record_id = rec.id().to_string();
    if STRUCTURAL_FIELDS.contains(&field) {
        return Err(ContentError::StructuralField {
            record: record_id,
            field: field.to_string(),
        });
    }
    // WI 880: the `suppress` list composes only through the dedicated op —
    // its `field` names the *drawn field to suppress*, and the mark lands in
    // the record's suppress list with its own provenance key. Generic ops
    // aimed at the list itself are rejected below (design I4: the marker is
    // never an ordinary list edit, so it cannot be conflated with `delete`).
    if let Op::Suppress = op {
        let RawRecord::BodyRecipe(b) = rec else {
            return Err(ContentError::UnknownField {
                record: record_id,
                field: field.to_string(),
            });
        };
        if !bodygen::SUPPRESSIBLE_FIELDS.contains(&field) {
            return Err(ContentError::NotSuppressible {
                record: record_id,
                field: field.to_string(),
            });
        }
        let old = b
            .suppress
            .clone()
            .map(ProvValue::List)
            .unwrap_or(ProvValue::Unset);
        let list = b.suppress.get_or_insert_with(Vec::new);
        if !list.iter().any(|e| e == field) {
            list.push(field.to_string());
        }
        // Same ledger discipline as every op, keyed under `suppress` (the
        // list the mark lives in), so the marker's chain is queryable and
        // distinct from any drawn field's value provenance.
        let key = (record_id, "suppress".to_string());
        let prior_source = prov
            .get(&key)
            .map(|p| p.source.clone())
            .unwrap_or(SourceRef::Pack {
                id: defining_pack.to_string(),
            });
        let entry = prov.entry(key).or_insert_with(|| FieldProvenance {
            source: prior_source.clone(),
            shadows: Vec::new(),
        });
        entry.shadows.insert(
            0,
            Shadow {
                value: old,
                source: prior_source,
            },
        );
        entry.source = source.clone();
        return Ok(());
    }
    if field == "suppress" {
        let op_name = match op {
            Op::Set(_) => "set",
            Op::Multiply(_) => "multiply",
            Op::Extend(_) => "extend",
            Op::Delete(_) => "delete",
            Op::InsertAfter { .. } => "insert_after",
            Op::Replace { .. } => "replace",
            Op::Suppress => "suppress",
        };
        return Err(ContentError::TypeMismatch {
            record: record_id,
            field: field.to_string(),
            op: op_name,
        });
    }
    let parentless = rec.parent().is_none();
    let Some(mut s) = slot(rec, field) else {
        return Err(ContentError::UnknownField {
            record: record_id,
            field: field.to_string(),
        });
    };
    let old = s.value();
    let mismatch = |op: &'static str| ContentError::TypeMismatch {
        record: record_id.clone(),
        field: field.to_string(),
        op,
    };
    let unset = || ContentError::UnsetField {
        record: record_id.clone(),
        field: field.to_string(),
    };
    match (&mut s, op) {
        (Slot::Num(v), Op::Set(SetValue::Number(n))) => **v = Some(*n),
        (Slot::Flag(v), Op::Set(SetValue::Bool(b))) => **v = Some(*b),
        (Slot::Text(v), Op::Set(SetValue::Text(t))) => **v = Some(t.clone()),
        (Slot::List(v), Op::Set(SetValue::List(l))) => **v = Some(l.clone()),
        (_, Op::Set(_)) => return Err(mismatch("set")),
        (Slot::Num(v), Op::Multiply(factor)) => match **v {
            Some(cur) => **v = Some(cur * factor),
            None => return Err(unset()),
        },
        (_, Op::Multiply(_)) => return Err(mismatch("multiply")),
        (Slot::List(v), Op::Extend(items)) => match v {
            Some(list) => list.extend(items.iter().cloned()),
            None if parentless => **v = Some(items.clone()),
            None => return Err(unset()),
        },
        (_, Op::Extend(_)) => return Err(mismatch("extend")),
        (Slot::List(v), Op::Delete(item)) => {
            let list = match v {
                Some(list) => list,
                None if parentless => {
                    return Err(ContentError::AbsentElement {
                        record: record_id,
                        field: field.to_string(),
                        element: item.clone(),
                    })
                }
                None => return Err(unset()),
            };
            match list.iter().position(|e| e == item) {
                Some(i) => {
                    list.remove(i);
                }
                None => {
                    return Err(ContentError::AbsentElement {
                        record: record_id,
                        field: field.to_string(),
                        element: item.clone(),
                    })
                }
            }
        }
        (_, Op::Delete(_)) => return Err(mismatch("delete")),
        (Slot::List(v), Op::InsertAfter { anchor, items }) => {
            let list = match v {
                Some(list) => list,
                None if parentless => {
                    return Err(ContentError::AbsentElement {
                        record: record_id,
                        field: field.to_string(),
                        element: anchor.clone(),
                    })
                }
                None => return Err(unset()),
            };
            match list.iter().position(|e| e == anchor) {
                Some(i) => {
                    for (k, item) in items.iter().enumerate() {
                        list.insert(i + 1 + k, item.clone());
                    }
                }
                None => {
                    return Err(ContentError::AbsentElement {
                        record: record_id,
                        field: field.to_string(),
                        element: anchor.clone(),
                    })
                }
            }
        }
        (_, Op::InsertAfter { .. }) => return Err(mismatch("insert_after")),
        (Slot::List(v), Op::Replace { target, items }) => {
            let list = match v {
                Some(list) => list,
                None if parentless => {
                    return Err(ContentError::AbsentElement {
                        record: record_id,
                        field: field.to_string(),
                        element: target.clone(),
                    })
                }
                None => return Err(unset()),
            };
            match list.iter().position(|e| e == target) {
                Some(i) => {
                    list.remove(i);
                    for (k, item) in items.iter().enumerate() {
                        list.insert(i + k, item.clone());
                    }
                }
                None => {
                    return Err(ContentError::AbsentElement {
                        record: record_id,
                        field: field.to_string(),
                        element: target.clone(),
                    })
                }
            }
        }
        (_, Op::Replace { .. }) => return Err(mismatch("replace")),
        // Handled by the early arm above (never reaches the slot machinery).
        (_, Op::Suppress) => unreachable!("suppress is applied before slot dispatch"),
    }
    // Provenance: the displaced value's source is whoever last wrote it (or
    // the defining pack for an authored/unset original).
    let key = (record_id, field.to_string());
    let prior_source = prov
        .get(&key)
        .map(|p| p.source.clone())
        .unwrap_or(SourceRef::Pack {
            id: defining_pack.to_string(),
        });
    let entry = prov.entry(key).or_insert_with(|| FieldProvenance {
        source: prior_source.clone(),
        shadows: Vec::new(),
    });
    entry.shadows.insert(
        0,
        Shadow {
            value: old.unwrap_or(ProvValue::Unset),
            source: prior_source,
        },
    );
    entry.source = source.clone();
    Ok(())
}

/// The full merge pipeline: parse → freeze settings → order sources →
/// collect definitions → bake settings scalars → apply the override ladder
/// (on raw records) → resolve inheritance → validate → build per-field
/// provenance.
pub(super) fn merge_composition(
    pack_texts: &[&str],
    settings_texts: &[&str],
    override_texts: &[&str],
) -> Result<Catalog, ContentError> {
    // Parse + format-check every document. Packs get a **header-first**
    // format probe (WI 889): the typed `RawPack` parse is `deny_unknown_fields`
    // over the record grammar, so a stale-format pack authoring since-retired
    // fields would otherwise die as an incidental unknown-field parse error
    // without ever reaching the version gate — for exactly the document class
    // the version exists to refuse. The lenient probe reads only `format`
    // (the `persist` two-stage-probe pattern), so refusal is by version,
    // loud and named, regardless of what fields the document authors.
    #[derive(Deserialize)]
    struct FormatProbe {
        format: u32,
    }
    let mut packs = Vec::with_capacity(pack_texts.len());
    for text in pack_texts {
        let probe: FormatProbe =
            ron::from_str(text).map_err(|e| ContentError::Parse(e.to_string()))?;
        if probe.format != CONTENT_FORMAT_VERSION {
            return Err(ContentError::Format {
                found: probe.format,
            });
        }
        let p: RawPack = ron::from_str(text).map_err(|e| ContentError::Parse(e.to_string()))?;
        // The typed gate stays authoritative (the probe read the same bytes,
        // so this can only agree — it exists so the typed field is the one
        // the contract hangs on).
        if p.format != CONTENT_FORMAT_VERSION {
            return Err(ContentError::Format { found: p.format });
        }
        packs.push(p);
    }
    let mut settings_docs = Vec::with_capacity(settings_texts.len());
    for text in settings_texts {
        let s: RawSettings = ron::from_str(text).map_err(|e| ContentError::Parse(e.to_string()))?;
        if s.format != CONTENT_FORMAT_VERSION {
            return Err(ContentError::Format { found: s.format });
        }
        settings_docs.push(s);
    }
    let mut sets = Vec::with_capacity(override_texts.len());
    for text in override_texts {
        let s: RawOverrideSet =
            ron::from_str(text).map_err(|e| ContentError::Parse(e.to_string()))?;
        if s.format != CONTENT_FORMAT_VERSION {
            return Err(ContentError::Format { found: s.format });
        }
        sets.push(s);
    }

    // One source-id namespace across settings, packs, and override sets.
    let mut source_ids = HashSet::new();
    for id in settings_docs
        .iter()
        .map(|s| &s.id)
        .chain(packs.iter().map(|p| &p.id))
        .chain(sets.iter().map(|s| &s.id))
    {
        if !source_ids.insert(id.clone()) {
            return Err(ContentError::DuplicateSource { id: id.clone() });
        }
    }

    // Ladder step 1 — settings: resolve and FREEZE scalar values before any
    // data phase (documents in id order; duplicate names are an error — one
    // frozen value per name).
    settings_docs.sort_by(|a, b| a.id.cmp(&b.id));
    let mut settings: BTreeMap<String, Setting> = BTreeMap::new();
    for doc in &settings_docs {
        for scalar in &doc.scalars {
            // WI 550: a factor must be finite and strictly positive — ×0 and
            // negatives are nonsense in a multiply-only grammar (extreme
            // values belong in packs, as deliberate physical truths).
            if !(scalar.factor.is_finite() && scalar.factor > 0.0) {
                return Err(ContentError::InvalidScalarFactor {
                    name: scalar.name.clone(),
                    factor: scalar.factor,
                });
            }
            if settings
                .insert(
                    scalar.name.clone(),
                    Setting {
                        factor: scalar.factor,
                        rationale: scalar.rationale.clone(),
                    },
                )
                .is_some()
            {
                return Err(ContentError::DuplicateScalar {
                    name: scalar.name.clone(),
                });
            }
        }
    }

    // Phase: base packs. Order by declared dependencies, then id.
    let pack_deps: BTreeMap<String, Vec<String>> = packs
        .iter()
        .map(|p| (p.id.clone(), p.depends.clone()))
        .collect();
    let pack_order = topo_order(&pack_deps)?;
    let mut packs_by_id: HashMap<String, RawPack> =
        packs.into_iter().map(|p| (p.id.clone(), p)).collect();

    // Collect record definitions (defined once, anywhere).
    let mut raws: BTreeMap<String, RawRecord> = BTreeMap::new();
    let mut defining: HashMap<String, Provenance> = HashMap::new();
    let mut first_pack: Option<(String, String)> = None;
    let mut pack_identities: Vec<(String, String)> = Vec::with_capacity(pack_order.len());
    for pack_id in &pack_order {
        let pack = packs_by_id.remove(pack_id).expect("ordered from this set");
        if first_pack.is_none() {
            first_pack = Some((pack.id.clone(), pack.version.clone()));
        }
        pack_identities.push((pack.id.clone(), pack.version.clone()));
        for r in pack.records {
            let id = r.id().to_string();
            if raws.insert(id.clone(), r).is_some() {
                return Err(ContentError::DuplicateId { id });
            }
            defining.insert(
                id,
                Provenance {
                    pack_id: pack.id.clone(),
                    pack_version: pack.version.clone(),
                },
            );
        }
    }

    // Parent existence is needed before base-selector expansion.
    for (id, r) in &raws {
        if let Some(parent) = r.parent() {
            if !raws.contains_key(parent) {
                return Err(ContentError::UnknownParent {
                    child: id.clone(),
                    parent: parent.to_string(),
                });
            }
        }
    }

    // Settings BAKE (WI 549): the frozen scalars multiply physical content as
    // the first writes after definitions — before every override phase — on
    // raw records, so a base binding re-flows like any 548 override. The
    // grammar admits only multiplication; the residual seam case (a scalar
    // multiplying a field no content record defines = originating) is
    // rejected here with the scalar's name attached.
    let mut prov: HashMap<(String, String), FieldProvenance> = HashMap::new();
    for doc in &settings_docs {
        for scalar in &doc.scalars {
            let source = SourceRef::Setting {
                source: doc.id.clone(),
                scalar: scalar.name.clone(),
            };
            let op = Op::Multiply(scalar.factor);
            for id in expand_target(&scalar.target, &raws)? {
                let defining_pack = defining[&id].pack_id.clone();
                let rec = raws.get_mut(&id).expect("expanded from this map");
                apply_op(rec, &scalar.field, &op, &source, &defining_pack, &mut prov).map_err(
                    |e| match e {
                        ContentError::UnsetField { record, field } => ContentError::SeamViolation {
                            scalar: scalar.name.clone(),
                            record,
                            field,
                        },
                        other => other,
                    },
                )?;
            }
        }
    }

    // Phases: patches → scenario → local. Within a phase: topo by declared
    // same-phase depends, then id.
    let mut set_order: Vec<usize> = Vec::with_capacity(sets.len());
    for phase in [
        OverridePhase::Patch,
        OverridePhase::Scenario,
        OverridePhase::Local,
    ] {
        let phase_deps: BTreeMap<String, Vec<String>> = sets
            .iter()
            .filter(|s| s.phase == phase)
            .map(|s| (s.id.clone(), s.depends.clone()))
            .collect();
        for id in topo_order(&phase_deps)? {
            let idx = sets
                .iter()
                .position(|s| s.id == id)
                .expect("ordered from this set");
            set_order.push(idx);
        }
    }
    // Every set has one of the three phases, so every set was ordered.
    debug_assert_eq!(set_order.len(), sets.len());

    // Apply the override ladder on raw (pre-inheritance) records.
    for &idx in &set_order {
        let set = &sets[idx];
        let source = SourceRef::Override {
            source: set.id.clone(),
            phase: set.phase,
        };
        for ov in &set.overrides {
            for id in expand_target(&ov.target, &raws)? {
                let defining_pack = defining[&id].pack_id.clone();
                let rec = raws.get_mut(&id).expect("expanded from this map");
                apply_op(rec, &ov.field, &ov.op, &source, &defining_pack, &mut prov)?;
            }
        }
    }

    // Resolve inheritance (after the ladder — base writes re-flow), validate.
    let mut merged: HashMap<String, RawRecord> = HashMap::new();
    for id in raws.keys() {
        let mut visiting = HashSet::new();
        merge_chain(id, &raws, &mut merged, &mut visiting)?;
    }

    let mut records = BTreeMap::new();
    for id in raws.keys() {
        let m = &merged[id];
        if m.is_abstract() {
            continue; // bases are inheritance targets, not content
        }
        let record = validate(m, &merged)?;
        // Per-field provenance: each present field traces to the chain member
        // whose (post-ladder) raw value supplied it.
        let mut field_provenance = BTreeMap::new();
        for &field in field_names(m.kind()) {
            let mut cur = id.as_str();
            loop {
                let raw = &raws[cur];
                match peek(raw, field) {
                    Some(Some(_)) => {
                        let fp = prov
                            .get(&(cur.to_string(), field.to_string()))
                            .cloned()
                            .unwrap_or_else(|| FieldProvenance {
                                source: SourceRef::Pack {
                                    id: defining[cur].pack_id.clone(),
                                },
                                shadows: Vec::new(),
                            });
                        field_provenance.insert(field.to_string(), fp);
                        break;
                    }
                    _ => match raw.parent() {
                        Some(p) => cur = p,
                        None => break, // unset everywhere (optional field)
                    },
                }
            }
        }
        records.insert(
            id.clone(),
            Entry {
                record,
                provenance: defining[id].clone(),
                field_provenance,
            },
        );
    }

    let (pack_id, pack_version) = first_pack.unwrap_or_default();
    // Ladder numbering: settings, then packs, then override sets.
    let mut sources: Vec<String> = settings_docs.iter().map(|s| s.id.clone()).collect();
    sources.extend(pack_order);
    sources.extend(set_order.iter().map(|&i| sets[i].id.clone()));
    Ok(Catalog {
        pack_id,
        pack_version,
        packs: pack_identities,
        sources,
        settings,
        records,
    })
}
