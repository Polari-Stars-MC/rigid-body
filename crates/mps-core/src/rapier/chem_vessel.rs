//! Pre-buried chemistry vessel templates.
//!
//! The catalogue stores nominal dimensions and a lathe-style outer profile for
//! common laboratory glassware. `vessel_compound_shape` turns a profile into a
//! hollow compound collider: one bottom disc plus one ring of wall boxes per
//! profile segment. It is a geometry template, not a fluid solver; a future
//! chemistry layer can attach this shape to a rigid body and use the nominal
//! capacity for fill logic.
//!
//! Dimensions are metres and capacities are millilitres. Profiles run from the
//! bottom (height 0) to the rim, with outer radii; the wall thickness is
//! constant per template. The approximations are deliberately simple, so a
//! template is a starting point for a lab scene rather than a certified
//! volumetric standard.

use rapier3d::math::{Pose, Rotation, Vector};
use rapier3d::prelude::SharedShape;
use std::f64::consts::{PI, TAU};

/// The laboratory vessel family.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VesselKind {
    Beaker,
    ErlenmeyerFlask,
    RoundBottomFlask,
    VolumetricFlask,
    TestTube,
    GraduatedCylinder,
    PetriDish,
    WatchGlass,
    EvaporatingDish,
    Funnel,
    Burette,
}

/// The material a template is nominally made from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VesselMaterial {
    BorosilicateGlass,
    SodaLimeGlass,
    Porcelain,
    Polypropylene,
    Ptfe,
}

/// One station of the outer profile.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VesselProfilePoint {
    pub height_m: f64,
    pub outer_radius_m: f64,
}

/// Nominal dimensions and profile of one vessel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VesselTemplate {
    pub id: &'static str,
    pub name: &'static str,
    pub kind: VesselKind,
    pub material: VesselMaterial,
    pub nominal_capacity_ml: f64,
    pub height_m: f64,
    pub wall_thickness_m: f64,
    pub base_thickness_m: f64,
    pub open_top: bool,
    pub profile: &'static [VesselProfilePoint],
}

const fn point(height_m: f64, outer_radius_m: f64) -> VesselProfilePoint {
    VesselProfilePoint {
        height_m,
        outer_radius_m,
    }
}

/// Curated vessel templates, from small beakers to a burette.
pub const COMMON_VESSELS: &[VesselTemplate] = &[
    VesselTemplate {
        id: "beaker_250",
        name: "250 mL beaker",
        kind: VesselKind::Beaker,
        material: VesselMaterial::BorosilicateGlass,
        nominal_capacity_ml: 250.0,
        height_m: 0.095,
        wall_thickness_m: 0.0015,
        base_thickness_m: 0.003,
        open_top: true,
        profile: &[point(0.0, 0.033), point(0.095, 0.033)],
    },
    VesselTemplate {
        id: "beaker_1000",
        name: "1000 mL beaker",
        kind: VesselKind::Beaker,
        material: VesselMaterial::BorosilicateGlass,
        nominal_capacity_ml: 1000.0,
        height_m: 0.145,
        wall_thickness_m: 0.002,
        base_thickness_m: 0.004,
        open_top: true,
        profile: &[point(0.0, 0.055), point(0.145, 0.055)],
    },
    VesselTemplate {
        id: "erlenmeyer_250",
        name: "250 mL Erlenmeyer flask",
        kind: VesselKind::ErlenmeyerFlask,
        material: VesselMaterial::BorosilicateGlass,
        nominal_capacity_ml: 250.0,
        height_m: 0.145,
        wall_thickness_m: 0.0015,
        base_thickness_m: 0.003,
        open_top: true,
        profile: &[
            point(0.0, 0.043),
            point(0.025, 0.043),
            point(0.105, 0.022),
            point(0.118, 0.017),
            point(0.145, 0.017),
        ],
    },
    VesselTemplate {
        id: "round_bottom_250",
        name: "250 mL round-bottom flask",
        kind: VesselKind::RoundBottomFlask,
        material: VesselMaterial::BorosilicateGlass,
        nominal_capacity_ml: 250.0,
        height_m: 0.16,
        wall_thickness_m: 0.0015,
        base_thickness_m: 0.002,
        open_top: true,
        profile: &[
            point(0.0, 0.018),
            point(0.01, 0.035),
            point(0.025, 0.044),
            point(0.045, 0.046),
            point(0.065, 0.043),
            point(0.085, 0.035),
            point(0.105, 0.025),
            point(0.12, 0.017),
            point(0.135, 0.014),
            point(0.16, 0.014),
        ],
    },
    VesselTemplate {
        id: "volumetric_250",
        name: "250 mL volumetric flask",
        kind: VesselKind::VolumetricFlask,
        material: VesselMaterial::BorosilicateGlass,
        nominal_capacity_ml: 250.0,
        height_m: 0.22,
        wall_thickness_m: 0.0015,
        base_thickness_m: 0.003,
        open_top: true,
        profile: &[
            point(0.0, 0.015),
            point(0.02, 0.032),
            point(0.045, 0.039),
            point(0.07, 0.039),
            point(0.095, 0.032),
            point(0.115, 0.018),
            point(0.13, 0.012),
            point(0.22, 0.012),
        ],
    },
    VesselTemplate {
        id: "test_tube_15",
        name: "15 mL test tube",
        kind: VesselKind::TestTube,
        material: VesselMaterial::BorosilicateGlass,
        nominal_capacity_ml: 15.0,
        height_m: 0.12,
        wall_thickness_m: 0.001,
        base_thickness_m: 0.0015,
        open_top: true,
        profile: &[
            point(0.0, 0.004),
            point(0.003, 0.008),
            point(0.008, 0.011),
            point(0.015, 0.012),
            point(0.12, 0.012),
        ],
    },
    VesselTemplate {
        id: "graduated_cylinder_100",
        name: "100 mL graduated cylinder",
        kind: VesselKind::GraduatedCylinder,
        material: VesselMaterial::BorosilicateGlass,
        nominal_capacity_ml: 100.0,
        height_m: 0.25,
        wall_thickness_m: 0.0012,
        base_thickness_m: 0.003,
        open_top: true,
        profile: &[
            point(0.0, 0.03),
            point(0.012, 0.03),
            point(0.02, 0.016),
            point(0.25, 0.016),
        ],
    },
    VesselTemplate {
        id: "petri_dish_90",
        name: "90 mm petri dish",
        kind: VesselKind::PetriDish,
        material: VesselMaterial::BorosilicateGlass,
        nominal_capacity_ml: 25.0,
        height_m: 0.015,
        wall_thickness_m: 0.0015,
        base_thickness_m: 0.002,
        open_top: true,
        profile: &[point(0.0, 0.045), point(0.015, 0.045)],
    },
    VesselTemplate {
        id: "watch_glass_100",
        name: "100 mm watch glass",
        kind: VesselKind::WatchGlass,
        material: VesselMaterial::BorosilicateGlass,
        nominal_capacity_ml: 20.0,
        height_m: 0.008,
        wall_thickness_m: 0.0015,
        base_thickness_m: 0.002,
        open_top: true,
        profile: &[point(0.0, 0.015), point(0.003, 0.035), point(0.008, 0.05)],
    },
    VesselTemplate {
        id: "evaporating_dish_100",
        name: "100 mL evaporating dish",
        kind: VesselKind::EvaporatingDish,
        material: VesselMaterial::Porcelain,
        nominal_capacity_ml: 100.0,
        height_m: 0.05,
        wall_thickness_m: 0.003,
        base_thickness_m: 0.004,
        open_top: true,
        profile: &[point(0.0, 0.02), point(0.02, 0.045), point(0.05, 0.06)],
    },
    VesselTemplate {
        id: "funnel_100",
        name: "100 mm funnel",
        kind: VesselKind::Funnel,
        material: VesselMaterial::BorosilicateGlass,
        nominal_capacity_ml: 100.0,
        height_m: 0.12,
        wall_thickness_m: 0.0012,
        base_thickness_m: 0.002,
        open_top: true,
        profile: &[
            point(0.0, 0.008),
            point(0.08, 0.008),
            point(0.09, 0.045),
            point(0.105, 0.05),
            point(0.12, 0.05),
        ],
    },
    VesselTemplate {
        id: "burette_50",
        name: "50 mL burette",
        kind: VesselKind::Burette,
        material: VesselMaterial::BorosilicateGlass,
        nominal_capacity_ml: 50.0,
        height_m: 0.5,
        wall_thickness_m: 0.001,
        base_thickness_m: 0.0015,
        open_top: true,
        profile: &[point(0.0, 0.007), point(0.5, 0.007)],
    },
];

/// Number of vessel templates.
pub fn vessel_count() -> usize {
    COMMON_VESSELS.len()
}

/// Look up a vessel by its stable identifier.
pub fn vessel_by_id(id: &str) -> Option<&'static VesselTemplate> {
    COMMON_VESSELS.iter().find(|vessel| vessel.id == id)
}

/// Vessels of one family.
pub fn vessels_by_kind(kind: VesselKind) -> Vec<&'static VesselTemplate> {
    COMMON_VESSELS
        .iter()
        .filter(|vessel| vessel.kind == kind)
        .collect()
}

/// Nominal capacity in cubic metres (`1 mL = 1e-6 m^3`).
pub fn vessel_capacity_m3(template: &VesselTemplate) -> Option<f64> {
    if !template.nominal_capacity_ml.is_finite() || template.nominal_capacity_ml < 0.0 {
        return None;
    }
    let value = template.nominal_capacity_ml * 1.0e-6;
    value.is_finite().then_some(value)
}

/// Builds a hollow compound collider for a vessel template.
///
/// `segments` is the number of wall boxes per profile ring and must be in
/// `4..=128`. The bottom is a solid cylinder; each profile segment contributes
/// `segments` wall boxes. The top remains open unless a future caller adds a
/// lid. The approximation is intentionally coarse but stable for lab scenes.
pub fn vessel_compound_shape(template: &VesselTemplate, segments: u32) -> Option<SharedShape> {
    if !(4..=128).contains(&segments)
        || template.profile.len() < 2
        || !template.height_m.is_finite()
        || template.height_m <= 0.0
        || !template.wall_thickness_m.is_finite()
        || template.wall_thickness_m <= 0.0
        || !template.base_thickness_m.is_finite()
        || template.base_thickness_m <= 0.0
        || !template.open_top
    {
        return None;
    }
    let first = template.profile[0];
    if first.height_m != 0.0
        || !first.outer_radius_m.is_finite()
        || first.outer_radius_m <= template.wall_thickness_m
    {
        return None;
    }
    if template
        .profile
        .iter()
        .any(|point| !point.height_m.is_finite() || !point.outer_radius_m.is_finite())
    {
        return None;
    }
    let mut parts = Vec::new();
    let bottom_half_height = 0.5 * template.base_thickness_m;
    parts.push((
        Pose::from_parts(
            Vector::new(0.0, bottom_half_height, 0.0),
            Rotation::IDENTITY,
        ),
        SharedShape::cylinder(bottom_half_height, first.outer_radius_m),
    ));

    let axis = Vector::new(0.0, 1.0, 0.0);
    for pair in template.profile.windows(2) {
        let lower = pair[0];
        let upper = pair[1];
        if upper.height_m <= lower.height_m
            || upper.outer_radius_m <= template.wall_thickness_m
            || lower.outer_radius_m <= template.wall_thickness_m
        {
            return None;
        }
        let ring_height = upper.height_m - lower.height_m;
        let mid_height = 0.5 * (lower.height_m + upper.height_m);
        let mid_radius = 0.5 * (lower.outer_radius_m + upper.outer_radius_m);
        let tangent_half = mid_radius * (PI / segments as f64).tan();
        for index in 0..segments {
            let angle = TAU * index as f64 / segments as f64;
            let center = Vector::new(
                mid_radius * angle.cos(),
                mid_height,
                mid_radius * angle.sin(),
            );
            let rotation = Rotation::from_axis_angle(axis, angle);
            parts.push((
                Pose::from_parts(center, rotation),
                SharedShape::cuboid(
                    0.5 * template.wall_thickness_m,
                    0.5 * ring_height,
                    tangent_half,
                ),
            ));
        }
    }
    Some(SharedShape::compound(parts))
}
