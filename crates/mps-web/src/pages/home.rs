use dioxus::prelude::*;
use dioxus_fullstack::FullstackContext;
use dioxus_i18n::{prelude::*, t};
use unic_langid::LanguageIdentifier;
use unic_langid::langid;

/// Detect the requested UI language for SSR rendering.
///
/// Preference order:
/// 1. explicit `?lang=` query — the language menu links to it, so a choice
///    always wins even when cookie writes are blocked.
/// 2. `lang` cookie — set by the client script, which strips the query afterwards.
///
/// Falls back to `zh-CN`.
fn detect_lang() -> LanguageIdentifier {
    if let Some(ctx) = FullstackContext::current() {
        let parts = ctx.parts_mut();
        // 1) explicit URL query: an <a href="/?lang=..."> choice always wins
        if let Some(query) = parts.uri.query() {
            for pair in query.split('&') {
                let mut it = pair.splitn(2, '=');
                if let (Some(key), Some(val)) = (it.next(), it.next()) {
                    if key == "lang" && val == "en" {
                        return langid!("en");
                    }
                    if key == "lang" && val == "zh-CN" {
                        return langid!("zh-CN");
                    }
                }
            }
        }
        // 2) cookie: the client script stores the choice here and strips the query
        if let Some(s) = parts
            .headers
            .get(dioxus_fullstack::http::header::COOKIE)
            .and_then(|c| c.to_str().ok())
        {
            for kv in s.split(';') {
                let mut it = kv.trim().splitn(2, '=');
                if let (Some(k), Some(v)) = (it.next(), it.next()) {
                    if k == "lang" && v == "en" {
                        return langid!("en");
                    }
                    if k == "lang" && v == "zh-CN" {
                        return langid!("zh-CN");
                    }
                }
            }
        }
    }
    langid!("zh-CN")
}

use crate::layouts::{ClientScript, Footer, SearchModal, Sidebar, Styles, TocRail, TopBar};
use crate::metrics::{
    CELESTIAL_COUNT, CORE_FFI_COUNT, FORMULA_FN_COUNT, FORMULA_MODULE_COUNT, GRAVITY_MODEL_COUNT,
    INTEGRATOR_COUNT, JNI_METHOD_COUNT, TEST_COUNT,
};

use crate::pages::advanced_materials_tutorial::AdvancedMaterialsTutorial;
use crate::pages::advanced_rotation_tutorial::AdvancedRotationTutorial;
use crate::pages::api::Api;
use crate::pages::architecture::Architecture;
use crate::pages::arena::Arena;
use crate::pages::arena_advanced_tutorial::ArenaAdvancedTutorial;
use crate::pages::balloon_tutorial::BalloonTutorial;
use crate::pages::batch::Batch;
use crate::pages::black_hole_merger_tutorial::BlackHoleMergerTutorial;
use crate::pages::ccd_tutorial::CcdTutorial;
use crate::pages::changelog::Changelog;
use crate::pages::character_body::CharacterBody;
use crate::pages::city_tutorial::CityTutorial;
use crate::pages::cloth_tutorial::ClothTutorial;
use crate::pages::collision_filter_tutorial::CollisionFilterTutorial;
use crate::pages::collision_tutorial::CollisionTutorial;
use crate::pages::command_ring_tutorial::CommandRingTutorial;
use crate::pages::condensed_matter_tutorial::CondensedMatterTutorial;
use crate::pages::condensed_ultrasound_laser_tutorial::CondensedUltrasoundLaserTutorial;
use crate::pages::cosmos::Cosmos;
use crate::pages::cosmos_arena::CosmosArena;
use crate::pages::cosmos_flight::CosmosFlight;
use crate::pages::cosmos_gravity::CosmosGravity;
use crate::pages::cosmos_integrator::CosmosIntegrator;
use crate::pages::cosmos_orbit::CosmosOrbit;
use crate::pages::cosmos_world::CosmosWorld;
use crate::pages::cross_forum_physics_tutorial::CrossForumPhysicsTutorial;
use crate::pages::cross_forum_practicals_tutorial::CrossForumPracticalsTutorial;
use crate::pages::debug_replay::DebugReplay;
use crate::pages::disasters::Disasters;
use crate::pages::engineering_mechanics_tutorial::EngineeringMechanicsTutorial;
use crate::pages::event_replay_tutorial::EventReplayTutorial;
use crate::pages::events::Events;
use crate::pages::everyday_mechanics_tutorial::EverydayMechanicsTutorial;
use crate::pages::exoplanet_tutorial::ExoplanetTutorial;
use crate::pages::extreme_conditions_tutorial::ExtremeConditionsTutorial;
use crate::pages::ffm::Ffm;
use crate::pages::ffm_host_tutorial::FfmHostTutorial;
use crate::pages::fluid_laboratory_tutorial::FluidLaboratoryTutorial;
use crate::pages::fluid_tutorial::FluidTutorial;
use crate::pages::force_field_tutorial::ForceFieldTutorial;
use crate::pages::force_queue::ForceQueue;
use crate::pages::formula::Formula;
use crate::pages::formula_tutorial::FormulaTutorial;
use crate::pages::forum_measurement_tutorial::ForumMeasurementTutorial;
use crate::pages::forum_tabletop_tutorial::ForumTabletopTutorial;
use crate::pages::fracture_voxel_tutorial::FractureVoxelTutorial;
use crate::pages::frontier_facilities_tutorial::FrontierFacilitiesTutorial;
use crate::pages::general_applied_physics_tutorial::GeneralAppliedPhysicsTutorial;
use crate::pages::granular_tutorial::GranularTutorial;
use crate::pages::gravitation_tutorial::GravitationTutorial;
use crate::pages::gravity::Gravity;
use crate::pages::hail_tutorial::HailTutorial;
use crate::pages::hair_tutorial::HairTutorial;
use crate::pages::highrise_tutorial::HighriseTutorial;
use crate::pages::hydrodynamics_tutorial::HydrodynamicsTutorial;
use crate::pages::integrators::Integrators;
use crate::pages::jelly_tutorial::JellyTutorial;
use crate::pages::jni::Jni;
use crate::pages::joint_tutorial::JointTutorial;
use crate::pages::jupiter_tutorial::JupiterTutorial;
use crate::pages::kinematics_tutorial::KinematicsTutorial;
use crate::pages::lambert_tutorial::LambertTutorial;
use crate::pages::large_facilities_experiments_tutorial::LargeFacilitiesExperimentsTutorial;
use crate::pages::magnetic_resonance_tutorial::MagneticResonanceTutorial;
use crate::pages::maneuver_tutorial::ManeuverTutorial;
use crate::pages::mars_tutorial::MarsTutorial;
use crate::pages::material_tutorial::MaterialTutorial;
use crate::pages::materials_tutorial::MaterialsTutorial;
use crate::pages::modern_optics_tutorial::ModernOpticsTutorial;
use crate::pages::modern_physics_tutorial::ModernPhysicsTutorial;
use crate::pages::moon_tutorial::MoonTutorial;
use crate::pages::moons::Moons;
use crate::pages::neutron_star_tutorial::NeutronStarTutorial;
use crate::pages::noise_lockin_quantum_control_tutorial::NoiseLockinQuantumControlTutorial;
use crate::pages::nuclear_particle_tutorial::NuclearParticleTutorial;
use crate::pages::optics_frontier_tutorial::OpticsFrontierTutorial;
use crate::pages::oscillation_tutorial::OscillationTutorial;
use crate::pages::performance_tutorial::PerformanceTutorial;
use crate::pages::perturbation_tutorial::PerturbationTutorial;
use crate::pages::pipeline_tutorial::PipelineTutorial;
use crate::pages::quantum_foundations_tutorial::QuantumFoundationsTutorial;
use crate::pages::quantum_information_tutorial::QuantumInformationTutorial;
use crate::pages::query_character_tutorial::QueryCharacterTutorial;
use crate::pages::quickstart::Quickstart;
use crate::pages::ragdoll_tutorial::RagdollTutorial;
use crate::pages::recipes::Recipes;
use crate::pages::reentry_tutorial::ReentryTutorial;
use crate::pages::rendezvous_tutorial::RendezvousTutorial;
use crate::pages::roche_tutorial::RocheTutorial;
use crate::pages::rocket_tutorial::RocketTutorial;
use crate::pages::rope_knot_tutorial::RopeKnotTutorial;
use crate::pages::rope_tutorial::RopeTutorial;
use crate::pages::rotation_tutorial::RotationTutorial;
use crate::pages::satellite_tutorial::SatelliteTutorial;
use crate::pages::scene_tutorial::SceneTutorial;
use crate::pages::sensor_zone::SensorZone;
use crate::pages::servo_tutorial::ServoTutorial;
use crate::pages::single_photon_magneto_optics_tutorial::SinglePhotonMagnetoOpticsTutorial;
use crate::pages::sleep_tutorial::SleepTutorial;
use crate::pages::soft_body::SoftBody;
use crate::pages::soft_rigid_tutorial::SoftRigidTutorial;
use crate::pages::solar_tutorial::SolarTutorial;
use crate::pages::spectrum_tutorial::SpectrumTutorial;
use crate::pages::spin_tutorial::SpinTutorial;
use crate::pages::star_blackhole_tutorial::StarBlackholeTutorial;
use crate::pages::tear_tutorial::TearTutorial;
use crate::pages::terrain_tutorial::TerrainTutorial;
use crate::pages::three_body_tutorial::ThreeBodyTutorial;
use crate::pages::timeline_tutorial::TimelineTutorial;
use crate::pages::tire_tutorial::TireTutorial;
use crate::pages::tornado_tutorial::TornadoTutorial;
use crate::pages::trajectory_tutorial::TrajectoryTutorial;
use crate::pages::vehicle_controller::VehicleController;
use crate::pages::vehicle_trigger_tutorial::VehicleTriggerTutorial;
use crate::pages::vibration_wave_tutorial::VibrationWaveTutorial;
use crate::pages::volcano::Volcano;
use crate::pages::volcano_tutorial::VolcanoTutorial;
use crate::pages::voxel::Voxel;
use crate::pages::weather_tutorial::WeatherTutorial;

/// The whole documentation, rendered as one inline page inside the site shell:
/// sidebar + top bar + content column + on-this-page rail. Navigation is native
/// `#sec-...` anchor scrolling — no router, no client-side click interception;
/// the inline client script only adds the drawer, search, scroll spy and code
/// frames on top of markup that already works without it.
pub fn Home() -> Element {
    // Initialise i18n (Fluent) for SSR rendering.
    use_init_i18n(|| {
        let lang = detect_lang();
        let fallback = if lang == langid!("en") {
            langid!("zh-CN")
        } else {
            langid!("en")
        };
        I18nConfig::new(lang)
            .with_fallback(fallback)
            .with_locale((langid!("zh-CN"), include_str!("../i18n/locales/zh-CN.ftl")))
            .with_locale((langid!("en"), include_str!("../i18n/locales/en.ftl")))
    });

    rsx! {
        // Localized strings the client script needs (it has no access to Fluent).
        div { class: "site", id: "site",
            "data-copy": t!("ui-copy"),
            "data-copied": t!("ui-copied"),
            "data-results": t!("ui-search-results"),
            "data-hint": t!("ui-search-hint"),
            "data-code-text": t!("ui-code-text"),
            Styles {}
            div { class: "starfield", "aria-hidden": "true" }
            Sidebar {}
            div { class: "scrim", id: "scrim", "aria-hidden": "true" }
            div { class: "content-col",
                TopBar {}
                main { class: "page-wrap", style: "overflow-wrap: anywhere",
                    section { id: "sec-home", class: "doc-section doc-home",
                        div { class: "hero",
                            div { class: "hero-tag", { t!("home-hero-tag") } }
                            h1 { class: "hero-title", { t!("home-hero-title") } }
                            p { class: "hero-desc",
                                { t!("home-hero-desc", rapier: "Rapier3D-f64", ffi: CORE_FFI_COUNT, jni: JNI_METHOD_COUNT, tests: TEST_COUNT, gravity: GRAVITY_MODEL_COUNT, integrators: INTEGRATOR_COUNT, modules: FORMULA_MODULE_COUNT, bodies: CELESTIAL_COUNT) }
                            }
                            div { class: "hero-actions",
                                a { href: "#sec-quickstart", class: "btn-primary", { t!("home-cta-quickstart") } }
                                a { href: "#sec-api", class: "btn-outline", { t!("home-cta-api") } }
                            }
                        }

                        div { class: "metric-grid",
                            div { class: "metric-card", strong { class: "num", { TEST_COUNT } } span { class: "label", { t!("home-stat-tests") } } }
                            div { class: "metric-card", strong { class: "num", { FORMULA_FN_COUNT } } span { class: "label", { t!("home-stat-formula-fns") } } }
                            div { class: "metric-card", strong { class: "num", { FORMULA_MODULE_COUNT } } span { class: "label", { t!("home-stat-formula-modules") } } }
                            div { class: "metric-card", strong { class: "num", { CELESTIAL_COUNT } } span { class: "label", { t!("home-stat-celestial") } } }
                        }

                        div { class: "module-grid",
                            a { href: "#sec-architecture", class: "module-card", span { class: "idx", "01" } strong { class: "title", { t!("home-mod-core-title") } } small { class: "desc", { t!("home-mod-core-desc") } } em { class: "arrow", "↗" } }
                            a { href: "#sec-cosmos", class: "module-card", span { class: "idx", "06" } strong { class: "title", { t!("home-mod-cosmos-title") } } small { class: "desc", { t!("home-mod-cosmos-desc") } } em { class: "arrow", "↗" } }
                            a { href: "#sec-gravity", class: "module-card", span { class: "idx", "02" } strong { class: "title", { t!("home-mod-physics-title") } } small { class: "desc", { t!("home-mod-physics-desc") } } em { class: "arrow", "↗" } }
                            a { href: "#sec-formula", class: "module-card", span { class: "idx", "03" } strong { class: "title", { t!("home-mod-formula-title") } } small { class: "desc", { t!("home-mod-formula-desc", modules: FORMULA_MODULE_COUNT) } } em { class: "arrow", "↗" } }
                            a { href: "#sec-arena", class: "module-card", span { class: "idx", "04" } strong { class: "title", { t!("home-mod-integration-title") } } small { class: "desc", { t!("home-mod-integration-desc") } } em { class: "arrow", "↗" } }
                            a { href: "#sec-api", class: "module-card", span { class: "idx", "05" } strong { class: "title", { t!("home-mod-reference-title") } } small { class: "desc", { t!("home-mod-reference-desc") } } em { class: "arrow", "↗" } }
                        }
                    }

                    // Chapter order follows the sidebar groups (see `layouts::NAV`).
                    Quickstart {}
                    Architecture {}
                    Gravity {}
                    Integrators {}
                    Voxel {}
                    SoftBody {}
                    CharacterBody {}
                    SensorZone {}
                    VehicleController {}
                    Disasters {}
                    Volcano {}
                    Changelog {}
                    Events {}
                    ForceQueue {}
                    Arena {}
                    Batch {}
                    Api {}
                    Formula {}
                    Cosmos {}
                    CosmosWorld {}
                    CosmosGravity {}
                    CosmosIntegrator {}
                    CosmosOrbit {}
                    CosmosFlight {}
                    CosmosArena {}
                    Moons {}
                    Recipes {}
                    ArenaAdvancedTutorial {}
                    FormulaTutorial {}
                    PipelineTutorial {}
                    QueryCharacterTutorial {}
                    VehicleTriggerTutorial {}
                    FractureVoxelTutorial {}
                    EventReplayTutorial {}
                    JointTutorial {}
                    MaterialTutorial {}
                    SceneTutorial {}
                    CollisionFilterTutorial {}
                    RagdollTutorial {}
                    CcdTutorial {}
                    ForceFieldTutorial {}
                    ServoTutorial {}
                    TrajectoryTutorial {}
                    TireTutorial {}
                    FluidTutorial {}
                    ClothTutorial {}
                    JellyTutorial {}
                    RopeTutorial {}
                    GranularTutorial {}
                    TearTutorial {}
                    TerrainTutorial {}
                    HairTutorial {}
                    RopeKnotTutorial {}
                    BalloonTutorial {}
                    SoftRigidTutorial {}
                    ReentryTutorial {}
                    PerturbationTutorial {}
                    SatelliteTutorial {}
                    SolarTutorial {}
                    RocketTutorial {}
                    SpectrumTutorial {}
                    ManeuverTutorial {}
                    MoonTutorial {}
                    SpinTutorial {}
                    JupiterTutorial {}
                    StarBlackholeTutorial {}
                    BlackHoleMergerTutorial {}
                    NeutronStarTutorial {}
                    ThreeBodyTutorial {}
                    ExoplanetTutorial {}
                    RocheTutorial {}
                    LambertTutorial {}
                    RendezvousTutorial {}
                    MarsTutorial {}
                    WeatherTutorial {}
                    VolcanoTutorial {}
                    CityTutorial {}
                    TornadoTutorial {}
                    HailTutorial {}
                    FfmHostTutorial {}
                    SleepTutorial {}
                    CommandRingTutorial {}
                    TimelineTutorial {}
                    PerformanceTutorial {}
                    HighriseTutorial {}
                    KinematicsTutorial {}
                    GravitationTutorial {}
                    OscillationTutorial {}
                    RotationTutorial {}
                    CollisionTutorial {}
                    HydrodynamicsTutorial {}
                    MaterialsTutorial {}
                    AdvancedRotationTutorial {}
                    FluidLaboratoryTutorial {}
                    AdvancedMaterialsTutorial {}
                    EngineeringMechanicsTutorial {}
                    EverydayMechanicsTutorial {}
                    VibrationWaveTutorial {}
                    ModernPhysicsTutorial {}
                    MagneticResonanceTutorial {}
                    CondensedMatterTutorial {}
                    NuclearParticleTutorial {}
                    OpticsFrontierTutorial {}
                    ExtremeConditionsTutorial {}
                    QuantumInformationTutorial {}
                    ModernOpticsTutorial {}
                    FrontierFacilitiesTutorial {}
                    GeneralAppliedPhysicsTutorial {}
                    QuantumFoundationsTutorial {}
                    LargeFacilitiesExperimentsTutorial {}
                    SinglePhotonMagnetoOpticsTutorial {}
                    NoiseLockinQuantumControlTutorial {}
                    CondensedUltrasoundLaserTutorial {}
                    ForumTabletopTutorial {}
                    ForumMeasurementTutorial {}
                    CrossForumPracticalsTutorial {}
                    CrossForumPhysicsTutorial {}
                    DebugReplay {}
                    Jni {}
                    Ffm {}
                }
                Footer {}
            }
            TocRail {}
            SearchModal {}
            ClientScript {}
        }
    }
}
