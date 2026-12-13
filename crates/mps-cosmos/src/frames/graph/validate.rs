//! Structural validation of a built graph.
//!
//! # Why this is a query and not a construction rule
//!
//! [`FrameGraph::add_child_leveled`] already refuses the pairs that can never be right (a
//! child at the same or a shallower level, a barycentre that is not an anchor inside a
//! galaxy). The remaining rules are *whole-graph* properties: "a barycentre has a stellar
//! system" and "that stellar system sits on it" depend on frames that do not exist yet while
//! the barycentre is being created. Enforcing them at construction would reject a graph that
//! is merely half-built, which is the normal state during loading.
//!
//! So they are checked here, on demand, and reported instead of enforced. A caller that has
//! just finished building (or just loaded an archive) can ask once and decide what to do; a
//! caller in the middle of building asks nothing.
//!
//! # What is checked
//!
//! Each issue names its frame so a diagnostic can point at it, and the list is ordered by
//! frame id so two runs over the same graph produce the same report.

use super::FrameGraph;
use crate::frames::{FrameId, FrameLevel};

/// A structural problem found by [`FrameGraph::validate_structure`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StructureIssue {
    /// The frame the problem is attached to.
    pub frame: FrameId,
    /// What is wrong with it.
    pub kind: StructureIssueKind,
}

/// The kinds of structural problem [`FrameGraph::validate_structure`] reports.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StructureIssueKind {
    /// A multi-star barycentre has no stellar-system child: it anchors nothing.
    ///
    /// A barycentre is the *common centre of mass of several stars*, and the frame that
    /// carries those stars is the stellar system on top of it. Without one the frame is dead
    /// weight - it converts, it just never means anything.
    BarycenterWithoutStellarSystem,
    /// A stellar system hanging from a barycentre does not sit on it.
    ///
    /// The documented invariant is `origin_local ≈ 0` so that the f64 grid is spent on the
    /// planets rather than on the distance to the galaxy. A non-zero origin is not illegal
    /// arithmetic, but it silently throws away the precision the level exists for; the issue
    /// carries the offset so the report can say how much.
    StellarSystemNotOnBarycenter {
        /// Distance between the system frame's origin and the barycentre [m].
        offset_m: f64,
    },
    /// A sector frame hangs from something that is not a galaxy.
    ///
    /// A sector is a block of a galaxy lattice; the integer index only means something
    /// relative to a galaxy origin.
    SectorOutsideGalaxy,
    /// A satellite frame hangs from something that is not a planet.
    ///
    /// A satellite is defined as a body orbiting a planet: its origin is a displacement from the
    /// planet frame, and that is the scale the frame spends its f64 grid on. Hung from a galaxy,
    /// a barycentre or a stellar system the coordinates still convert, but the level no longer
    /// means what it says. A satellite frame with no parent at all is reported the same way
    /// (`add_root_leveled(Satellite)` is representable, just meaningless).
    ///
    /// [`FrameGraph::add_satellite`](super::FrameGraph::add_satellite) refuses this at
    /// construction, so seeing it means the graph was not built through that entry point - an
    /// archive or a replay produced it, or the parent carries no declared level.
    SatelliteOutsidePlanet,
    /// A child is not strictly deeper than its parent.
    ///
    /// The constructor refuses this, so seeing it means the graph was not built through the
    /// public API - an archive or a replay produced it.
    LevelNotDeeper {
        /// The parent's level.
        parent: FrameLevel,
        /// The child's level.
        child: FrameLevel,
    },
}

impl FrameGraph {
    /// Reports structural problems, ordered by frame id. An empty list means a sane graph.
    ///
    /// This is deliberately not a `Result`: a graph with a dangling barycentre is still
    /// usable (coordinates convert), so the caller decides whether the finding is fatal,
    /// worth logging, or expected during a partial load.
    pub fn validate_structure(&self) -> Vec<StructureIssue> {
        let mut issues = Vec::new();
        for frame in self.frames.iter().flatten() {
            let level = frame.level();
            if let Some(child_parent) = level
                && let Some(parent_id) = frame.parent()
                && let Some(parent) = self.frame(parent_id)
                && let Some(parent_level) = parent.level()
                && child_parent.rank() <= parent_level.rank()
            {
                issues.push(StructureIssue {
                    frame: frame.id,
                    kind: StructureIssueKind::LevelNotDeeper {
                        parent: parent_level,
                        child: child_parent,
                    },
                });
            }

            match level {
                Some(FrameLevel::Barycenter) => {
                    if !self.has_child_level(frame.id, FrameLevel::StellarSystem) {
                        issues.push(StructureIssue {
                            frame: frame.id,
                            kind: StructureIssueKind::BarycenterWithoutStellarSystem,
                        });
                    }
                }
                Some(FrameLevel::StellarSystem) => {
                    if let Some(parent) = frame.parent()
                        && let Some(parent_frame) = self.frame(parent)
                        && parent_frame.level() == Some(FrameLevel::Barycenter)
                    {
                        let offset_m = frame.origin().xyz();
                        let distance = (offset_m.0 * offset_m.0
                            + offset_m.1 * offset_m.1
                            + offset_m.2 * offset_m.2)
                            .sqrt();
                        if distance.is_finite() && distance > 1.0 {
                            issues.push(StructureIssue {
                                frame: frame.id,
                                kind: StructureIssueKind::StellarSystemNotOnBarycenter {
                                    offset_m: distance,
                                },
                            });
                        }
                    }
                }
                Some(FrameLevel::Sector) => {
                    let in_galaxy = frame
                        .parent()
                        .and_then(|parent| self.frame(parent))
                        .and_then(|parent| parent.level())
                        == Some(FrameLevel::Galaxy);
                    if !in_galaxy {
                        issues.push(StructureIssue {
                            frame: frame.id,
                            kind: StructureIssueKind::SectorOutsideGalaxy,
                        });
                    }
                }
                Some(FrameLevel::Satellite) => {
                    // Same shape as the sector rule above: the parent must *declare* the level the
                    // child's meaning depends on. An unannotated parent cannot be shown to be a
                    // planet, so it is reported rather than assumed fine.
                    let in_planet = frame
                        .parent()
                        .and_then(|parent| self.frame(parent))
                        .and_then(|parent| parent.level())
                        == Some(FrameLevel::Planet);
                    if !in_planet {
                        issues.push(StructureIssue {
                            frame: frame.id,
                            kind: StructureIssueKind::SatelliteOutsidePlanet,
                        });
                    }
                }
                _ => {}
            }
        }
        issues.sort_by_key(|issue| (issue.frame.index(), issue.kind.rank()));
        issues
    }

    /// Whether any child of `parent` has `level`.
    fn has_child_level(&self, parent: FrameId, level: FrameLevel) -> bool {
        self.frames
            .iter()
            .flatten()
            .any(|frame| frame.parent() == Some(parent) && frame.level() == Some(level))
    }
}

impl StructureIssueKind {
    /// Stable ordering rank, so the report is deterministic when one frame has several issues.
    fn rank(self) -> u8 {
        match self {
            Self::LevelNotDeeper { .. } => 0,
            Self::SectorOutsideGalaxy => 1,
            Self::BarycenterWithoutStellarSystem => 2,
            Self::StellarSystemNotOnBarycenter { .. } => 3,
            Self::SatelliteOutsidePlanet => 4,
        }
    }
}
