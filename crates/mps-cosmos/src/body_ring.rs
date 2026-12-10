//! Illuminated panel area inside a planetary ring volume.
//!
//! This does not modify the panel area and it does not write a rigid body.
//! A point inside the ring returns zero illuminated area.

/// Illuminated panel area when a point sits in a planetary ring volume.
///
/// Forwards to [`mps_formula::spaceflight::illuminated_area_in_ring`]. This
/// does not modify the panel area and it does not write a rigid body. A point
/// inside the ring returns `Some(0.0)`.
pub fn illuminated_area(area: f64, radial_distance_m: f64, height_m: f64) -> Option<f64> {
    mps_formula::spaceflight::illuminated_area_in_ring(area, radial_distance_m, height_m)
}
