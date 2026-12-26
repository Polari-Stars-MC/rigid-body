//! Quantum information, entanglement and quantum metrology.
//!
//! The functions here are closed-form quantities used by quantum-optics and
//! precision-measurement experiments. They do not simulate a quantum circuit or
//! a density-matrix time evolution.
//!
//! References:
//! - W. K. Wootters, "Entanglement of Formation of an Arbitrary State of Two
//!   Qubits", Phys. Rev. Lett. 80, 2245 (1998), arXiv:quant-ph/9709029.
//! - J. F. Clauser, M. A. Horne, A. Shimony and R. A. Holt, Phys. Rev. Lett.
//!   49, 1804 (1969); B. S. Cirel'son, Lett. Math. Phys. 4, 93 (1980).
//! - L. Pezze, A. Smerzi, M. K. Oberthaler, R. Schmied and P. Treutlein,
//!   "Quantum metrology with nonclassical states of atomic ensembles",
//!   Rev. Mod. Phys. 90, 035005 (2018), arXiv:1609.01609.
//! - G. Lindblad, Commun. Math. Phys. 48, 119 (1976).
//!
//! All quantities are in SI units unless noted. Complex amplitudes are ordered
//! pairs `(real, imaginary)`.

use std::f64::consts::{FRAC_1_SQRT_2, SQRT_2};

fn finite_complex(value: (f64, f64)) -> bool {
    value.0.is_finite() && value.1.is_finite()
}

fn complex_norm_sq(value: (f64, f64)) -> f64 {
    value.0 * value.0 + value.1 * value.1
}

fn complex_mul(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}

fn complex_sub(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 - b.0, a.1 - b.1)
}

fn complex_conj(value: (f64, f64)) -> (f64, f64) {
    (value.0, -value.1)
}

/// Concurrence of a pure two-qubit state `a|00> + b|01> + c|10> + d|11>`.
///
/// `C = 2 |a d - b c| / (|a|^2 + |b|^2 + |c|^2 + |d|^2)`. The result is clamped
/// to `[0, 1]` only for floating-point rounding.
pub fn concurrence_pure_two_qubit(
    a: (f64, f64),
    b: (f64, f64),
    c: (f64, f64),
    d: (f64, f64),
) -> Option<f64> {
    if !finite_complex(a) || !finite_complex(b) || !finite_complex(c) || !finite_complex(d) {
        return None;
    }
    let norm = complex_norm_sq(a) + complex_norm_sq(b) + complex_norm_sq(c) + complex_norm_sq(d);
    if !norm.is_finite() || norm <= 0.0 {
        return None;
    }
    let determinant = complex_sub(complex_mul(a, d), complex_mul(b, c));
    let concurrence = 2.0 * complex_norm_sq(determinant).sqrt() / norm;
    if !concurrence.is_finite() {
        return None;
    }
    Some(concurrence.clamp(0.0, 1.0))
}

/// Concurrence of a two-qubit X state.
///
/// The density matrix is
/// `[[rho00, 0, 0, rho03], [0, rho11, rho12, 0],
///   [0, rho12, rho22, 0], [rho03, 0, 0, rho33]]` with real coherences.
/// `C = 2 max(0, |rho03| - sqrt(rho11 rho22),
///                |rho12| - sqrt(rho00 rho33))`.
/// The coherences must satisfy the positivity bounds
/// `|rho03|^2 <= rho00 rho33` and `|rho12|^2 <= rho11 rho22`.
pub fn concurrence_x_state(
    rho00: f64,
    rho11: f64,
    rho22: f64,
    rho33: f64,
    rho03: f64,
    rho12: f64,
) -> Option<f64> {
    let diagonal = [rho00, rho11, rho22, rho33];
    if diagonal
        .iter()
        .any(|value| !value.is_finite() || *value < 0.0)
        || !rho03.is_finite()
        || !rho12.is_finite()
    {
        return None;
    }
    let trace = rho00 + rho11 + rho22 + rho33;
    if !trace.is_finite() || trace <= 0.0 {
        return None;
    }
    let tolerance = 1.0e-12;
    if rho03 * rho03 > rho00 * rho33 + tolerance || rho12 * rho12 > rho11 * rho22 + tolerance {
        return None;
    }
    let c1 = rho03.abs() - (rho11 * rho22).sqrt();
    let c2 = rho12.abs() - (rho00 * rho33).sqrt();
    let concurrence = 2.0 * c1.max(c2).max(0.0);
    if !concurrence.is_finite() {
        return None;
    }
    Some(concurrence.clamp(0.0, 1.0))
}

/// CHSH combination `S = E(a,b) - E(a,b') + E(a',b) + E(a',b')`.
///
/// Each correlator must lie in `[-1, 1]`. A Bell test violates the local bound
/// `|S| <= 2` when the value is larger in magnitude.
pub fn bell_chsh_parameter(
    e_ab: f64,
    e_ab_prime: f64,
    e_a_prime_b: f64,
    e_a_prime_b_prime: f64,
) -> Option<f64> {
    let correlations = [e_ab, e_ab_prime, e_a_prime_b, e_a_prime_b_prime];
    if correlations
        .iter()
        .any(|value| !value.is_finite() || value.abs() > 1.0 + 1.0e-12)
    {
        return None;
    }
    let value = e_ab - e_ab_prime + e_a_prime_b + e_a_prime_b_prime;
    value.is_finite().then_some(value)
}

/// Tsirelson bound `2 sqrt(2)` for the CHSH combination.
pub fn tsirelson_bound() -> f64 {
    2.0 * SQRT_2
}

/// Visibility threshold for a Bell experiment with `S = 2 sqrt(2) V`.
pub fn bell_visibility_threshold() -> f64 {
    FRAC_1_SQRT_2
}

/// Uhlmann fidelity of two pure two-qubit states.
///
/// `F = |<psi1|psi2>|^2 / (||psi1||^2 ||psi2||^2)`, in `[0, 1]`.
pub fn pure_state_fidelity(psi1: [(f64, f64); 2], psi2: [(f64, f64); 2]) -> Option<f64> {
    if psi1.iter().any(|value| !finite_complex(*value))
        || psi2.iter().any(|value| !finite_complex(*value))
    {
        return None;
    }
    let norm1 = psi1
        .iter()
        .map(|value| complex_norm_sq(*value))
        .sum::<f64>();
    let norm2 = psi2
        .iter()
        .map(|value| complex_norm_sq(*value))
        .sum::<f64>();
    if !norm1.is_finite() || !norm2.is_finite() || norm1 <= 0.0 || norm2 <= 0.0 {
        return None;
    }
    let inner_0 = complex_mul(complex_conj(psi1[0]), psi2[0]);
    let inner_1 = complex_mul(complex_conj(psi1[1]), psi2[1]);
    let inner = (inner_0.0 + inner_1.0, inner_0.1 + inner_1.1);
    let fidelity = complex_norm_sq(inner) / (norm1 * norm2);
    if !fidelity.is_finite() {
        return None;
    }
    Some(fidelity.clamp(0.0, 1.0))
}

/// Quantum Fisher information of a pure state for a generator with variance V.
///
/// `F_Q = 4 Var(H)`. The variance must be finite and non-negative.
pub fn quantum_fisher_information_pure(variance: f64) -> Option<f64> {
    if !variance.is_finite() || variance < 0.0 {
        return None;
    }
    let value = 4.0 * variance;
    value.is_finite().then_some(value)
}

/// Quantum Fisher information for a qubit phase generated by `sigma_z / 2`.
///
/// The Bloch vector is `(rx, ry, rz)` with `|r| <= 1`; the result is
/// `rx^2 + ry^2`. A pure equatorial state gives 1, a maximally mixed state 0.
pub fn quantum_fisher_information_qubit_phase(rx: f64, ry: f64, rz: f64) -> Option<f64> {
    if [rx, ry, rz].iter().any(|value| !value.is_finite()) {
        return None;
    }
    let radius_sq = rx * rx + ry * ry + rz * rz;
    if radius_sq > 1.0 + 1.0e-9 {
        return None;
    }
    let value = rx * rx + ry * ry;
    value.is_finite().then_some(value)
}

/// Cramer-Rao standard deviation for `repetitions` independent measurements.
///
/// `delta theta >= 1 / sqrt(nu F_Q)`, where `nu` is the number of repetitions.
pub fn cramer_rao_standard_deviation(fisher_information: f64, repetitions: u32) -> Option<f64> {
    if !fisher_information.is_finite() || fisher_information <= 0.0 || repetitions == 0 {
        return None;
    }
    let value = 1.0 / (repetitions as f64 * fisher_information).sqrt();
    value.is_finite().then_some(value)
}

/// Dephasing coherence `rho01(t) = rho01(0) exp(-gamma t)`.
pub fn lindblad_dephasing_coherence(
    coherence_initial: f64,
    dephasing_rate: f64,
    time: f64,
) -> Option<f64> {
    if !coherence_initial.is_finite()
        || !dephasing_rate.is_finite()
        || dephasing_rate < 0.0
        || !time.is_finite()
        || time < 0.0
    {
        return None;
    }
    let value = coherence_initial * (-dephasing_rate * time).exp();
    value.is_finite().then_some(value)
}

/// Amplitude-damping excited population `p_e(t) = p_e(0) exp(-gamma t)`.
pub fn lindblad_amplitude_damping_excited_population(
    excited_initial: f64,
    damping_rate: f64,
    time: f64,
) -> Option<f64> {
    if !excited_initial.is_finite()
        || !(0.0..=1.0).contains(&excited_initial)
        || !damping_rate.is_finite()
        || damping_rate < 0.0
        || !time.is_finite()
        || time < 0.0
    {
        return None;
    }
    let value = excited_initial * (-damping_rate * time).exp();
    value.is_finite().then_some(value)
}

/// Amplitude-damping coherence `rho01(t) = rho01(0) exp(-gamma t / 2)`.
pub fn lindblad_amplitude_damping_coherence(
    coherence_initial: f64,
    damping_rate: f64,
    time: f64,
) -> Option<f64> {
    if !coherence_initial.is_finite()
        || !damping_rate.is_finite()
        || damping_rate < 0.0
        || !time.is_finite()
        || time < 0.0
    {
        return None;
    }
    let value = coherence_initial * (-0.5 * damping_rate * time).exp();
    value.is_finite().then_some(value)
}

/// Binary Shannon entropy `H2(p) = -p log2 p - (1-p) log2(1-p)`, in bits.
pub fn binary_entropy(probability: f64) -> Option<f64> {
    if !probability.is_finite() || !(0.0..=1.0).contains(&probability) {
        return None;
    }
    if probability == 0.0 || probability == 1.0 {
        return Some(0.0);
    }
    let value =
        -probability * probability.log2() - (1.0 - probability) * (1.0 - probability).log2();
    value.is_finite().then_some(value)
}

/// Entanglement entropy of a pure two-qubit state from its concurrence.
///
/// The reduced-state eigenvalue is `(1 + sqrt(1 - C^2))/2`; the entropy is the
/// binary entropy of that eigenvalue, in bits.
pub fn entanglement_entropy_from_concurrence(concurrence: f64) -> Option<f64> {
    if !concurrence.is_finite() || !(0.0..=1.0).contains(&concurrence) {
        return None;
    }
    let discriminant = (1.0 - concurrence * concurrence).max(0.0).sqrt();
    let eigenvalue = 0.5 * (1.0 + discriminant);
    binary_entropy(eigenvalue)
}
