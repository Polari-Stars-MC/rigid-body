//! Mirror of the loadable GPU stack: the C contract, the loader, the registration
//! entries and the backend/CPU parity tests.
//!
//! The device code itself is not linkable here - it lives in a shared library
//! that this machine may not have - but everything around it is testable, and it
//! is what actually breaks in practice:
//!
//! * the contract: struct sizes, parameter-block offsets, strides and status
//!   codes, cross-checked against the kernel sources `include_str!` reads, so the
//!   host and every backend cannot drift apart without a test failing;
//! * the loader: what happens with no library, with a path that does not exist,
//!   with bytes that are not a library, and the difference between "a library is
//!   loaded" (`available`) and "a device answered" (`loader::device_ready`) -
//!   the distinction the parity tests key their skip on;
//! * the registration entries: a bad path must fail, and must not disturb a
//!   library that is already loaded;
//! * parity, when a device is present: the fluid pair stage through the C ABI,
//!   the rigid contact relaxation through the fork's `PhysicsWorld` (the host
//!   publishes no rigid-GPU C entry), and the soft strain limiter through the
//!   soft-pipeline ABI. With no device, each test asserts that the device path
//!   did *not* run and that the CPU fallback is the reference, bit for bit.
//!
//! `mps-gpu-abi` is the only GPU crate linked by the `gpu` feature on purpose:
//! the four backends export the same twelve symbols, so one test binary can link
//! at most one of them, and the mirrors above read the others as text instead.

pub mod abi_contract;
// End to end through the dispatcher, when a backend library is present.
pub mod device_parity;
pub mod loader_contract;
