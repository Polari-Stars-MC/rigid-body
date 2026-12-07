//! Mirror of the loadable GPU stack: the C contract, the loader and the
//! registration entries.
//!
//! The device code itself is not testable here - it lives in a shared library
//! that this machine may not have, and exercising real kernels needs a driver.
//! What *is* testable, and what actually breaks in practice, is everything
//! around it:
//!
//! * the contract: struct sizes, strides and status codes, which are the numbers
//!   the host and a backend agree on without ever sharing a type;
//! * the loader: what happens with no library, with a path that does not exist,
//!   with bytes that are not a library, and how a missing library is reported to
//!   a caller (`cpu_reason = 10`);
//! * the registration entries: a bad path must fail, and must not disturb a
//!   library that is already loaded.
//!
//! The parity tests between a backend and the CPU reference cannot live here
//! until a fixture backend library exists; they are recorded in `devlog/POA.md`
//! as the follow-up that needs one.

pub mod abi_contract;
// End to end through the dispatcher, when a backend library is present.
pub mod device_parity;
pub mod loader_contract;
