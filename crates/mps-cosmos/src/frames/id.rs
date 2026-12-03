//! Frame handle.

/// Frame handle. Allocated by [`super::FrameGraph`]; a retired id is never reused (this module has no removal).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct FrameId(u32);

impl FrameId {
    /// Numeric id in array-index form (for diagnostics and serialisation).
    #[inline]
    pub fn index(self) -> u32 {
        self.0
    }

    /// Rebuild a handle from its index.
    ///
    /// **C ABI / JNI boundary only**: the host holds a `u32` (`0` is the failure sentinel, so the
    /// wire value is `index + 1`). Normal Rust code should pass a `FrameId` itself - this
    /// function does no existence check; a forged index yields `UnknownFrame` (and only surfaces on lookup).
    #[inline]
    pub fn from_index(index: u32) -> Self {
        Self(index)
    }
}
