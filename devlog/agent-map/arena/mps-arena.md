# mps-arena — the shared-memory protocol

**Index** [agent-map.md](../../agent-map.md) · **neighbours** [mps-mode-abi](mps-mode-abi.md), [mps-unsafe](mps-unsafe.md), [mps-core](../core/mps-core.md), [mps-cosmos](../cosmos/mps-cosmos.md)

**Owns** the protocol both arenas speak — and nothing else. No physics, no rapier, no handle type:
header wire format, SPSC command ring, 1 GiB segments, slot writers, handle map, and the one
record-driven publisher entry. 4.6k lines, zero workspace dependencies.

**Entry** [lib.rs](../../../crates/mps-arena/src/lib.rs). The per-crate numbers (magic, version,
strides, capacities) arrive as an `ArenaSpec`; nothing here hard-codes another crate's layout.

## Where things are

| topic | path |
| --- | --- |
| header offsets, flags, command handshake | [header.rs](../../../crates/mps-arena/src/header.rs) |
| command numbering, arity, `ArenaSpec` | [layout.rs](../../../crates/mps-arena/src/layout.rs) |
| ring drain / reset / overflow / rejections | [ring.rs](../../../crates/mps-arena/src/ring.rs) |
| segments (1 GiB, up to 1024) | [segments.rs](../../../crates/mps-arena/src/segments.rs) |
| slot writers, cold records, handle map | [holes.rs](../../../crates/mps-arena/src/holes.rs) |
| `mps_arena_publish_frame_v1` | [publish.rs](../../../crates/mps-arena/src/publish.rs) |

| number | value |
| --- | --- |
| region header / core frame header | 128 B / 176 B |
| core body slot, cold record | 144 B, 64 B |
| core collider / joint / event slot | 96 B / 128 B / 64 B |
| cosmos header, body slot | 128 B, 256 B |
| command slot, protocol version | 64 B, **3** |
| core arena layout version / cosmos | **7** / **5** |

## Don't break

- **Offsets are ABI.** Add a published word; never move or reuse one. A host compiled against
  `rigid_body.h` reads these numbers directly.
- **One protocol, two payloads.** A wire-format fix belongs here so both arenas inherit it; a payload
  writer belongs in the owning crate. The command ring once diverged into two meanings for the same
  host write — that is exactly what this crate exists to prevent.
- A region a flavour does not have is `0` capacity and `0` stride; a host reads offset 0 as "absent".
- `ARENA_VERSION` is renamed `COSMOS_ARENA_VERSION` in `cosmos.h`; the two headers collide otherwise.

## Prove it

`crates/mps-test/src/arena/` pins the wire format itself (header offsets, command numbering, ring
behaviour, segment arithmetic) and the published body-slot layouts against the real writers.

## Change it

1. Protocol change → this crate; per-crate number → the owning arena's `ArenaSpec`.
2. Bump the affected arena version (and `MPS_CMD_PROTOCOL_VERSION` for a command change) plus
   `ABI_VERSION` in [mps-ffm](../host/mps-ffm.md).
3. Update the metadata surface in [mps-unsafe](mps-unsafe.md) and the hand-written Java accessors.
4. Mirror tests in `arena/`, `unsafe_/`, plus the payload crate's own mirror; then the gate.
