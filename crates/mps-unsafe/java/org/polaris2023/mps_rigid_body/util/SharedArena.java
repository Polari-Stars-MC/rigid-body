package org.polaris2023.mps_rigid_body.util;

/**
 * A view over one mapped shared arena: the header, the body slots and the
 * command ring of a rigid-body arena ({@code mps-core}) or a cosmos arena
 * ({@code mps-cosmos}), reached through {@link NativeMemory} and therefore
 * through {@code sun.misc.Unsafe}.
 *
 * <h2>What it is, and what it is not</h2>
 *
 * <p>An arena is a block of memory the engine writes and the host reads, both
 * without a single FFI call. This class is the host half of that protocol: it
 * reads the published geometry out of the header, and turns "body 7" or
 * "command 3" into a {@link NativeMemory} view over the right bytes. It does
 * not create an arena (the engine does, and hands over the address and the
 * segment descriptors), and it does not step the simulation (one call into the
 * engine does).
 *
 * <p>Every number below is the same number {@code mps-unsafe}'s
 * {@code layout} module publishes and {@code mps_unsafe.h} carries as a macro:
 *
 * <pre>{@code
 * crates/mps-unsafe/src/layout.rs   the one definition of the wire format
 * crates/mps-unsafe/include/        the C half (mps_unsafe.h + the entries)
 * this file                         the Java half (kept in step by eye; see
 *                                   mps-test's unsafe_/ metadata test)
 * }</pre>
 *
 * <h2>Protocol: the order of operations</h2>
 *
 * <ol>
 *   <li>{@link #map(NativeMemory)} (or {@link #map(NativeMemory[])}) over the
 *       mapping(s) the engine handed over. It validates the magic and the layout
 *       version and throws if this accessor does not speak that arena, so a
 *       stale host fails at map time instead of reading plausible garbage.</li>
 *   <li>{@link #declareProtocol()} once, before the first command. Every command
 *       batch is rejected otherwise.</li>
 *   <li>Per frame: {@code pushForceCommand(..)} (and friends), then one call
 *       into the engine to step.</li>
 *   <li>After the step: {@link #bodyCount()} tells how many slots the flush
 *       wrote; {@link #readPose(int, double[])} reads one of them under the
 *       seqlock protocol.</li>
 * </ol>
 *
 * <h2>Segmented arenas</h2>
 *
 * <p>An arena larger than one host mapping is split into segments of at most
 * 1 GiB, each with its own mapping: a mapping is indexed with an {@code int} on
 * the JVM side and can never exceed {@code Integer.MAX_VALUE} bytes. The engine
 * never cuts a slot in half, so a body slot or a command slot always lives
 * inside exactly one mapping; {@link #map(NativeMemory[])} takes the mappings in
 * logical order and every access this class performs resolves the logical offset
 * through them. The header flag {@link #segmented()} reports whether the arena
 * needed more than one.
 *
 * <h2>The body-slot base is published, never hardcoded</h2>
 *
 * <p>The base of the body-slot array is a header field ({@link #OFF_BODY_SLOTS}),
 * read by {@link #bodySlotsOffset()}. A host must <em>not</em> derive it from a
 * header size it remembers: the rigid-body header grew from 128 to 160 bytes and
 * a hardcoded 128 addresses the wrong bytes without raising anything. A legacy
 * 128-byte-header arena ({@code mps-cosmos}) publishes no such field, and for it
 * the base is {@link #LEGACY_HEADER_BYTES}.
 *
 * <h2>Threads</h2>
 *
 * <p>One host thread may write commands while the engine step runs on another:
 * the command ring is single-producer / single-consumer, and {@code cmd_write}
 * is published with a release-ordered store. Body slots are written by the
 * engine under a generation counter (the seqlock), which
 * {@link #readPose(int, double[])} implements. Two host threads writing
 * commands concurrently are not supported by the protocol and would interleave a
 * batch.
 */
public final class SharedArena {

    // -----------------------------------------------------------------------
    // Header wire format: field offsets (bytes).
    //
    // These are the offsets crates/mps-unsafe/src/layout.rs publishes; they are
    // the same words in either arena flavour, because the header shape is the
    // protocol and only its values are per-arena.
    // -----------------------------------------------------------------------

    /** Offset of the magic word ({@code u64}). */
    public static final int OFF_MAGIC = 0;
    /** Offset of the layout version ({@code u32}). */
    public static final int OFF_VERSION = 8;
    /** Offset of {@code flags}: bits 0..16 arena flags, bits 16..32 the host's protocol. */
    public static final int OFF_FLAGS = 12;
    /** Offset of {@code max_bodies}. */
    public static final int OFF_MAX_BODIES = 16;
    /** Offset of {@code max_colliders}. */
    public static final int OFF_MAX_COLLIDERS = 20;
    /** Offset of {@code max_events}. */
    public static final int OFF_MAX_EVENTS = 24;
    /** Offset of {@code max_commands}. */
    public static final int OFF_MAX_COMMANDS = 28;
    /** Offset of {@code body_count}: bodies the last flush wrote. */
    public static final int OFF_BODY_COUNT = 32;
    /** Offset of {@code collider_count}. */
    public static final int OFF_COLLIDER_COUNT = 36;
    /** Offset of {@code event_count}: events pending in the event ring. */
    public static final int OFF_EVENT_COUNT = 40;
    /** Offset of {@code cmd_write}: the command-ring write index / pending count. */
    public static final int OFF_CMD_WRITE = 44;
    /** Offset of {@code body_slot_stride}. */
    public static final int OFF_BODY_SLOT_STRIDE = 48;
    /** Offset of {@code collider_slot_stride}. */
    public static final int OFF_COLLIDER_SLOT_STRIDE = 52;
    /** Offset of {@code cmd_slot_stride}. */
    public static final int OFF_CMD_SLOT_STRIDE = 56;
    /** Offset of {@code event_slot_stride}. */
    public static final int OFF_EVENT_SLOT_STRIDE = 60;
    /** Offset of {@code body_handle_map_offset} (0 = the arena has none). */
    public static final int OFF_BODY_HANDLE_MAP = 64;
    /** Offset of {@code force_report_offset} (0 = absent). */
    public static final int OFF_FORCE_REPORT = 72;
    /** Offset of {@code integration_params_offset} (0 = absent). */
    public static final int OFF_INTEGRATION_PARAMS = 80;
    /** Offset of {@code force_summary_offset} (0 = absent). */
    public static final int OFF_FORCE_SUMMARY = 88;
    /** Offset of {@code cmd_ring_offset}. */
    public static final int OFF_CMD_RING = 96;
    /** Offset of {@code event_ring_offset} (0 = the arena has none). */
    public static final int OFF_EVENT_RING = 104;
    /** Offset of {@code collider_slots_offset} (0 = the arena has none). */
    public static final int OFF_COLLIDER_SLOTS = 112;
    /** Offset of {@code force_law_count}. */
    public static final int OFF_FORCE_LAW_COUNT = 120;
    /** Offset of {@code cmd_rejected}: cumulative rejected commands. */
    public static final int OFF_CMD_REJECTED = 124;
    /**
     * Offset of {@code body_slots}: the byte offset of the first body slot, as a
     * {@code u64}.
     *
     * <p>The arena publishes this base so that no host derives it from a header
     * size it remembers; see {@link #bodySlotsOffset()}.
     */
    public static final int OFF_BODY_SLOTS = 152;

    /**
     * Bytes of the <em>legacy</em> (regional) header: the header size of an arena
     * whose record stops after the words every flavour shares, which is what
     * {@code mps-cosmos} publishes.
     *
     * <p>This is <b>not</b> the body-slot base. The rigid-body header grew from
     * 128 to 160 bytes, and a host that kept 128 as the base read every slot 32
     * bytes too early -- plausible-looking garbage, no error. The base comes from
     * {@link #bodySlotsOffset()}; 128 is only the number a legacy-header arena
     * implies, and the smallest mapping that can hold an arena header at all.
     */
    public static final int LEGACY_HEADER_BYTES = 128;

    // -----------------------------------------------------------------------
    // Command protocol (v3)
    // -----------------------------------------------------------------------

    /** Command-protocol version this class speaks. */
    public static final int PROTOCOL_VERSION = 3;
    /** Bit offset of the host's protocol declaration inside {@code flags}. */
    public static final int PROTOCOL_SHIFT = 16;
    /** The word to OR into {@code flags} before the first command. */
    public static final int FLAGS_HANDSHAKE = PROTOCOL_VERSION << PROTOCOL_SHIFT;

    /** Byte offset of {@code cmd_type} inside a command slot. */
    public static final int CMD_TYPE_OFFSET = 0;
    /** Byte offset of {@code body_index} (an arena index) inside a command slot. */
    public static final int CMD_BODY_OFFSET = 4;
    /** Byte offset of {@code a0}, the first argument, inside a command slot. */
    public static final int CMD_ARG_BASE = 8;
    /** Distance between two consecutive arguments. */
    public static final int CMD_ARG_STRIDE = 8;
    /** Number of arguments one command slot carries. */
    public static final int CMD_ARG_COUNT = 7;
    /** Stride of one command slot. */
    public static final int CMD_SLOT_STRIDE = CMD_ARG_BASE + CMD_ARG_COUNT * CMD_ARG_STRIDE;

    /** Wire number of {@code AddForce}: {@code a0..a2} = force at the centre of mass. */
    public static final int CMD_ADD_FORCE = 0;

    // -----------------------------------------------------------------------
    // Arena flavours and body-slot layouts
    // -----------------------------------------------------------------------

    /** Flavour id of a rigid-body arena ({@code mps-core}). */
    public static final int FLAVOUR_CORE = 0;
    /** Flavour id of a cosmos arena ({@code mps-cosmos}). */
    public static final int FLAVOUR_COSMOS = 1;

    /**
     * "This body slot publishes no such field", i.e. {@code u32::MAX} read as a
     * Java {@code int}.
     */
    public static final int BODY_SLOT_NO_FIELD = -1;

    /** Magic of a rigid-body arena: the ASCII bytes {@code MPS_AREN}. */
    private static final long MAGIC_RIGID_BODY = 0x4D50535F4152454EL;
    /** Magic of a cosmos arena: the ASCII bytes {@code COSMAREN}. */
    private static final long MAGIC_COSMOS = 0x434F534D4152454EL;
    /** Layout version of the rigid-body arena this class understands. */
    private static final int VERSION_RIGID_BODY = 4;
    /** Layout version of the cosmos arena this class understands. */
    private static final int VERSION_COSMOS = 4;

    /**
     * Body-slot field offsets of a rigid-body arena, in the order
     * {@code generation, pose, quat, linvel, angvel, extra}.
     */
    private static final int[] CORE_BODY_SLOT = {0, 8, BODY_SLOT_NO_FIELD, 32, 56, 80};
    /** Body-slot field offsets of a cosmos arena, same order. */
    private static final int[] COSMOS_BODY_SLOT = {0, 8, BODY_SLOT_NO_FIELD, 32, 56, 96};

    /** Attempts {@link #readPose(int, double[])} makes before giving up. */
    private static final int MAX_READ_ATTEMPTS = 1024;
    /** Spins that yield before the read backs off to a sleep. */
    private static final int SPIN_LIMIT = 64;

    private final NativeMemory[] mappings;
    private final long[] logicalStarts;
    private final long logicalSize;
    private final int flavour;
    private final long magic;
    private final int version;

    private SharedArena(
            NativeMemory[] mappings,
            long[] logicalStarts,
            long logicalSize,
            int flavour,
            long magic,
            int version) {
        this.mappings = mappings;
        this.logicalStarts = logicalStarts;
        this.logicalSize = logicalSize;
        this.flavour = flavour;
        this.magic = magic;
        this.version = version;
    }

    /**
     * Map a single-mapping arena.
     *
     * <p>Correct whenever the arena fits in one host mapping, which is every
     * arena the host created with a total size of at most one segment size. A
     * segmented arena is refused here (its header flag says so), because seeing
     * only the first mapping would silently hide most of the arena.
     */
    public static SharedArena map(NativeMemory mapping) {
        return map(new NativeMemory[] {mapping});
    }

    /**
     * Map an arena from its mappings, in logical order.
     *
     * <p>Each mapping is a whole segment: the engine allocates them as
     * consecutive slices of one logical address space, so the logical start of
     * every segment after the first is the running sum of the sizes of the ones
     * before it.
     *
     * @throws IllegalArgumentException if the array is empty, or the first
     *         mapping does not start with a magic this accessor knows
     * @throws IllegalStateException if the arena's layout version is not the one
     *         this accessor speaks, or a single mapping is given for a segmented
     *         arena
     */
    public static SharedArena map(NativeMemory[] mappings) {
        java.util.Objects.requireNonNull(mappings, "mappings");
        if (mappings.length < 1) {
            throw new IllegalArgumentException("at least one mapping is required");
        }
        NativeMemory[] copy = new NativeMemory[mappings.length];
        long[] starts = new long[mappings.length];
        long size = 0L;
        for (int index = 0; index < mappings.length; index++) {
            NativeMemory mapping = mappings[index];
            if (mapping == null) {
                throw new IllegalArgumentException("mapping " + index + " is null");
            }
            if (mapping.byteSize() < LEGACY_HEADER_BYTES) {
                throw new IllegalArgumentException(
                        "mapping " + index + " is " + mapping.byteSize()
                                + " bytes, smaller than the " + LEGACY_HEADER_BYTES
                                + "-byte regional arena header");
            }
            copy[index] = mapping;
            starts[index] = size;
            size += mapping.byteSize();
        }

        NativeMemory header = copy[0];
        long magic = header.getLong(OFF_MAGIC);
        int flavour = flavourOf(magic);
        int version = header.getInt(OFF_VERSION);
        int expected = versionOf(flavour);
        if (version != expected) {
            throw new IllegalStateException(
                    "arena layout version " + version + " (magic 0x" + Long.toHexString(magic)
                            + ") is not the version this accessor speaks (" + expected
                            + "); the layout changed, so read it with a matching host build");
        }
        SharedArena arena = new SharedArena(copy, starts, size, flavour, magic, version);
        if (copy.length > 1 && !arena.segmented()) {
            throw new IllegalStateException(
                    "the arena reports a single mapping but " + copy.length
                            + " were given; the extra mappings belong to another arena");
        }
        if (copy.length == 1 && arena.segmented()) {
            throw new IllegalStateException(
                    "the arena is segmented, so its state is spread over several mappings; "
                            + "call map(NativeMemory[]) with every segment in logical order");
        }
        return arena;
    }

    private static int flavourOf(long magic) {
        if (magic == MAGIC_RIGID_BODY) {
            return FLAVOUR_CORE;
        }
        if (magic == MAGIC_COSMOS) {
            return FLAVOUR_COSMOS;
        }
        throw new IllegalArgumentException(
                "not a shared arena: magic 0x" + Long.toHexString(magic)
                        + " is neither a rigid-body arena (0x" + Long.toHexString(MAGIC_RIGID_BODY)
                        + ") nor a cosmos arena (0x" + Long.toHexString(MAGIC_COSMOS) + ")");
    }

    private static int versionOf(int flavour) {
        return flavour == FLAVOUR_COSMOS ? VERSION_COSMOS : VERSION_RIGID_BODY;
    }

    // -----------------------------------------------------------------------
    // Identity
    // -----------------------------------------------------------------------

    /** The magic word of the mapped arena. */
    public long magic() {
        return magic;
    }

    /** The layout version of the mapped arena. */
    public int version() {
        return version;
    }

    /** {@link #FLAVOUR_CORE} or {@link #FLAVOUR_COSMOS}. */
    public int flavour() {
        return flavour;
    }

    /** Number of host mappings this arena spans. */
    public int segmentCount() {
        return mappings.length;
    }

    /** Mapping {@code index}, in logical order. */
    public NativeMemory segment(int index) {
        if (index < 0 || index >= mappings.length) {
            throw new IndexOutOfBoundsException(
                    "segment " + index + " of " + mappings.length + " mappings");
        }
        return mappings[index];
    }

    /** Logical arena offset segment {@code index} starts at. */
    public long segmentLogicalStart(int index) {
        if (index < 0 || index >= logicalStarts.length) {
            throw new IndexOutOfBoundsException(
                    "segment " + index + " of " + logicalStarts.length + " mappings");
        }
        return logicalStarts[index];
    }

    /** Total logical size of the arena, summed over every mapping. */
    public long logicalSize() {
        return logicalSize;
    }

    // -----------------------------------------------------------------------
    // Header accessors, by name
    // -----------------------------------------------------------------------

    /** The raw {@code flags} word, arena bits and host protocol declaration. */
    public int flags() {
        return headerInt(OFF_FLAGS);
    }

    /** Whether the arena needs more than one host mapping. */
    public boolean segmented() {
        return (flags() & 1) != 0;
    }

    /** Bodies the last flush wrote (a slot index below this one is live). */
    public int bodyCount() {
        return headerInt(OFF_BODY_COUNT);
    }

    /** Colliders the last flush wrote (0 for an arena with no colliders). */
    public int colliderCount() {
        return headerInt(OFF_COLLIDER_COUNT);
    }

    /** Events pending in the event ring (0 for an arena with no event ring). */
    public int eventCount() {
        return headerInt(OFF_EVENT_COUNT);
    }

    /** Commands written and not yet drained; also the next slot to write. */
    public int cmdWrite() {
        return headerInt(OFF_CMD_WRITE);
    }

    /** Commands the drain rejected since the arena was created. */
    public int rejectedCount() {
        return headerInt(OFF_CMD_REJECTED);
    }

    /** Number of per-force-type entries the last step published. */
    public int forceLawCount() {
        return headerInt(OFF_FORCE_LAW_COUNT);
    }

    /** Body-slot stride in bytes (96 for a rigid-body arena, 256 for cosmos). */
    public int bodySlotStride() {
        return headerInt(OFF_BODY_SLOT_STRIDE);
    }

    /** Collider-slot stride in bytes (0 when the arena has no collider slots). */
    public int colliderSlotStride() {
        return headerInt(OFF_COLLIDER_SLOT_STRIDE);
    }

    /** Command-slot stride in bytes (64 for protocol v3). */
    public int cmdSlotStride() {
        return headerInt(OFF_CMD_SLOT_STRIDE);
    }

    /** Event-slot stride in bytes (0 when the arena has no event ring). */
    public int eventSlotStride() {
        return headerInt(OFF_EVENT_SLOT_STRIDE);
    }

    /** Capacity words, as the arena was created. */
    public int maxBodies() {
        return headerInt(OFF_MAX_BODIES);
    }

    /** Collider capacity (0 when the flavour has no collider slots). */
    public int maxColliders() {
        return headerInt(OFF_MAX_COLLIDERS);
    }

    /** Event-ring capacity (0 when the flavour has no event ring). */
    public int maxEvents() {
        return headerInt(OFF_MAX_EVENTS);
    }

    /** Command-ring capacity. */
    public int maxCommands() {
        return headerInt(OFF_MAX_COMMANDS);
    }

    /** Logical offset of the body handle map (0 = the arena has none). */
    public long bodyHandleMapOffset() {
        return headerLong(OFF_BODY_HANDLE_MAP);
    }

    /** Logical offset of the per-force-type report (0 = absent). */
    public long forceReportOffset() {
        return headerLong(OFF_FORCE_REPORT);
    }

    /** Logical offset of the integration-parameters region (0 = absent). */
    public long integrationParamsOffset() {
        return headerLong(OFF_INTEGRATION_PARAMS);
    }

    /** Logical offset of the force-summary region (0 = absent). */
    public long forceSummaryOffset() {
        return headerLong(OFF_FORCE_SUMMARY);
    }

    /** Logical offset of the command ring. */
    public long cmdRingOffset() {
        return headerLong(OFF_CMD_RING);
    }

    /** Logical offset of the event ring (0 = the arena has none). */
    public long eventRingOffset() {
        return headerLong(OFF_EVENT_RING);
    }

    /** Logical offset of the collider slots (0 = the arena has none). */
    public long colliderSlotsOffset() {
        return headerLong(OFF_COLLIDER_SLOTS);
    }

    /**
     * Logical offset of the first body slot: the base every {@link #bodySlot(int)}
     * view is computed from.
     *
     * <p>The arena publishes it in the header word at {@link #OFF_BODY_SLOTS}, so
     * a host reads it instead of deriving it from a header size it remembers.
     * Deriving it is how a host silently corrupts every pose read: the
     * rigid-body header grew from 128 to 160 bytes, so a host that kept
     * {@code base = 128} addresses the joint words as slot 0 and then reads each
     * body 32 bytes early -- the seqlock adds and all, so nothing throws.
     *
     * <p>The word exists only in a header wide enough to carry it. A legacy
     * 128-byte-header arena (such as {@code mps-cosmos}) has no field there --
     * the bytes at that offset are its body slot 0 -- so for it the body slots
     * start immediately after the {@link #LEGACY_HEADER_BYTES legacy} header. The
     * same fallback covers a mapping too short to hold the word, and a published
     * value of 0 (which no real arena produces, since a header occupies bytes).
     *
     * @return the logical arena offset of body slot 0
     */
    public long bodySlotsOffset() {
        // Only the rigid-body flavour publishes the frame-bearing header, and the
        // word has to be inside the mapping the header lives in.
        if (flavour == FLAVOUR_CORE && mappings[0].byteSize() >= OFF_BODY_SLOTS + 8L) {
            long published = headerLong(OFF_BODY_SLOTS);
            if (published > 0L) {
                return published;
            }
        }
        return LEGACY_HEADER_BYTES;
    }

    // -----------------------------------------------------------------------
    // Slots
    // -----------------------------------------------------------------------

    /**
     * The body-slot field offsets of the mapped flavour, in the order
     * {@code generation, pose, quat, linvel, angvel, extra}.
     *
     * <p>{@code quat} is {@link #BODY_SLOT_NO_FIELD} for both shipped flavours:
     * the slot carries the position and the two velocities, and never the
     * orientation. A host that needs the rotation asks the engine for it (the
     * command ring carries rotations host to engine only).
     */
    public int[] bodySlotLayout() {
        return (flavour == FLAVOUR_COSMOS ? COSMOS_BODY_SLOT : CORE_BODY_SLOT).clone();
    }

    /**
     * A view over body slot {@code bodyIndex}, {@link #bodySlotStride()} bytes
     * long.
     *
     * <p>The slot is addressed from the base the header publishes
     * ({@link #bodySlotsOffset()}), never from a header size this class
     * remembers. The view is a second address and length over the mapping;
     * nothing is copied. The slot stays valid as long as the arena does.
     */
    public NativeMemory bodySlot(int bodyIndex) {
        if (bodyIndex < 0) {
            throw new IllegalArgumentException("bodyIndex must be non-negative, got " + bodyIndex);
        }
        int stride = bodySlotStride();
        if (stride <= 0) {
            throw new IllegalStateException("the arena publishes a body slot stride of " + stride);
        }
        return view(bodySlotsOffset() + (long) bodyIndex * stride, stride);
    }

    /**
     * A view over command slot {@code commandIndex}, {@link #cmdSlotStride()}
     * bytes long.
     *
     * <p>The slot lives at {@code cmd_ring_offset + index * cmd_slot_stride} in
     * the logical arena; a host writes it and then publishes the index as
     * {@code cmd_write}.
     */
    public NativeMemory commandSlot(int commandIndex) {
        if (commandIndex < 0) {
            throw new IllegalArgumentException(
                    "commandIndex must be non-negative, got " + commandIndex);
        }
        int stride = cmdSlotStride();
        if (stride <= 0) {
            throw new IllegalStateException("the arena publishes a command slot stride of " + stride);
        }
        return view(cmdRingOffset() + (long) commandIndex * stride, stride);
    }

    /**
     * A view over {@code length} bytes at logical arena offset
     * {@code logicalOffset}, resolved through the mappings.
     *
     * @throws IndexOutOfBoundsException if the range is outside the arena, or
     *         crosses a segment boundary (the engine never splits a slot, so a
     *         crossing range is a host bug)
     */
    public NativeMemory view(long logicalOffset, long length) {
        if (logicalOffset < 0L || length < 0L || logicalOffset > logicalSize
                || length > logicalSize - logicalOffset) {
            throw new IndexOutOfBoundsException(
                    "arena range [" + logicalOffset + ", " + (logicalOffset + length)
                            + ") exceeds " + logicalSize);
        }
        for (int index = mappings.length - 1; index >= 0; index--) {
            long start = logicalStarts[index];
            if (logicalOffset < start) {
                continue;
            }
            NativeMemory mapping = mappings[index];
            long local = logicalOffset - start;
            if (length > mapping.byteSize() - local) {
                throw new IndexOutOfBoundsException(
                        "arena range [" + logicalOffset + ", " + (logicalOffset + length)
                                + ") crosses the boundary of segment " + index);
            }
            return mapping.view(local, length);
        }
        throw new IndexOutOfBoundsException("arena range [" + logicalOffset + ", "
                + (logicalOffset + length) + ") is outside every mapping");
    }

    // -----------------------------------------------------------------------
    // Commands
    // -----------------------------------------------------------------------

    /**
     * Declare the command-protocol version this host speaks.
     *
     * <p>The engine rejects every command batch when the declaration in header
     * {@code flags} bits 16..32 is missing or names another version -- reading a
     * slot layout the host did not write would invent forces and poses. The OR
     * leaves the arena's own flag bits alone and is idempotent, so calling it
     * once per frame costs one volatile read and usually no write.
     */
    public void declareProtocol() {
        NativeMemory header = mappings[0];
        int current = header.getIntVolatile(OFF_FLAGS);
        int declared = current | FLAGS_HANDSHAKE;
        if (declared != current) {
            header.putIntVolatile(OFF_FLAGS, declared);
        }
    }

    /**
     * Push one {@code AddForce} command: {@code (fx, fy, fz)} newtons applied at
     * the body's centre of mass.
     *
     * <p>The slot is written first and {@code cmd_write} is bumped afterwards
     * with a release-ordered store, which is the protocol's publication point:
     * the engine reads the index, then the slot, so a slot may never become
     * visible while it is still half written.
     *
     * <p>Arguments the command does not use are left as they were; the engine
     * ignores them by contract.
     *
     * @throws IllegalStateException if the command ring is full (the engine has
     *         not drained the previous batch yet), or if the arena is not the
     *         flavour this method's command numbering belongs to
     */
    public void pushForceCommand(int bodyIndex, double fx, double fy, double fz) {
        if (bodyIndex < 0) {
            throw new IllegalArgumentException("bodyIndex must be non-negative, got " + bodyIndex);
        }
        declareProtocol();
        NativeMemory header = mappings[0];
        int write = header.getIntVolatile(OFF_CMD_WRITE);
        int capacity = maxCommands();
        if (write < 0 || write >= capacity) {
            throw new IllegalStateException(
                    "command ring holds " + capacity + " slots and " + write
                            + " are pending; the engine has not drained the previous batch");
        }
        NativeMemory slot = commandSlot(write);
        slot.putInt(CMD_TYPE_OFFSET, CMD_ADD_FORCE);
        slot.putInt(CMD_BODY_OFFSET, bodyIndex);
        slot.putDouble(CMD_ARG_BASE, fx);
        slot.putDouble(CMD_ARG_BASE + CMD_ARG_STRIDE, fy);
        slot.putDouble(CMD_ARG_BASE + 2 * CMD_ARG_STRIDE, fz);
        // Publish: everything above is visible before the index that announces it.
        header.putIntOrdered(OFF_CMD_WRITE, write + 1);
    }

    // -----------------------------------------------------------------------
    // Body state (seqlock read side)
    // -----------------------------------------------------------------------

    /**
     * Read one body's pose into {@code out7} as
     * {@code {x, y, z, qx, qy, qz, qw}}, using the seqlock protocol the engine
     * writes under.
     *
     * <p>The protocol, exactly as the arena documents it:
     *
     * <ol>
     *   <li>read the generation counter (an {@code Acquire} load);</li>
     *   <li>if it is odd, a writer is inside the slot: retry;</li>
     *   <li>read the pose words;</li>
     *   <li>read the generation counter again: retry if it changed, or if it is
     *       odd. Otherwise the values read in step 3 are consistent.</li>
     * </ol>
     *
     * <p>{@code out7[3..7]} is the identity quaternion, because neither slot
     * publishes a rotation (see {@link #bodySlotLayout()}). The position is the
     * authoritative in-frame translation; the orientation lives inside the
     * engine and travels the other way, in a {@code SetPose} command.
     *
     * @param bodyIndex the arena index of the body
     * @param out7      a buffer of at least seven doubles
     * @return {@code true} when the slot holds a body and {@code out7} was
     *         filled; {@code false} when the slot is empty (generation 0 -- an
     *         unused slot, or a body whose containing domain is unloaded),
     *         in which case {@code out7} is untouched
     * @throws IllegalArgumentException if {@code out7} is too short
     * @throws IllegalStateException if the slot never became stable
     */
    public boolean readPose(int bodyIndex, double[] out7) {
        if (out7 == null || out7.length < 7) {
            throw new IllegalArgumentException("out7 must hold 7 doubles (x, y, z, qx, qy, qz, qw)");
        }
        NativeMemory slot = bodySlot(bodyIndex);
        int[] layout = bodySlotLayout();
        int generationOffset = layout[0];
        int poseOffset = layout[1];
        int quatOffset = layout[2];

        for (int attempt = 0; attempt < MAX_READ_ATTEMPTS; attempt++) {
            long before = slot.getLongVolatile(generationOffset);
            if (before != 0L && (before & 1L) == 0L) {
                double x = slot.getDouble(poseOffset);
                double y = slot.getDouble(poseOffset + 8L);
                double z = slot.getDouble(poseOffset + 16L);
                double qx = 0.0;
                double qy = 0.0;
                double qz = 0.0;
                double qw = 1.0;
                if (quatOffset >= 0) {
                    qx = slot.getDouble(quatOffset);
                    qy = slot.getDouble(quatOffset + 8L);
                    qz = slot.getDouble(quatOffset + 16L);
                    qw = slot.getDouble(quatOffset + 24L);
                }
                long after = slot.getLongVolatile(generationOffset);
                if (after == before && (after & 1L) == 0L) {
                    out7[0] = x;
                    out7[1] = y;
                    out7[2] = z;
                    out7[3] = qx;
                    out7[4] = qy;
                    out7[5] = qz;
                    out7[6] = qw;
                    return true;
                }
            } else if (before == 0L) {
                // Generation 0 is the documented "this slot holds no body"
                // marker: an unused slot, a cleared one, or a cosmos body whose
                // containing domain is unloaded. It is not a torn read.
                return false;
            }
            backoff(attempt);
        }
        throw new IllegalStateException(
                "body slot " + bodyIndex + " did not become stable in " + MAX_READ_ATTEMPTS
                        + " attempts; the writer is stuck or the arena is not being written by "
                        + "an engine this accessor understands");
    }

    /**
     * Yield the CPU between two seqlock attempts, then sleep once the spin budget
     * is spent.
     *
     * <p>{@code Thread.yield()} rather than {@code Thread.onSpinWait()}, which is
     * JDK 9+ and this class targets JDK 8 as well.
     */
    private static void backoff(int attempt) {
        if (attempt < SPIN_LIMIT) {
            Thread.yield();
            return;
        }
        try {
            Thread.sleep(1L);
        } catch (InterruptedException interrupted) {
            Thread.currentThread().interrupt();
        }
    }

    // -----------------------------------------------------------------------
    // Header plumbing
    // -----------------------------------------------------------------------

    /** The header always lives in the first mapping: the segment plan never splits it. */
    private int headerInt(int offset) {
        return mappings[0].getInt(offset);
    }

    private long headerLong(int offset) {
        return mappings[0].getLong(offset);
    }

    @Override
    public String toString() {
        return "SharedArena{flavour=" + (flavour == FLAVOUR_COSMOS ? "cosmos" : "rigid-body")
                + ", version=" + version
                + ", mappings=" + mappings.length
                + ", bodies=" + bodyCount() + "/" + maxBodies()
                + ", commands=" + cmdWrite() + "/" + maxCommands() + "}";
    }
}
