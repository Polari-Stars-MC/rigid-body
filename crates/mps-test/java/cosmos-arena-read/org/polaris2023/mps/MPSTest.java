package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.util.Arrays;

import static org.polaris2023.mps.MPSNative.*;

/**
 * Program half of the cosmos-arena-read JNI smoke fixture: the host side of the
 * version-5 arena reader contract.
 *
 * <p>Every number below is read through the offsets the arena publishes, the way
 * a renderer does it: the header first, the body slots from the published stride,
 * the changed bit out of the slot's flags word, and the whole read set inside a
 * pair of frame-generation reads. Nothing here trusts a Rust-side writer test -
 * the point is that the published wire format is readable and coherent from
 * outside the engine.
 *
 * <p>Field offsets are the ones {@code mps-unsafe}'s {@code SharedArena} accessor
 * publishes for the cosmos flavour; the fixture uses {@code java.lang.foreign}
 * directly over the mapped arena instead of that helper.
 */
public final class MPSTest {
    // ── Header wire format (the offsets a host reads) ───────────────────
    private static final long OFF_MAGIC = 0;
    private static final long OFF_VERSION = 8;
    private static final long OFF_FLAGS = 12;
    private static final long OFF_MAX_COMMANDS = 28;
    private static final long OFF_BODY_COUNT = 32;
    private static final long OFF_CMD_WRITE = 44;
    private static final long OFF_BODY_SLOT_STRIDE = 48;
    private static final long OFF_CMD_SLOT_STRIDE = 56;
    private static final long OFF_CMD_RING = 96;
    private static final long OFF_FRAME_GENERATION = 112;
    private static final long OFF_CMD_REJECTED = 124;

    /**
     * Bytes of the regional header, i.e. the base of body slot 0.
     *
     * <p>A cosmos header is the 128-byte regional one: it publishes no
     * {@code body_slots} word (that word would sit at 152, which is inside slot
     * 0), so the base is the header size itself.
     */
    private static final long HEADER_BYTES = 128;

    // ── Body slot wire format ──────────────────────────────────────────
    private static final long SLOT_GENERATION = 0;
    private static final long SLOT_POSE = 8;
    private static final long SLOT_FLAGS = 152;
    /** Slot {@code flags} bit 0: the payload differs from the previous frame. */
    private static final int BODY_SLOT_FLAG_CHANGED = 1;
    /** The stride version 5 publishes; the fixture also reads it out of the header. */
    private static final long BODY_SLOT_STRIDE = 256;

    // ── Published constants ────────────────────────────────────────────
    /** ASCII {@code COSMAREN}: the cosmos arena magic. */
    private static final long MAGIC_COSMOS = 0x434F534D4152454EL;
    /** Layout version this fixture speaks; header offset 8. */
    private static final int COSMOS_ARENA_VERSION = 5;
    /**
     * Version of the {@code cosmos.h} symbol surface these declarations were
     * written against. Deliberately separate from {@link #COSMOS_ARENA_VERSION}:
     * the arena layout and the ABI are versioned independently, and the fixture
     * exists to keep that distinction honest from the Java side.
     */
    private static final int COSMOS_ABI_VERSION = 7;

    // ── Command protocol v3 (host to engine) ───────────────────────────
    private static final int PROTOCOL_VERSION = 3;
    private static final int PROTOCOL_SHIFT = 16;
    private static final long CMD_TYPE_OFFSET = 0;
    private static final long CMD_BODY_OFFSET = 4;
    private static final long CMD_ARG_BASE = 8;
    private static final long CMD_ARG_STRIDE = 8;
    private static final int CMD_SET_VELOCITY = 2;
    private static final int CMD_SLEEP = 7;

    private static final int MAX_BODIES = 64;
    private static final int MAX_COMMANDS = 64;
    /** {@code abiLastErrorCode} for a refused argument; mirrors {@code ERR_INVALID_ARGUMENT}. */
    private static final int ERR_INVALID_ARGUMENT = 2;
    private static final int UNPUBLISHED_SLOT = 5;
    private static final int MAX_READ_ATTEMPTS = 64;
    private static final double DT = 1.0 / 60.0;
    private static final long MIN_ARENA_BYTES = HEADER_BYTES + MAX_BODIES * BODY_SLOT_STRIDE;

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    /**
     * One coherent read of the whole frame: the generation, the body count and,
     * per requested slot, its generation and its flags word.
     *
     * <p>Coherent means the generation was even before the read set, no slot was
     * caught mid-write, and the generation was even and unchanged after it. A
     * rapport that does not satisfy all three describes two steps spliced
     * together, so the read is retried.
     */
    private static final class Frame {
        private long generation;
        private int bodyCount;
        private final long[] slotGenerations;
        private final int[] slotFlags;

        private Frame(int slots) {
            this.slotGenerations = new long[slots];
            this.slotFlags = new int[slots];
        }
    }

    private static long frameGeneration(MemorySegment arena) {
        return arena.get(ValueLayout.JAVA_LONG, OFF_FRAME_GENERATION);
    }

    /**
     * Read one frame, retrying until the generation brackets the read set
     * honestly. Fails loudly when no coherent pair turns up: a fixture that
     * silently accepted a torn read would prove nothing about the writer.
     */
    private static Frame readFrame(MemorySegment arena, int... slotIndices) {
        long base = arena.get(ValueLayout.JAVA_INT, OFF_BODY_SLOT_STRIDE) & 0xFFFF_FFFFL;
        check(base > 0, "the header must publish a body slot stride, got " + base);
        for (int attempt = 0; attempt < MAX_READ_ATTEMPTS; attempt++) {
            long before = frameGeneration(arena);
            if ((before & 1L) != 0L) {
                continue;
            }
            Frame frame = new Frame(slotIndices.length);
            frame.generation = before;
            frame.bodyCount = arena.get(ValueLayout.JAVA_INT, OFF_BODY_COUNT);
            boolean torn = false;
            for (int index = 0; index < slotIndices.length; index++) {
                long slot = HEADER_BYTES + (long) slotIndices[index] * base;
                long slotBefore = arena.get(ValueLayout.JAVA_LONG, slot + SLOT_GENERATION);
                int flags = arena.get(ValueLayout.JAVA_INT, slot + SLOT_FLAGS);
                long slotAfter = arena.get(ValueLayout.JAVA_LONG, slot + SLOT_GENERATION);
                // Generation 0 is the documented "no frame published this slot"
                // marker; it is stable by definition and must read as unchanged.
                if (slotBefore != 0L && (slotBefore & 1L) != 0L) {
                    torn = true;
                    break;
                }
                if (slotBefore != slotAfter) {
                    torn = true;
                    break;
                }
                frame.slotGenerations[index] = slotBefore;
                frame.slotFlags[index] = flags;
            }
            if (torn) {
                continue;
            }
            long after = frameGeneration(arena);
            if (after != before || (after & 1L) != 0L) {
                continue;
            }
            return frame;
        }
        throw new AssertionError(
                "the frame generation never bracketed a coherent read set in "
                        + MAX_READ_ATTEMPTS + " attempts");
    }

    /** Seqlock read of one body's pose, so "quiescent" can be shown, not just claimed. */
    private static double[] readPose(MemorySegment arena, int slotIndex) {
        long base = arena.get(ValueLayout.JAVA_INT, OFF_BODY_SLOT_STRIDE) & 0xFFFF_FFFFL;
        long slot = HEADER_BYTES + (long) slotIndex * base;
        for (int attempt = 0; attempt < MAX_READ_ATTEMPTS; attempt++) {
            long before = arena.get(ValueLayout.JAVA_LONG, slot + SLOT_GENERATION);
            if (before == 0L) {
                return new double[] {Double.NaN, Double.NaN, Double.NaN};
            }
            if ((before & 1L) != 0L) {
                continue;
            }
            double x = arena.get(ValueLayout.JAVA_DOUBLE, slot + SLOT_POSE);
            double y = arena.get(ValueLayout.JAVA_DOUBLE, slot + SLOT_POSE + 8);
            double z = arena.get(ValueLayout.JAVA_DOUBLE, slot + SLOT_POSE + 16);
            long after = arena.get(ValueLayout.JAVA_LONG, slot + SLOT_GENERATION);
            if (after == before && (after & 1L) == 0L) {
                return new double[] {x, y, z};
            }
        }
        throw new AssertionError("body slot " + slotIndex + " never became stable");
    }

    /** OR the command-protocol version into header flags, as the protocol requires. */
    private static void declareProtocol(MemorySegment arena) {
        int flags = arena.get(ValueLayout.JAVA_INT, OFF_FLAGS);
        arena.set(ValueLayout.JAVA_INT, OFF_FLAGS, flags | (PROTOCOL_VERSION << PROTOCOL_SHIFT));
    }

    /** Push one command into the ring: slot first, then the announced write index. */
    private static void pushCommand(MemorySegment arena, int bodyIndex, int type, double... args) {
        int write = arena.get(ValueLayout.JAVA_INT, OFF_CMD_WRITE);
        int capacity = arena.get(ValueLayout.JAVA_INT, OFF_MAX_COMMANDS);
        check(write >= 0 && write < capacity,
                "the command ring holds " + capacity + " slots and " + write + " are pending");
        long ring = arena.get(ValueLayout.JAVA_LONG, OFF_CMD_RING);
        long stride = arena.get(ValueLayout.JAVA_INT, OFF_CMD_SLOT_STRIDE) & 0xFFFF_FFFFL;
        check(ring > 0L && stride > 0L, "the header must publish a command ring");
        long slot = ring + (long) write * stride;
        arena.set(ValueLayout.JAVA_INT, slot + CMD_TYPE_OFFSET, type);
        arena.set(ValueLayout.JAVA_INT, slot + CMD_BODY_OFFSET, bodyIndex);
        for (int index = 0; index < args.length; index++) {
            arena.set(ValueLayout.JAVA_DOUBLE, slot + CMD_ARG_BASE + (long) index * CMD_ARG_STRIDE,
                    args[index]);
        }
        arena.set(ValueLayout.JAVA_INT, OFF_CMD_WRITE, write + 1);
    }

    private static void insert(long world, double px, double py, double pz,
            double vx, double vy, double vz) {
        long builder = cosmosSatelliteBuilder(1000.0, px, py, pz, vx, vy, vz, 0.1);
        check(builder != 0, "satellite builder failed, error " + abiLastErrorCode());
        long body = cosmosWorldInsertBody(world, builder);
        check(body != 0, "body insert failed, error " + abiLastErrorCode());
    }

    public static void main(String[] args) {
        System.load(args[0]);
        // The ABI self-check a host runs before it trusts any constant below:
        // `abiVersion()` reports the mps-ffm probe's version, not this surface's.
        int abi = cosmosAbiVersion();
        check(abi == COSMOS_ABI_VERSION,
                "the cosmos ABI must be version " + COSMOS_ABI_VERSION + ", got " + abi);
        // orbitIntegration = 1 keeps the explicit (Verlet) path; no gravity source
        // is registered, so the only motion in this fixture is the velocity given
        // to a builder -- the changed bit then tracks exactly one thing.
        long world = cosmosWorldCreate(1.0, 4, 0, 1, 1, 0.0);
        check(world != 0, "cosmos world creation failed, error " + abiLastErrorCode());
        try (Arena confined = Arena.ofConfined()) {
            MemorySegment addressOut = confined.allocate(8);
            MemorySegment sizeOut = confined.allocate(8);
            // A negative capacity is a bad argument, not "an empty arena": the JNI
            // layer refuses it before the C entry sees it, so the call answers
            // false with a code and the world is left without an arena - a host
            // that mapped segment 0 anyway would be mapping nothing.
            check(!cosmosWorldCreateSharedArena(world, -1, MAX_COMMANDS,
                    addressOut.address(), sizeOut.address()),
                    "a negative body capacity must be rejected");
            check(abiLastErrorCode() == ERR_INVALID_ARGUMENT,
                    "the rejected capacity must report ERR_INVALID_ARGUMENT, got "
                            + abiLastErrorCode());
            check(cosmosWorldGetSharedArenaSegmentCount(world) == 0,
                    "a rejected capacity must not create an arena");
            check(cosmosWorldCreateSharedArena(world, MAX_BODIES, MAX_COMMANDS,
                    addressOut.address(), sizeOut.address()),
                    "arena create failed, error " + abiLastErrorCode());
            long address = addressOut.get(ValueLayout.JAVA_LONG, 0);
            long size = sizeOut.get(ValueLayout.JAVA_LONG, 0);
            check(address != 0L, "the arena reported no base address");
            check(size >= MIN_ARENA_BYTES,
                    "a " + MAX_BODIES + "-body arena must be at least " + MIN_ARENA_BYTES
                            + " bytes, got " + size);
            check(cosmosWorldGetSharedArenaSegmentCount(world) == 1,
                    "this small arena must fit one segment");
            MemorySegment arena = MemorySegment.ofAddress(address).reinterpret(size);
            run(world, arena);
        } finally {
            cosmosWorldDestroySharedArena(world);
            cosmosWorldDestroy(world);
        }
        System.out.println("JNI cosmos arena reader smoke test passed");
    }

    private static void run(long world, MemorySegment arena) {
        // ── The header, through the published offsets ───────────────────
        check(arena.get(ValueLayout.JAVA_LONG, OFF_MAGIC) == MAGIC_COSMOS,
                "the arena must start with the COSMAREN magic");
        int version = arena.get(ValueLayout.JAVA_INT, OFF_VERSION);
        check(version == COSMOS_ARENA_VERSION,
                "the arena must be layout version " + COSMOS_ARENA_VERSION + ", got " + version);
        long stride = arena.get(ValueLayout.JAVA_INT, OFF_BODY_SLOT_STRIDE) & 0xFFFF_FFFFL;
        check(stride >= SLOT_FLAGS + 4,
                "a " + stride + "-byte slot cannot carry the flags word at " + SLOT_FLAGS);
        long capacity = arena.get(ValueLayout.JAVA_INT, OFF_MAX_COMMANDS);
        check(capacity >= MAX_COMMANDS,
                "max commands must be published as at least " + MAX_COMMANDS + ", got " + capacity);

        // The generation between steps: no writer runs, so it is even and does not
        // move. Two reads, because one even value could be a coincidence.
        long idleGeneration = frameGeneration(arena);
        check((idleGeneration & 1L) == 0L,
                "the generation must be even between steps, got " + idleGeneration);
        check(frameGeneration(arena) == idleGeneration,
                "the generation must not move between steps");

        // Nothing has been published at all, so the count is zero and every slot -
        // including one a later frame will fill - reads as an empty slot.
        Frame empty = readFrame(arena, 0, UNPUBLISHED_SLOT);
        check(empty.bodyCount == 0,
                "no frame has been published, so the body count must be 0, got "
                        + empty.bodyCount);
        check(empty.slotGenerations[0] == 0L && empty.slotFlags[0] == 0,
                "an unpublished slot must read generation 0 and flags 0");
        check(empty.slotGenerations[1] == 0L && empty.slotFlags[1] == 0,
                "a slot no frame will ever publish must read 0");

        // ── Two bodies: slot 0 moves, slot 1 does not ───────────────────
        insert(world, 0, 0, 0, 0, 10, 0);
        insert(world, 100, 0, 0, 0, 0, 0);

        check(cosmosWorldStep(world, DT) > 0, "the first step must advance");
        Frame first = readFrame(arena, 0, 1, UNPUBLISHED_SLOT);
        check(first.bodyCount == 2, "two bodies must be published, got " + first.bodyCount);
        check((first.generation & 1L) == 0L, "the generation must be even between steps");
        check(first.generation > empty.generation,
                "the generation must advance with a published frame: " + empty.generation
                        + " -> " + first.generation);
        check(first.slotGenerations[0] != 0L && first.slotGenerations[1] != 0L,
                "both live slots must carry a published generation, got "
                        + first.slotGenerations[0] + " and " + first.slotGenerations[1]);
        // A slot's first published frame differs from the empty slot it replaces, so
        // the changed bit is set on both bodies here; the frame after is where the
        // bodies start to disagree.
        check((first.slotFlags[0] & BODY_SLOT_FLAG_CHANGED) != 0
                        && (first.slotFlags[1] & BODY_SLOT_FLAG_CHANGED) != 0,
                "a slot's first published frame must report the change against the empty slot,"
                        + " got " + first.slotFlags[0] + " and " + first.slotFlags[1]);
        check(first.slotFlags[2] == 0,
                "a slot past the body count must keep reporting 0, got " + first.slotFlags[2]);

        check(cosmosWorldStep(world, DT) > 0, "the second step must advance");
        Frame moved = readFrame(arena, 0, 1, UNPUBLISHED_SLOT);
        check(moved.generation > first.generation,
                "every published frame must bump the generation: " + first.generation + " -> "
                        + moved.generation);
        check((moved.slotFlags[0] & BODY_SLOT_FLAG_CHANGED) != 0,
                "the body that moved must report the changed bit, flags " + moved.slotFlags[0]);
        check(moved.slotFlags[1] == 0,
                "the body that did not move must report 0, flags " + moved.slotFlags[1]);
        check(moved.slotFlags[2] == 0,
                "the unpublished slot must still report 0, flags " + moved.slotFlags[2]);

        // ── Quiesce slot 0 through the command ring, the way a host does ──
        declareProtocol(arena);
        pushCommand(arena, 0, CMD_SET_VELOCITY, 0.0, 0.0, 0.0);
        pushCommand(arena, 0, CMD_SLEEP);
        check(cosmosWorldStep(world, DT) > 0, "the quiesce step must advance");
        Frame quiesced = readFrame(arena, 0, UNPUBLISHED_SLOT);
        check(arena.get(ValueLayout.JAVA_INT, OFF_CMD_REJECTED) == 0,
                "the command batch must be applied, rejected "
                        + arena.get(ValueLayout.JAVA_INT, OFF_CMD_REJECTED));
        // The quiesce frame itself still changes the payload (velocity 10 -> 0, the
        // sleeping word 0 -> 1), so the changed bit describes it truthfully.
        check((quiesced.slotFlags[0] & BODY_SLOT_FLAG_CHANGED) != 0,
                "the frame that stopped the body must report the changed bit, flags "
                        + quiesced.slotFlags[0]);
        double[] paused = readPose(arena, 0);

        check(cosmosWorldStep(world, DT) > 0, "the quiet step must advance");
        Frame quiet = readFrame(arena, 0, 1, UNPUBLISHED_SLOT);
        double[] later = readPose(arena, 0);
        check(Arrays.equals(paused, later),
                "the quiescent body must not move: " + Arrays.toString(paused) + " -> "
                        + Arrays.toString(later));
        check((quiet.slotFlags[0] & BODY_SLOT_FLAG_CHANGED) == 0,
                "the step after quiescence must report no change, flags " + quiet.slotFlags[0]);
        check(quiet.slotFlags[1] == 0,
                "the still body must keep reporting 0, flags " + quiet.slotFlags[1]);
        check(quiet.slotFlags[2] == 0,
                "the unpublished slot must keep reporting 0, flags " + quiet.slotFlags[2]);
        check((quiet.generation & 1L) == 0L,
                "the generation must be even again after the step, got " + quiet.generation);
        check(quiet.generation > quiesced.generation,
                "the quiet frame must still bump the generation: " + quiesced.generation + " -> "
                        + quiet.generation);
    }
}
