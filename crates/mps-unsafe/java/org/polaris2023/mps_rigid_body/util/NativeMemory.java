package org.polaris2023.mps_rigid_body.util;

import java.lang.reflect.Field;

/**
 * Bounds-checked view over a region of native memory, addressed through
 * {@code sun.misc.Unsafe}.
 *
 * <p>Offsets passed to the accessors are relative to {@link #address()}; the
 * caller owns the memory and must keep it alive for as long as this view is
 * used. Nothing here allocates, frees or copies native memory.
 *
 * <h2>Why {@code sun.misc.Unsafe} and not {@code java.lang.foreign}</h2>
 *
 * <p>This class is the third of the workspace's three access paths. The JNI
 * surface crosses the boundary once per value, {@code java.lang.foreign}
 * crosses it once per downcall, and a mapped arena needs neither: the bytes are
 * already in this process, so a plain load is the whole operation. That matters
 * most where a downcall is most expensive, and where {@code java.lang.foreign}
 * is not available at all.
 *
 * <h2>Supported JVMs</h2>
 *
 * <ul>
 *   <li><b>JDK 8.</b> {@code sun.misc.Unsafe} and its {@code theUnsafe} field
 *       are part of {@code rt.jar}; the reflective lookup below succeeds with
 *       no command-line flag and no warning. This is the main audience of the
 *       class: there is no {@code java.lang.foreign} before JDK 22, and
 *       {@code ByteBuffer.getDouble(index)} cannot read past 2 GiB or at an
 *       arbitrary address.</li>
 *   <li><b>JDK 9 - 15.</b> {@code sun.misc.Unsafe} moved into the
 *       {@code jdk.unsupported} module, which <em>exports</em> {@code sun.misc}
 *       but does not <em>open</em> it. The reflective lookup still succeeds; the
 *       JVM prints one "illegal reflective access" warning per run. Treat the
 *       warning as the migration signal, not as a failure.</li>
 *   <li><b>JDK 16 and later.</b> Strong encapsulation is the default, so
 *       {@code setAccessible(true)} on {@code theUnsafe} throws
 *       {@code InaccessibleObjectException} unless the host opens the package
 *       once, at launch:
 *       <pre>{@code --add-opens jdk.unsupported/sun.misc=ALL-UNNAMED}</pre>
 *       A few vendor builds ship the {@code sun.misc} package inside
 *       {@code java.base} instead; there the flag is
 *       {@code --add-opens java.base/sun.misc=ALL-UNNAMED}. The exception
 *       message this class throws names both spellings when the lookup fails,
 *       so a host can copy the right one out of its own stack trace.</li>
 *   <li><b>Android.</b> ART's libcore carries {@code sun.misc.Unsafe} as an
 *       ordinary class with no module system to open, so the lookup succeeds
 *       with no flag; the ordered/volatile accessors this class uses are the
 *       platform's own, and {@code Thread.yield()} (used by the arena's
 *       seqlock loop, in {@link SharedArena}) is supported on every API
 *       level.</li>
 * </ul>
 *
 * <p>The bootstrap is reflective on purpose: referencing
 * {@code sun.misc.Unsafe.theUnsafe} directly would fail to compile on a JDK
 * that hides the field (and on any toolchain that refuses the internal
 * {@code sun.misc} package), which would make this file uncompilable exactly on
 * the platforms that most need it.
 */
public final class NativeMemory {
    private static final sun.misc.Unsafe UNSAFE;

    static {
        try {
            Field field = sun.misc.Unsafe.class.getDeclaredField("theUnsafe");
            field.setAccessible(true);
            UNSAFE = (sun.misc.Unsafe) field.get(null);
        } catch (ReflectiveOperationException | RuntimeException error) {
            throw new IllegalStateException(
                    "sun.misc.Unsafe.theUnsafe is not reachable; on JDK 16+ launch the JVM with "
                            + "--add-opens jdk.unsupported/sun.misc=ALL-UNNAMED "
                            + "(or --add-opens java.base/sun.misc=ALL-UNNAMED on a JDK whose "
                            + "sun.misc package lives in java.base)",
                    error);
        }
    }

    private final long address;
    private final long byteSize;

    /**
     * A view over {@code byteSize} bytes starting at {@code address}.
     *
     * @param address  the start of the region, as a native address
     * @param byteSize the length of the region in bytes; must be positive
     * @throws IllegalArgumentException if the address is zero or the size is not
     *         positive
     */
    public NativeMemory(long address, long byteSize) {
        if (address == 0L) {
            throw new IllegalArgumentException("native address is null");
        }
        if (byteSize <= 0L) {
            throw new IllegalArgumentException("byteSize must be positive, got " + byteSize);
        }
        this.address = address;
        this.byteSize = byteSize;
    }

    /** The start address of this view. */
    public long address() {
        return address;
    }

    /** The length of this view in bytes. */
    public long byteSize() {
        return byteSize;
    }

    /**
     * A view over {@code length} bytes of the same memory, starting
     * {@code offset} bytes into this one.
     *
     * <p>The returned view does not own anything: it is a second address and
     * length over memory this view already describes, which is how one arena
     * mapping is chopped into a header view, a body-slot view per body, and a
     * command-slot view per command without an allocation per access.
     *
     * @throws IndexOutOfBoundsException if the range is not fully inside this
     *         view
     */
    public NativeMemory view(long offset, long length) {
        if (offset < 0L || length < 0L || offset > byteSize || length > byteSize - offset) {
            throw new IndexOutOfBoundsException(
                    "view [" + offset + ", " + (offset + length) + ") exceeds " + byteSize);
        }
        return new NativeMemory(address + offset, length);
    }

    /**
     * Copy {@code length} bytes between two ranges of this view.
     *
     * <p>The ranges may overlap; {@code sun.misc.Unsafe.copyMemory} has
     * {@code memmove} semantics, so a host may slide a record within its slot.
     */
    public void copyMemory(long sourceOffset, long destinationOffset, long length) {
        if (length < 0L) {
            throw new IllegalArgumentException("length must be non-negative, got " + length);
        }
        long source = checkedOffset(sourceOffset, length);
        long destination = checkedOffset(destinationOffset, length);
        UNSAFE.copyMemory(source, destination, length);
    }

    private long checkedOffset(long offset, long width) {
        if (offset < 0L || width < 0L || offset > byteSize || width > byteSize - offset) {
            throw new IndexOutOfBoundsException(
                    "offset " + offset + " (width " + width + ") exceeds " + byteSize);
        }
        return address + offset;
    }

    // -----------------------------------------------------------------------
    // Plain (unordered, non-volatile) access
    // -----------------------------------------------------------------------

    public boolean getBool(long offset) {
        return getByte(offset) != 0;
    }

    public byte getByte(long offset) {
        return UNSAFE.getByte(checkedOffset(offset, 1L));
    }

    public short getShort(long offset) {
        return UNSAFE.getShort(checkedOffset(offset, 2L));
    }

    public int getInt(long offset) {
        return UNSAFE.getInt(checkedOffset(offset, 4L));
    }

    public long getLong(long offset) {
        return UNSAFE.getLong(checkedOffset(offset, 8L));
    }

    public float getFloat(long offset) {
        return UNSAFE.getFloat(checkedOffset(offset, 4L));
    }

    public double getDouble(long offset) {
        return UNSAFE.getDouble(checkedOffset(offset, 8L));
    }

    public void putBool(long offset, boolean value) {
        putByte(offset, (byte) (value ? 1 : 0));
    }

    public void putByte(long offset, byte value) {
        UNSAFE.putByte(checkedOffset(offset, 1L), value);
    }

    public void putShort(long offset, short value) {
        UNSAFE.putShort(checkedOffset(offset, 2L), value);
    }

    public void putInt(long offset, int value) {
        UNSAFE.putInt(checkedOffset(offset, 4L), value);
    }

    public void putLong(long offset, long value) {
        UNSAFE.putLong(checkedOffset(offset, 8L), value);
    }

    public void putFloat(long offset, float value) {
        UNSAFE.putFloat(checkedOffset(offset, 4L), value);
    }

    public void putDouble(long offset, double value) {
        UNSAFE.putDouble(checkedOffset(offset, 8L), value);
    }

    // -----------------------------------------------------------------------
    // Ordering-aware access
    //
    // An arena is memory two threads share - the host writes commands, the
    // engine writes state - so the few words that publish a batch have to carry
    // an ordering. Everything else stays on the plain accessors above.
    // -----------------------------------------------------------------------

    /**
     * A volatile (acquire-ordered) int read.
     *
     * <p>Used for the words the engine publishes with a release store: the
     * arena's header counters and the seqlock generation of a body slot.
     */
    public int getIntVolatile(long offset) {
        return UNSAFE.getIntVolatile(null, checkedOffset(offset, 4L));
    }

    /**
     * A volatile (release-ordered) int write.
     *
     * <p>Publishing with this makes every earlier plain store visible before the
     * word itself becomes visible, which is what the arena's protocol assumes.
     */
    public void putIntVolatile(long offset, int value) {
        UNSAFE.putIntVolatile(null, checkedOffset(offset, 4L), value);
    }

    /**
     * An ordered ("lazy", store-release) int write.
     *
     * <p>The store is not reordered with earlier stores, but it is not a full
     * store barrier either: this is the cheap publish, and it is what the arena
     * protocol asks for when it says "bump {@code cmd_write} with a
     * release-ordered write". On JDK 8 the same operation is spelled
     * {@code Unsafe.putOrderedInt}; that name is used here so the call compiles
     * and behaves identically on every supported JVM.
     */
    public void putIntOrdered(long offset, int value) {
        UNSAFE.putOrderedInt(null, checkedOffset(offset, 4L), value);
    }

    /** A volatile (acquire-ordered) long read, the 8-byte twin of {@link #getIntVolatile}. */
    public long getLongVolatile(long offset) {
        return UNSAFE.getLongVolatile(null, checkedOffset(offset, 8L));
    }

    /** A volatile (release-ordered) long write, the 8-byte twin of {@link #putIntVolatile}. */
    public void putLongVolatile(long offset, long value) {
        UNSAFE.putLongVolatile(null, checkedOffset(offset, 8L), value);
    }

    @Override
    public String toString() {
        return "NativeMemory{byteSize=" + byteSize + "}";
    }
}
