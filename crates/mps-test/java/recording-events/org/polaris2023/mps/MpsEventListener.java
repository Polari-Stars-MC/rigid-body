package org.polaris2023.mps;

/**
 * Push callbacks for collision and contact-force events (s109).
 *
 * <p>Register an implementation with
 * {@code MPSNative.worldSetCollisionListener(world, listener)} or
 * {@code MPSNative.worldSetContactForceListener(world, listener)}. The native
 * side pins the object with a JNI global reference, resolves the interface
 * method once, and calls it from inside {@code worldStep} on the thread that
 * drives the step - the same way a native host receives
 * {@code world_register_collision_callback}. Both methods therefore run on the
 * physics thread, before {@code worldStep} returns.</p>
 *
 * <p>Two rules apply to the body of a callback:</p>
 * <ul>
 *   <li>It must not call back into any {@code MPSNative} entry that takes the
 *       world gate ({@code worldStep}, a {@code *Set*}/insert/mutation entry, or
 *       a {@code *Query*} entry). Such a nested call is refused, not queued:
 *       record the event and process it after {@code worldStep} returns.</li>
 *   <li>It must not block for long. The callback runs inside the step, so every
 *       microsecond it spends stalls the simulation.</li>
 * </ul>
 *
 * <p>An exception thrown out of a callback is printed by the JVM
 * ({@code ExceptionDescribe}) and cleared: it never unwinds into native code,
 * and the step continues without that one event.</p>
 *
 * <p>Registering a second listener for the same event replaces the first one.
 * Passing {@code null} unregisters that event kind, and
 * {@code MPSNative.worldClearEventListeners(world)} unregisters both.
 * {@code worldDestroy} releases both automatically.</p>
 *
 * <p>Registering a listener switches the world to the {@code Both} dispatch
 * mode: callbacks fire <em>and</em> the polling queues keep recording, so a host
 * that polls through {@code worldGetCollisionEvents} is unaffected. Clearing the
 * listeners restores the default {@code Poll} mode.</p>
 */
public interface MpsEventListener {
    /**
     * A collision started ({@code started != 0}) or stopped ({@code started == 0}).
     *
     * @param collider1 packed first collider handle
     * @param collider2 packed second collider handle
     * @param started   1 when the pair started touching, 0 when it stopped
     */
    default void onCollision(long collider1, long collider2, int started) {}

    /**
     * A contact pair produced forces above its collider's threshold.
     *
     * <p>The argument list mirrors the native
     * {@code ContactForceEventRecord}: the two collider handles, the total force
     * vector and its magnitude, the direction of the strongest contact force and
     * that force's magnitude.</p>
     *
     * @param collider1              packed first collider handle
     * @param collider2              packed second collider handle
     * @param totalForceX            total force, x component
     * @param totalForceY            total force, y component
     * @param totalForceZ            total force, z component
     * @param totalForceMagnitude    magnitude of {@code totalForce}
     * @param maxForceDirectionX     strongest force direction, x component
     * @param maxForceDirectionY     strongest force direction, y component
     * @param maxForceDirectionZ     strongest force direction, z component
     * @param maxForceMagnitude      magnitude of the strongest contact force
     */
    default void onContactForce(long collider1, long collider2,
            double totalForceX, double totalForceY, double totalForceZ,
            double totalForceMagnitude,
            double maxForceDirectionX, double maxForceDirectionY,
            double maxForceDirectionZ, double maxForceMagnitude) {}
}
