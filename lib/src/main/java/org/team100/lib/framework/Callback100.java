package org.team100.lib.framework;

import java.util.concurrent.atomic.AtomicLong;

import org.team100.lib.coherence.Takt;
import org.team100.lib.logging.Level;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.DoubleLogger;
import org.wpilib.system.RobotController;

/**
 * A periodic callback with scheduling metadata.
 *
 * Each callback tracks its target function, period, and next expiration time.
 * After execution,
 * the expiration time is automatically advanced by full periods to maintain
 * precise timing even
 * when execution is delayed.
 */
public class Callback100 implements Comparable<Callback100> {
    /** Source of unique callback ids. */
    private static final AtomicLong s_nextId = new AtomicLong(1);

    /** The function to execute when the callback fires. */
    public final Runnable func;

    /** The period at which to run the callback in nanoseconds. */
    public final long period;

    /** The next scheduled execution time in monotonic timestamp nanoseconds. */
    public long expirationTime;

    /**
     * The unique id for this callback to allow callbacks to be tracked and removed
     * from the queue
     * throughout robot operation.
     */
    private final long id;
    private final DoubleLogger logger;

    /**
     * Construct a callback container.
     *
     * @param func      The callback to run.
     * @param startTime The common starting point for all callback scheduling in
     *                  nanoseconds.
     * @param period    The period at which to run the callback in nanoseconds.
     * @param offset    The offset from the common starting time in nanoseconds.
     */
    public Callback100(LoggerFactory parent, Runnable func, long startTime, long period, long offset, String name) {
        this.func = func;
        this.period = period;
        this.expirationTime = startTime
                + offset
                + (1 + (RobotController.getMonotonicTime() - startTime - offset) / this.period)
                        * this.period;
        this.id = s_nextId.getAndIncrement();
        this.logger = parent.doubleLogger(Level.COMP, "duration (s)/" + name);
    }

    /**
     * Construct a callback container.
     *
     * @param func          The callback to run.
     * @param timestamp     The common starting point for all callback scheduling in
     *                      nanoseconds.
     * @param periodSeconds The period at which to run the callback in seconds.
     * @param offsetSeconds The offset from the common starting time in seconds.
     */
    public Callback100(LoggerFactory parent, Runnable func, long timestamp, double periodSeconds, double offsetSeconds,
            String name) {
        this(parent, func, timestamp, (long) (periodSeconds * 1e9), (long) (offsetSeconds * 1e9), name);
    }

    /**
     * Construct a callback container.
     *
     * @param func          The callback to run.
     * @param timestamp     The common starting point for all callback scheduling in
     *                      nanoseconds.
     * @param periodSeconds The period at which to run the callback in seconds.
     */
    public Callback100(LoggerFactory parent, Runnable func, long timestamp, double periodSeconds, String name) {
        this(parent, func, timestamp, (long) (periodSeconds * 1e9), 0, name);
    }

    public void run() {
        double startWaitingS = Takt.actual();
        func.run();
        double endWaitingS = Takt.actual();
        double durationS = endWaitingS - startWaitingS;
        this.logger.log(() -> durationS);
    }

    /**
     * Compares callbacks based on their stable identity.
     *
     * @param rhs The object to compare against.
     * @return true if rhs is the same Callback (same id).
     */
    @Override
    public boolean equals(Object rhs) {
        return rhs instanceof Callback100 callback && id == callback.id;
    }

    /**
     * Returns a hash code based on the stable identity.
     *
     * @return hash code for this callback.
     */
    @Override
    public int hashCode() {
        return Long.hashCode(id);
    }

    /**
     * Compares this callback to another based on expiration time.
     *
     * <p>
     * Callbacks with earlier expiration times are considered "less than" those with
     * later
     * expiration times. This ordering is used by the priority queue to determine
     * execution order.
     *
     * @param rhs The callback to compare to.
     * @return negative if this expires before rhs, positive if after, zero if
     *         equal.
     */
    @Override
    public int compareTo(Callback100 rhs) {
        // Elements with sooner expiration times are sorted as lesser. The head of
        // Java's PriorityQueue is the least element.
        int expTimeDiff = Long.compare(expirationTime, rhs.expirationTime);
        return expTimeDiff != 0 ? expTimeDiff : Long.compare(id, rhs.id);
    }
}