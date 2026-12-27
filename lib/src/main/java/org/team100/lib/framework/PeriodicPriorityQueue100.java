package org.team100.lib.framework;

import java.util.Collection;
import java.util.PriorityQueue;

import org.team100.lib.coherence.Takt;
import org.team100.lib.logging.Level;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.DoubleLogger;
import org.team100.lib.logging.Logging;
import org.wpilib.hardware.hal.NotifierJNI;
import org.wpilib.system.RobotController;
import org.wpilib.util.WPIUtilJNI;

/**
 * A priority queue for scheduling periodic callbacks based on their next
 * execution time.
 *
 * This class manages a collection of periodic callbacks that execute at
 * specified intervals.
 * Callbacks are scheduled using monotonic timestamps and automatically
 * rescheduled after execution
 * to maintain their periodic behavior. The queue uses a priority heap to
 * efficiently determine the
 * next callback to execute.
 *
 * This is an internal scheduling primitive used by robot frameworks like
 * TimedRobot.
 */
public class PeriodicPriorityQueue100 {
    /** Internal priority queue ordered by callback expiration times. */
    private final PriorityQueue<Callback100> m_queue;
    protected final LoggerFactory m_logger;
    private final DoubleLogger m_log_slack;

    private long m_loopStartTimeNanos;

    /** Constructs an empty callback queue. */
    public PeriodicPriorityQueue100() {
        m_queue = new PriorityQueue<>();
        m_logger = Logging.root().type(this);
        m_log_slack = m_logger.doubleLogger(Level.COMP, "slack time (s)");
    }

    /**
     * Adds a periodic callback to the queue with a specified start time.
     *
     * @param func          The function to call periodically.
     * @param timestamp     The common starting point for callback scheduling in
     *                      monotonic timestamp
     *                      nanoseconds.
     * @param periodSeconds The callback period in seconds.
     * @param offsetSeconds The offset from the common starting time in seconds.
     * @return the callback object
     */
    public Callback100 add(Runnable func, long timestamp, double periodSeconds, double offsetSeconds, String name) {
        Callback100 callback = new Callback100(m_logger, func, timestamp, periodSeconds, offsetSeconds, name);
        add(callback);
        return callback;
    }

    /**
     * Adds a periodic callback to the queue with a specified start time.
     *
     * @param func          The function to call periodically.
     * @param timestamp     The common starting point for callback scheduling in
     *                      monotonic timestamp
     *                      nanoseconds.
     * @param periodSeconds The callback period in seconds.
     * @return the callback object
     */
    public Callback100 add(Runnable func, long timestamp, double periodSeconds, String name) {
        Callback100 callback = new Callback100(m_logger, func, timestamp, periodSeconds, name);
        m_queue.add(callback);
        return callback;
    }

    /**
     * Adds a periodic callback to the queue, starting from the current monotonic
     * time.
     *
     * @param func          The function to call periodically.
     * @param periodSeconds The callback period in seconds.
     * @param offsetSeconds The offset from the current monotonic time in seconds.
     * @return the callback object
     */
    public Callback100 add(Runnable func, double periodSeconds, double offsetSeconds, String name) {
        return add(func, RobotController.getMonotonicTime(), periodSeconds, offsetSeconds, name);
    }

    /**
     * Adds a periodic callback to the queue, starting from the current monotonic
     * time.
     *
     * @param func          The function to call periodically.
     * @param periodSeconds The callback period in seconds.
     * @return the callback object
     */
    public Callback100 add(Runnable func, double periodSeconds, String name) {
        return add(func, RobotController.getMonotonicTime(), periodSeconds, name);
    }

    /**
     * Adds a pre-constructed callback to the queue.
     *
     * @param callback The callback to add.
     */
    public void add(Callback100 callback) {
        m_queue.add(callback);
    }

    /**
     * Adds multiple callbacks to the queue.
     *
     * @param callbacks The collection of callbacks to add.
     */
    public void addAll(Collection<Callback100> callbacks) {
        m_queue.addAll(callbacks);
    }

    /**
     * Removes all callbacks associated with the given function.
     *
     * @param func The function whose callbacks should be removed.
     */
    public void remove(Runnable func) {
        m_queue.removeIf(callback -> callback.func.equals(func));
    }

    /**
     * Removes a specific callback from the queue.
     *
     * @param callback The callback to remove.
     */
    public void remove(Callback100 callback) {
        m_queue.remove(callback);
    }

    /**
     * Removes multiple callbacks from the queue.
     *
     * @param callbacks The collection of callbacks to remove.
     */
    public void removeAll(Collection<Callback100> callbacks) {
        m_queue.removeAll(callbacks);
    }

    /** Removes all callbacks from the queue. */
    public void clear() {
        m_queue.clear();
    }

    /**
     * Executes all callbacks that are due, then waits for the next callback's
     * scheduled time.
     *
     * <p>
     * This method performs the following steps:
     *
     * <ol>
     * <li>Retrieves the callback with the earliest expiration time from the queue
     * <li>Sets a hardware notifier alarm to wait until that callback's expiration
     * time
     * <li>Blocks until the notifier signals or is interrupted
     * <li>Executes the callback and reschedules it for its next period
     * <li>Processes any additional callbacks that have become due during execution
     * </ol>
     *
     * <p>
     * When rescheduling callbacks, this method automatically compensates for
     * execution delays by
     * advancing the expiration time by the number of full periods that have
     * elapsed, ensuring
     * callbacks maintain their scheduled phase over time.
     *
     * @param notifier The HAL notifier handle to use for timing.
     * @return whether the notifier was signaled before the timeout.
     * @throws IllegalStateException if the queue is empty when this method is
     *                               called.
     */
    public boolean runCallbacks(int notifier) {
        var callback = m_queue.poll();
        if (callback == null) {
            throw new IllegalStateException(
                    "No callbacks to run! Did you make sure to call add() first?");
        }

        NotifierJNI.setNotifierAlarm(notifier, callback.expirationTime, 0, true, true);

        // How long do we spend waiting?
        double startWaitingS = Takt.actual();
        // Wait for the alarm.
        try {
            WPIUtilJNI.waitForObject(notifier);
        } catch (InterruptedException ex) {
            return false;
        }
        double endWaitingS = Takt.actual();
        double slackS = endWaitingS - startWaitingS;
        // This is the main loop slack, don't let it go to zero!
        if (Logging.admit(Level.TRACE) && slackS < 0.001) {
            System.out.printf("WARNING: Slack time %f is too low!\n", slackS);
        }
        m_log_slack.log(() -> slackS);

        m_loopStartTimeNanos = RobotController.getMonotonicTime();

        callback.run();

        // Increment the expiration time by the number of full periods it's behind
        // plus one to avoid rapid repeat fires from a large loop overrun. We
        // assume m_loopStartTime >= expirationTime rather than checking for it since
        // the callback wouldn't be running otherwise.
        callback.expirationTime += callback.period
                + (m_loopStartTimeNanos - callback.expirationTime) / callback.period * callback.period;
        m_queue.add(callback);

        // Process all other callbacks that are ready to run
        while (m_queue.peek().expirationTime <= m_loopStartTimeNanos) {
            callback = m_queue.poll();

            callback.run();

            callback.expirationTime += callback.period
                    + (m_loopStartTimeNanos - callback.expirationTime)
                            / callback.period
                            * callback.period;
            m_queue.add(callback);
        }

        return true;
    }

    /**
     * Return the system clock time in nanoseconds for the start of the current
     * periodic loop. This is
     * in the same time base as Timer.getMonotonicTimeStamp(), but is stable through
     * a loop. It is
     * updated at the beginning of every periodic callback (including the normal
     * periodic loop).
     *
     * @return Robot running time in nanoseconds, as of the start of the current
     *         periodic function.
     */
    public long getLoopStartTime() {
        return m_loopStartTimeNanos;
    }

   
}
