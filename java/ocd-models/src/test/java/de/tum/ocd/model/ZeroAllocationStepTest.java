package de.tum.ocd.model;

import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import com.sun.management.ThreadMXBean;
import de.tum.ocd.model.poc.SingleTrackFxPt1Scenario;
import java.lang.management.ManagementFactory;
import org.junit.jupiter.api.Test;

/** Verifies that a simulation step does not allocate, which is the precondition for low jitter. */
class ZeroAllocationStepTest {
    @Test
    void stepDoesNotAllocate() {
        assumeTrue(
                ManagementFactory.getThreadMXBean() instanceof ThreadMXBean,
                "thread allocation counters are not available on this JVM");
        ThreadMXBean bean = (ThreadMXBean) ManagementFactory.getThreadMXBean();
        assumeTrue(bean.isThreadAllocatedMemorySupported());
        bean.setThreadAllocatedMemoryEnabled(true);

        SingleTrackFxPt1Scenario scenario = new SingleTrackFxPt1Scenario();
        for (int step = 0; step < 20_000; step++) {
            scenario.step(step);
        }

        long threadId = Thread.currentThread().threadId();
        long shortWindow = allocatedBytes(bean, threadId, scenario, 100_000);
        long longWindow = allocatedBytes(bean, threadId, scenario, 1_000_000);

        // A per-step allocation would grow by a factor of ten between the two windows; what remains
        // is the constant overhead of the JIT and of the measurement itself.
        assertTrue(
                longWindow <= shortWindow + 1024,
                () ->
                        "allocation scales with the number of steps: "
                                + shortWindow
                                + " bytes over 100000 steps, "
                                + longWindow
                                + " bytes over 1000000 steps");
    }

    private static long allocatedBytes(
            ThreadMXBean bean, long threadId, SingleTrackFxPt1Scenario scenario, int steps) {
        long before = bean.getThreadAllocatedBytes(threadId);
        for (int step = 0; step < steps; step++) {
            scenario.step(step);
        }
        return bean.getThreadAllocatedBytes(threadId) - before;
    }
}
