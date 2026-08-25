package de.tum.ocd.benchmark;

import de.tum.ocd.model.poc.SingleTrackFxPt1Scenario;
import java.lang.management.ManagementFactory;
import java.util.Arrays;

/**
 * Measures the per-step latency distribution of the proof-of-concept model the same way the C++
 * reference does, so that mean and tail latencies can be compared directly.
 *
 * <p>Average throughput is measured by JMH; this harness exists because the real-time requirement is
 * about the worst case of a single step, which a throughput benchmark hides.
 */
public final class StepLatencyHistogram {
    private StepLatencyHistogram() {}

    public static void main(String[] args) {
        int warmupSteps = args.length > 0 ? Integer.parseInt(args[0]) : 2_000_000;
        int measuredSteps = args.length > 1 ? Integer.parseInt(args[1]) : 200_000;

        SingleTrackFxPt1Scenario scenario = new SingleTrackFxPt1Scenario();
        for (int step = 0; step < warmupSteps; step++) {
            scenario.step(step);
        }

        long allocatedBefore = allocatedBytes();
        long gcCountBefore = gcCount();

        // Reset so that the measured window uses the same excitation as the C++ reference.
        SingleTrackFxPt1Scenario measured = new SingleTrackFxPt1Scenario();
        double[] samplesUs = new double[measuredSteps];
        for (int step = 0; step < measuredSteps; step++) {
            long t0 = System.nanoTime();
            measured.step(step);
            long t1 = System.nanoTime();
            samplesUs[step] = (t1 - t0) / 1000.0;
        }

        long allocatedAfter = allocatedBytes();
        long gcCountAfter = gcCount();

        Arrays.sort(samplesUs);
        double sum = 0.0;
        for (double sample : samplesUs) {
            sum += sample;
        }

        System.out.println("jvm: " + System.getProperty("java.vm.name") + " " + System.getProperty("java.version"));
        System.out.println("jvm_args: " + ManagementFactory.getRuntimeMXBean().getInputArguments());
        System.out.println("warmup_steps: " + warmupSteps);
        System.out.println("samples: " + measuredSteps);
        System.out.printf("mean_us: %.3f%n", sum / measuredSteps);
        System.out.printf("p50_us: %.3f%n", quantile(samplesUs, 0.5));
        System.out.printf("p99_us: %.3f%n", quantile(samplesUs, 0.99));
        System.out.printf("p999_us: %.3f%n", quantile(samplesUs, 0.999));
        System.out.printf("max_us: %.3f%n", samplesUs[measuredSteps - 1]);
        System.out.println(
                "allocated_bytes_in_measured_window: " + (allocatedAfter - allocatedBefore));
        System.out.println("gc_collections_in_measured_window: " + (gcCountAfter - gcCountBefore));
        System.out.printf(
                "final_v_x_mps: %.17g%n", measured.model().output().vehicleDynamicsOutput.velocityMps.x);
    }

    private static double quantile(double[] sortedSamples, double q) {
        return sortedSamples[(int) (q * (sortedSamples.length - 1))];
    }

    /** Bytes allocated by the current thread, used to prove that the hot loop is allocation free. */
    private static long allocatedBytes() {
        try {
            java.lang.management.ThreadMXBean bean = ManagementFactory.getThreadMXBean();
            return (long)
                    bean.getClass()
                            .getMethod("getCurrentThreadAllocatedBytes")
                            .invoke(bean);
        } catch (ReflectiveOperationException | RuntimeException e) {
            return -1L;
        }
    }

    private static long gcCount() {
        long count = 0;
        for (java.lang.management.GarbageCollectorMXBean bean :
                ManagementFactory.getGarbageCollectorMXBeans()) {
            long collections = bean.getCollectionCount();
            if (collections > 0) {
                count += collections;
            }
        }
        return count;
    }
}
