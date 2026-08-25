package de.tum.ocd.benchmark;

import de.tum.ocd.model.poc.SingleTrackFxPt1Scenario;
import java.util.concurrent.TimeUnit;
import org.openjdk.jmh.annotations.Benchmark;
import org.openjdk.jmh.annotations.BenchmarkMode;
import org.openjdk.jmh.annotations.Fork;
import org.openjdk.jmh.annotations.Measurement;
import org.openjdk.jmh.annotations.Mode;
import org.openjdk.jmh.annotations.OutputTimeUnit;
import org.openjdk.jmh.annotations.Scope;
import org.openjdk.jmh.annotations.Setup;
import org.openjdk.jmh.annotations.State;
import org.openjdk.jmh.annotations.Warmup;
import org.openjdk.jmh.infra.Blackhole;

/** Throughput/latency of a single simulation step of the proof-of-concept model. */
@State(Scope.Thread)
@BenchmarkMode({Mode.AverageTime, Mode.SampleTime})
@OutputTimeUnit(TimeUnit.MICROSECONDS)
@Warmup(iterations = 5, time = 2)
@Measurement(iterations = 10, time = 2)
@Fork(value = 2, jvmArgsAppend = {"-XX:+AlwaysPreTouch"})
public class VehicleModelStepBenchmark {
    private SingleTrackFxPt1Scenario scenario;
    private int step;

    @Setup
    public void setup() {
        scenario = new SingleTrackFxPt1Scenario();
        step = 0;
    }

    @Benchmark
    public void step(Blackhole blackhole) {
        scenario.step(step++);
        blackhole.consume(scenario.model().output().vehicleDynamicsOutput.velocityMps.x);
    }
}
