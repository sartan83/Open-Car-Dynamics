# Open Car Dynamics — Java 21

Java rewrite of the OCD simulation core. This tree is self-contained: the C++ implementation under
`lib/` is untouched and remains the reference until functional parity is reached.

See [`doc/java_migration/phase0_analysis.md`](../doc/java_migration/phase0_analysis.md) for the
package inventory, the architectural decisions and the real-time benchmark results.

## Prerequisites

* JDK 21 (the Gradle toolchain requires exactly language level 21)

## Modules

| Module | Content |
| --- | --- |
| `ocd-types` | data types shared by all submodels, dependency free |
| `ocd-math` | fixed-step Dormand-Prince integrator, interpolation |
| `ocd-models` | submodel interfaces, concrete submodels, `VehicleModel` composition |
| `ocd-benchmark` | JMH benchmark, per-step latency harness, trace writer |

## Build and test

```bash
cd java
./gradlew build
```

The test suite includes a step-by-step comparison against a trace recorded with the C++
implementation (`ocd-models/src/test/resources/cpp_reference_trace.csv`) and a check that a
simulation step does not allocate.

## Benchmarks

```bash
# JMH, average time and sampled latency percentiles
./gradlew :ocd-benchmark:jmh -PjmhJvmArgs="-XX:+UseZGC -XX:+ZGenerational -Xms1g -Xmx1g"

# per-step latency distribution, same methodology as the C++ reference harness
./gradlew :ocd-benchmark:stepLatency -PlatencyJvmArgs="-XX:+UseParallelGC -Xms1g -Xmx1g -XX:+AlwaysPreTouch"

# write the Java trace in the CSV format of the C++ reference
./gradlew -q :ocd-benchmark:trace > java_trace.csv
```

## Regenerating the C++ reference trace

Build the C++ library first (see `cmake_build/`), then:

```bash
java/tools/cpp_reference/build_reference.sh            # regenerate the reference trace
java/tools/cpp_reference/build_reference.sh --timing   # C++ per-step latency statistics
```
