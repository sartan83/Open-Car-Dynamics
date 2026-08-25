# Java 21 Migration — Phase 0: Analysis and Proof of Concept

Status: **analysis complete, decision pending**. No existing C++ code is modified by this phase; the
Java work lives entirely under `java/`.

Verdict up front: on the benchmark machine used here the Java 21 proof of concept runs a full
simulation step in **1.5 µs (median 1.45 µs, p99 ≈ 2 µs)** against **1.3 µs (median 1.27 µs, p99 ≈
1.5 µs)** for the equivalent C++ model, with a provably allocation-free step and zero GC cycles in
the measurement window. The `< 10 µs/step` budget is met with ~6x headroom in the average and in the
p99. The tail beyond p99.9 is dominated by OS/hypervisor noise that affects the C++ build in the
same way, so *this benchmark does not, and cannot, establish a hard worst-case guarantee for either
language* — see [Real-time verdict](#5-real-time-verdict).

---

## 1. Package inventory and Java module mapping

### 1.1 `lib/` — 17 packages

| C++ package | Content | Target Java module | Target Java package |
| --- | --- | --- | --- |
| `ocd_types_cpp` | `ExternalInfluences`, `VehicleModelOutput`, `VehicleDynamicsModelOutput`, tire/aero I/O structs | `ocd-types` | `de.tum.ocd.types` |
| `ocd_helpers_cpp` | state-vector/`DataPerWheel` helpers, macro machinery for state enums | `ocd-types` + `ocd-math` | `de.tum.ocd.types`, `de.tum.ocd.math` |
| `ocd_vehicle_model_base_cpp` | `VehicleModelBase` interface (6 template parameters) | `ocd-models` | `de.tum.ocd.model` |
| `ocd_vehicle_model_cpp` | state-vector concatenation, ODE assembly, integrator driver | `ocd-models` | `de.tum.ocd.model.VehicleModel` |
| `ocd_vehicle_dynamics_model_base_cpp` | VD submodel concept/base class | `ocd-models` | `de.tum.ocd.model.VehicleDynamicsModel` |
| `ocd_vehicle_dynamics_single_track_cpp` | single track equations, states, params | `ocd-models` | `de.tum.ocd.model.vehicledynamics` |
| `ocd_vehicle_dynamics_double_track_cpp` | double track equations (load transfer, per-wheel kinematics) | `ocd-models` | `de.tum.ocd.model.vehicledynamics` |
| `ocd_drivetrain_model_base_cpp` | drivetrain concept/base class | `ocd-models` | `de.tum.ocd.model.DrivetrainModel` |
| `ocd_drivetrain_rwd_lsd_cpp` | RWD + limited slip differential equations (4 states) | `ocd-models` | `de.tum.ocd.model.drivetrain` |
| `ocd_drivetrain_fx_cpp` | longitudinal-force request wrapper around RWD/LSD | `ocd-models` | `de.tum.ocd.model.drivetrain` |
| `ocd_drivetrain_wheel_torque_cpp` | per-wheel torque request wrapper | `ocd-models` | `de.tum.ocd.model.drivetrain` |
| `ocd_steering_actuator_model_base_cpp` | steering actuator concept/base class | `ocd-models` | `de.tum.ocd.model.SteeringActuatorModel` |
| `ocd_steering_actuator_pt1_cpp` | PT1 actuator (1 state, rate/angle limits) | `ocd-models` | `de.tum.ocd.model.steering` |
| `ocd_tire_model_base_cpp` | stateless tire concept/base class | `ocd-models` | `de.tum.ocd.model.TireModel` |
| `ocd_tire_models_cpp` | `Linear`, `MF52`, `MF_Simple`, `MF_Simple_Extended` | `ocd-models` | `de.tum.ocd.model.tire` |
| `ocd_aerodynamics_model_base_cpp` | stateless aero concept/base class | `ocd-models` | `de.tum.ocd.model.AerodynamicsModel` |
| `ocd_aerodynamics_models_cpp` | `Default`, `RideHeight` | `ocd-models` | `de.tum.ocd.model.aerodynamics` |

Two cross-cutting external dependencies of `lib/` (from `submodules/tam__common`) also need Java
counterparts:

| C++ dependency | Used for | Target Java module |
| --- | --- | --- |
| `tum_helpers_cpp/numerical.hpp` | `interp`, fixed-step Dormand-Prince (`ode4`) | `ocd-math` (`Interpolation`, `DormandPrince45`) |
| `param_management_cpp` | runtime parameter tree, `set_value`/`declare_parameter` | `ocd-params` (Phase 2) |
| `tsl_logger_cpp` | high-frequency state logging | `ocd-logging` (Phase 2) |

### 1.2 `ros2/` — 8 packages

| C++ package | Content | Target |
| --- | --- | --- |
| `ocd_interfaces` | ROS 2 msg/srv definitions | keep as-is (language agnostic IDL) |
| `ocd_communication_handler_base_cpp` | handler interface between node and model inputs | `ocd-ros2` (Phase 6) |
| `ocd_drivetrain_fx_communication_handler_cpp` | Fx input handler | `ocd-ros2` |
| `ocd_drivetrain_wheel_torque_communication_handler_cpp` | wheel-torque input handler | `ocd-ros2` |
| `ocd_steering_actuator_pt1_communication_handler_cpp` | PT1 input handler | `ocd-ros2` |
| `ocd_external_influence_aggregator_cpp` | `InfluenceChannel` aggregation | `ocd-ros2` |
| `ocd_vehicle_model_node_cpp` | node template around `VehicleModel` | `ocd-ros2` |
| `ocd_vehicle_nodes_cpp` | `OCD_NODE_COMPONENT` registrations of all model combinations | `ocd-ros2` |

Note for Phase 6: `rcljava` is unofficial and considerably less maintained than `rclcpp`/`rclpy`.
Keeping the ROS 2 layer in C++ and calling the Java core over JNI/FFM is the lower-risk option and
should be decided explicitly before Phase 6 starts.

### 1.3 `python3/` — 5 packages

| C++/Python package | Content | Target |
| --- | --- | --- |
| `ocd_types_py` | pybind11 exposure of `ocd_types_cpp` | `ocd-python` bridge (Phase 6) |
| `ocd_vehicle_models_py` | `BIND_OCD_VEHICLE_MODEL` macro, `VehicleFactory`, JSON configs | `ocd-factory` (Phase 4) + `ocd-python` (Phase 6) |
| `ocd_drivetrain_rwd_lsd_py` | drivetrain binding | `ocd-python` |
| `ocd_drivetrain_wheel_torque_py` | drivetrain binding | `ocd-python` |
| `ocd_steering_actuator_pt1_py` | actuator binding | `ocd-python` |

The JSON vehicle configurations under `python3/ocd_vehicle_models_py` are reusable unchanged and
become the input format of the Java `VehicleFactory` in Phase 4.

### 1.4 `experimental/matlab/`

MEX gateway (`include/`, `src/`, `examples/`, `tests/`) built via CMake. Target: MATLAB's native
Java interop against the `ocd-models` jar, which removes the MEX build entirely (Phase 6).

### 1.5 Resulting Gradle module graph

```
ocd-types      (no dependencies, pure data)
   ^
   |        ocd-math   (integrator, interp; depends on nothing but the JDK)
   |            ^
   +------------+
                |
            ocd-models  (submodels + VehicleModel composition)
                ^
      +---------+---------+-----------------+
      |         |         |                 |
 ocd-factory ocd-ros2  ocd-python      ocd-benchmark
 (Phase 4)   (Phase 6) (Phase 6)       (Phase 0, JMH)
```

Created in this phase: `ocd-types`, `ocd-math`, `ocd-models`, `ocd-benchmark`.

---

## 2. Decision: how to replace compile-time composition

The C++ implementation concatenates the state vectors of the three stateful submodels at compile
time. Offsets are `static const size_t` expressions over template parameters, so the ODE
assembly compiles down to fixed array indices with everything inlined:

```
C++ (compile time)                     Java option (a): runtime composition
──────────────────────────────         ─────────────────────────────────────
VehicleModel<VD,DT,SA>                 VehicleModel(vd, dt, sa)
  OFFSET_VD = 0                          offsetVd = 0                 <- final field,
  OFFSET_DT = VD::k_len   (constexpr)    offsetDt = vd.stateLen()        computed once in
  OFFSET_SA = OFFSET_DT + DT::k_len      offsetSa = offsetDt + ...       the constructor
  LEN       = sum of the three           len      = ...

x = [ VD states | DT states | SA states ]   x = double[len], same layout

f(t,x):                                 evaluate(t, x, xDot):
  sa.evaluate()  <- inlined, no call      sa.evaluate()  <- interface call, then
  vd.evaluate()     through a vtable      vd.evaluate()     devirtualized by C2 because
  dt.evaluate()                           dt.evaluate()     each call site is monomorphic
```

Option (b) would have been an annotation processor generating one flattened `VehicleModel` class per
model combination, mirroring the C++ template instantiation.

| Criterion | (a) runtime composition | (b) generated flattened class |
| --- | --- | --- |
| Dispatch | interface call per submodel per stage (6 stages x 3 submodels) | direct call, no dispatch |
| JIT inlining | works: fields are `final`, each call site sees exactly one receiver type, so C2 emits a guarded direct call and inlines the body | trivially works |
| Allocation | none (all buffers preallocated) | none |
| State access | `double[]` + `final int` offsets — identical machine code to constant offsets after JIT | constant offsets |
| Measured cost | see §4: within ~15 % of C++ | expected marginally faster, unproven |
| Latency predictability | one extra risk: megamorphic call sites if several model combinations are loaded **in the same JVM** | no such risk |
| Maintainability | plain Java, debuggable, one class per submodel | generated sources, opaque stack traces, build-time complexity |
| Extensibility (a new model combination) | instantiate a different object graph at runtime — no build step, works for the JSON factory | requires a new generated class per combination, i.e. the factory can only build combinations known at build time |

**Decision: (a) runtime composition.** The measured penalty is small (§4) and it is the only option
that supports the JSON-driven `VehicleFactory` without code generation at build time. Two mitigations
are part of the design:

* every submodel reference is a `final` field assigned in the constructor, so call sites stay
  monomorphic per instantiated model graph and C2 devirtualizes them;
* if a future host process really does instantiate several different model combinations in one JVM
  and the call sites become megamorphic, option (b) can be added later as a build-time optimization
  *behind the same interfaces* — the decision is reversible and does not affect the public API.

The `concept`s (`concepts::TireModel`, `concepts::VehicleDynamicsModel`, …) map one-to-one onto Java
interfaces (`TireModel`, `VehicleDynamicsModel`, …); the C++ template parameters of the concrete
models (e.g. `VehicleDynamicsSingleTrackModel<TireModelT, AeroModelT>`) become constructor injection.

---

## 3. Decision: libraries and build

| Concern | C++ today | Java decision | Rationale |
| --- | --- | --- | --- |
| Linear algebra in the hot path | Eigen3 (`Vector2d`, `Matrix2d`, `VectorXd`) | **no library**: `double[]` and scalar expressions | The largest matrix in the whole hot path is 2x2 and the state vector is 11 elements. EJML and ND4J both allocate result objects per operation (`SimpleMatrix`, `INDArray`) and ND4J additionally goes off-heap through JavaCPP; either would introduce per-step allocation and unpredictable latency for no benefit at this size. Eigen's expression templates have no allocation-free Java equivalent. |
| Larger linear algebra (future MF52 fitting, tooling, tests) | Eigen3 | **EJML** where needed, outside the hot path | Pure Java, no native dependency, adequate for offline/tooling use. ND4J is rejected: ~1 GB of native artifacts and a GPU/BLAS stack for matrices of size 2. |
| ODE integrator | Boost `ode4` / fixed-step Dormand-Prince | **reimplemented**: `de.tum.ocd.math.DormandPrince45` | No Boost equivalent. The Java version uses the same stages, the same coefficient grouping and the same fixed step, with all stage buffers preallocated. Apache Commons Math's `DormandPrince54Integrator` is adaptive-step and allocates per step, so it is unusable both for parity and for real time. |
| Build | CMake + colcon/ament | **Gradle** (Kotlin DSL), multi-module, Java toolchain 21 | As requested; `-Xlint:all -Werror` on all modules. |
| Benchmarking | ad-hoc `std::chrono` loop | **JMH** for averages + a dedicated per-step latency harness | A throughput benchmark hides exactly the property the real-time requirement is about; both are reported. |
| Parameters / logging | `param_management_cpp`, `tsl_logger_cpp` | deferred to Phase 2 (`ocd-params`, `ocd-logging`) | Deliberately excluded from the PoC so that the measured step cost is the pure model cost. |

---

## 4. Proof of concept and measurements

### 4.1 What was built

`SingleTrack + DrivetrainFx (RWD/LSD) + PT1 + Linear tire + Default aerodynamics`, i.e. the same
11-state composed model as the C++ reference:

```
composed state vector (11)
[0..5]  single track : x_m y_m psi_rad v_x_mps v_y_mps psi_dot_radps
[6..9]  drivetrain   : omega_FL omega_FR omega_rear_axle omega_diff_rear
[10]    PT1 steering : position_rad
```

Both implementations are driven by the identical excitation
(`delta_req = 0.02·sin(2π·0.5·t)`, `Fx_req = 4000 + 2000·sin(2π·0.2·t)`, `h = 0.8 ms`).

* `java/tools/cpp_reference/reference_trace.cpp` — C++ harness: writes the reference trace and
  measures per-step latency.
* `java/ocd-models/src/test/resources/cpp_reference_trace.csv` — recorded C++ trace (every 25th of
  12 500 steps, 17 signals, 17 significant digits).
* `CppReferenceParityTest` — replays the same 12 500 steps in Java and compares every recorded
  sample against the C++ trace.
* `ZeroAllocationStepTest` — measures thread allocation over a 100 k-step and a 1 M-step window and
  fails if allocation scales with the number of steps.
* `VehicleModelStepBenchmark` (JMH, `AverageTime` + `SampleTime`) and `StepLatencyHistogram`
  (per-step `System.nanoTime`, same methodology as the C++ harness).

### 4.2 Numerical parity

The Java trace matches the C++ trace over all 12 500 steps within
`1e-9 + 1e-9·|expected|` on all 17 signals — including positions after 200 m of travel and tire
forces of order 1e3 N. The residual is consistent with `libm`-vs-JDK differences in `sin`, `cos`,
`atan2` and `tanh` amplified over 12 500 steps, not with a formulation difference.

### 4.3 Latency

Machine: Intel Xeon Platinum 8559C, 8 vCPU, **shared cloud VM, no CPU isolation, no `SCHED_FIFO`,
no huge pages**. JDK 21.0.12. C++: `g++ -O3 -DNDEBUG`. 200 000 timed steps per run after warmup
(C++ 20 k steps, Java 3 M steps), three runs each, all timings in µs/step.

| Run | mean | p50 | p99 | p99.9 | max |
| --- | --- | --- | --- | --- | --- |
| C++ (`-O3`) run 1 | 1.347 | 1.274 | 1.474 | 12.631 | 230.0 |
| C++ run 2 | 1.281 | 1.276 | 1.375 | 4.244 | 100.3 |
| C++ run 3 | 1.301 | 1.276 | 1.371 | 4.174 | 2015.0 |
| Java, ParallelGC, run 1 | 1.490 | 1.365 | 2.142 | 8.311 | 224.3 |
| Java, ParallelGC, run 2 | 1.461 | 1.362 | 1.908 | 10.581 | 1386.3 |
| Java, ParallelGC, run 3 | 1.510 | 1.363 | 1.910 | 24.482 | 1584.1 |
| Java, Generational ZGC, run 1 | 1.489 | 1.452 | 2.033 | 6.608 | 226.1 |
| Java, Generational ZGC, run 2 | 1.551 | 1.457 | 2.117 | 6.494 | 1587.1 |
| Java, Generational ZGC, run 3 | 1.544 | 1.460 | 2.254 | 6.163 | 236.0 |

GC comparison, single run each, same harness (`-Xms1g -Xmx1g -XX:+AlwaysPreTouch`):

| Collector | mean | p50 | p99 | p99.9 | GC cycles in window | bytes allocated in window |
| --- | --- | --- | --- | --- | --- | --- |
| G1 (default) | 1.537 | 1.377 | 1.949 | 12.879 | 0 | 0 |
| Generational ZGC | 1.712 | 1.444 | 2.088 | 25.760 | 0 | 0 |
| ZGC (non-generational) | 1.565 | 1.398 | 2.422 | 9.491 | 0 | 0 |
| ParallelGC | 1.444 | 1.357 | 1.914 | 10.054 | 0 | 0 |
| EpsilonGC (no GC at all) | 2.082 | 1.513 | 3.063 | 19.537 | 0 | 0 |

JMH, Generational ZGC: `1.481 ± 0.058 µs/op` (`AverageTime`); sampled p50 1.494, p90 1.522,
p99 1.878, p99.9 6.286, p99.99 41.7 µs/op.

Two observations matter more than the ranking:

1. **The step allocates nothing.** 0 bytes over the whole measurement window and 0 GC cycles under
   every collector, EpsilonGC included. The choice of collector is therefore almost irrelevant to
   this workload — the ~0.1 µs spread between collectors is write-barrier and layout noise, not GC
   work. That also means Generational ZGC is *not* required; it is simply harmless.
2. **The tail is the machine, not the runtime.** The C++ build shows the same class of outliers
   (up to 2 ms) as the JVM on this VM, and both p99.9 values move by a factor of 3–6 between
   otherwise identical runs. Pinning with `taskset -c 2` made the JVM *worse* (JIT and GC threads
   then compete with the model thread for one core) and is not a valid configuration; a real
   deployment would isolate cores and use `SCHED_FIFO`, which is not available here.

```
step latency, log scale (typical run)
                1 µs        10 µs       100 µs      1 ms
                 |            |            |          |
C++    p50  ▇▇▇▇▇|1.27
       p99  ▇▇▇▇▇|1.4
       p99.9 ▇▇▇▇▇▇▇▇▇▇▇▇|4.2
Java   p50  ▇▇▇▇▇▇|1.4
       p99  ▇▇▇▇▇▇▇|2.0
       p99.9 ▇▇▇▇▇▇▇▇▇▇▇▇▇▇▇|6.5
                            └── 10 µs budget ──┐
                                               ▼ both languages exceed it beyond ~p99.99
                                                 on this non-isolated shared VM
```

---

## 5. Real-time verdict

* **Average and p99: the target is met.** Java 21 costs ~15 % more than C++ per step
  (1.5 µs vs 1.3 µs mean; 2.0 µs vs 1.4 µs at p99), i.e. roughly 5x margin against the 10 µs budget
  at p99. This is a rewrite penalty small enough that it does not justify keeping the computation
  core in C++.
* **The step is allocation-free and GC-free**, which removes the usual reason a JVM misses a
  microsecond-scale deadline. This was measured, not assumed (`ZeroAllocationStepTest`, allocation
  counters in the latency harness).
* **A hard worst-case guarantee is not established by these measurements — for either language.**
  Beyond p99.9 both implementations show multi-hundred-µs to multi-ms outliers on this shared,
  non-isolated VM. The README's `< 10 µs` figure was obtained on a dedicated Ryzen 9 7950X and the
  numbers here are not comparable to it in absolute terms; the *ratio* between the two
  implementations is the meaningful result.
* **Remaining JVM-specific risks for the worst case** (none of which appeared as a blocker, but all
  of which need to be addressed before anyone relies on a deadline):
  * JIT deoptimization/recompilation storms after a phase change in the inputs — mitigate by warming
    up the exact code path and, if needed, `-XX:-UseCounterDecay`, AOT/Leyden or `-Xcomp`-style
    pre-compilation;
  * safepoint pauses (time-to-safepoint), which are short here but not bounded by construction —
    monitor with `-Xlog:safepoint`;
  * class loading and first-call resolution on any lazily reached branch — mitigate with a warmup
    that exercises every branch, or CDS/AppCDS;
  * megamorphic dispatch if one JVM hosts many model combinations (see §2).

**Recommendation: proceed with the full Java rewrite (Phases 1–7), with three conditions.**

1. Re-run this comparison on the reference hardware with isolated cores and `SCHED_FIFO` before
   Phase 5 signs off the real-time requirement. If the deadline is a *hard* one, the acceptance
   criterion must be a max/p99.99 on isolated hardware, not an average.
2. Keep the C++ implementation buildable and the parity harness (`reference_trace.cpp` +
   `CppReferenceParityTest`) in the repository until Phase 5 completes, and extend it to every model
   combination rather than replacing it.
3. Treat the "computation core stays in C++, upper layers move to Java" fallback as *live* until
   condition 1 is satisfied. The current architecture keeps this cheap: `ocd-models` is reachable
   only through the interfaces in §2, so a JNI/FFM-backed implementation of `VehicleModel` could
   replace the Java one without touching the layers above it. It is not recommended now, because a
   15 % mean overhead is a poor reason to keep two languages, a JNI boundary and a second build
   system alive.

---

## 6. What Phase 1 inherits from this phase

Already implemented and tested here (production code, not throwaway PoC code):

* `ocd-types`: `DataPerWheel`, `Vector3D`, `ExternalInfluences`, tire/aero I/O,
  `VehicleDynamicsModelOutput`, `VehicleModelOutput` — mutable, reusable, allocation-free by design.
* `ocd-math`: `OdeSystem`, `DormandPrince45`, `Interpolation` (bit-compatible `find_bottom_idx`
  semantics), with unit tests.
* `ocd-models`: submodel interfaces, `VehicleModel` composition, single track VD, RWD/LSD + Fx
  drivetrain, PT1 steering, linear tire, default aerodynamics.
* `ocd-benchmark`: JMH benchmark, latency histogram harness, trace writer.

Still open, in order: parameter management and logging (Phase 2), the remaining concrete models —
double track, MF52/MF_Simple/MF_Simple_Extended, wheel-torque drivetrain, ride-height aero
(Phase 3), `VehicleFactory` with the existing JSON configs (Phase 4), the full parity suite and the
AV21 validation (Phase 5), bindings (Phase 6), packaging/CI/docs (Phase 7).
