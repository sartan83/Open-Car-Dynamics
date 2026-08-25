val jmhVersion = "1.37"

dependencies {
    implementation(project(":ocd-models"))
    implementation("org.openjdk.jmh:jmh-core:$jmhVersion")
    annotationProcessor("org.openjdk.jmh:jmh-generator-annprocess:$jmhVersion")
}

// JMH generates code that does not survive -Werror.
tasks.withType<JavaCompile>().configureEach {
    options.compilerArgs.remove("-Werror")
}

/** Runs the JMH benchmarks. GC and JVM flags can be overridden with -PjmhJvmArgs="...". */
tasks.register<JavaExec>("jmh") {
    group = "verification"
    description = "Runs the JMH benchmarks of the Java proof of concept."
    classpath = sourceSets["main"].runtimeClasspath
    mainClass.set("org.openjdk.jmh.Main")
    jvmArgs =
        (project.findProperty("jmhJvmArgs") as String? ?: "-XX:+UseZGC -XX:+ZGenerational")
            .split(" ")
            .filter { it.isNotBlank() }
    args = ((project.findProperty("jmhArgs") as String? ?: "").split(" ").filter { it.isNotBlank() })
}

/** Latency histogram of the simulation step, measured with System.nanoTime per step. */
tasks.register<JavaExec>("stepLatency") {
    group = "verification"
    description = "Measures the per-step latency distribution of the proof of concept."
    classpath = sourceSets["main"].runtimeClasspath
    mainClass.set("de.tum.ocd.benchmark.StepLatencyHistogram")
    jvmArgs =
        (project.findProperty("latencyJvmArgs") as String? ?: "-XX:+UseZGC -XX:+ZGenerational")
            .split(" ")
            .filter { it.isNotBlank() }
    args = ((project.findProperty("latencyArgs") as String? ?: "").split(" ").filter { it.isNotBlank() })
}

/** Writes the Java trace in the same CSV format as the C++ reference. */
tasks.register<JavaExec>("trace") {
    group = "verification"
    description = "Writes the reference trace of the proof of concept to stdout."
    classpath = sourceSets["main"].runtimeClasspath
    mainClass.set("de.tum.ocd.benchmark.TraceWriter")
}
