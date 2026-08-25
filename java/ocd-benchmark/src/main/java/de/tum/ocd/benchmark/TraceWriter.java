package de.tum.ocd.benchmark;

import de.tum.ocd.model.poc.SingleTrackFxPt1Scenario;
import de.tum.ocd.types.VehicleDynamicsModelOutput;
import de.tum.ocd.types.VehicleModelOutput;
import java.io.BufferedWriter;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.util.Locale;

/** Writes the Java trace of the proof-of-concept scenario in the CSV format of the C++ reference. */
public final class TraceWriter {
    private TraceWriter() {}

    public static void main(String[] args) throws IOException {
        int steps = args.length > 0 ? Integer.parseInt(args[0]) : 12_500;
        int stride = args.length > 1 ? Integer.parseInt(args[1]) : 25;

        SingleTrackFxPt1Scenario scenario = new SingleTrackFxPt1Scenario();
        try (BufferedWriter writer =
                new BufferedWriter(new OutputStreamWriter(System.out, StandardCharsets.UTF_8))) {
            writer.write(
                    "step,x_m,y_m,psi_rad,v_x_mps,v_y_mps,psi_dot_radps,omega_fl,omega_fr,omega_rl,"
                            + "omega_rr,delta_fl,a_x,a_y,fx_fl,fy_fl,fz_fl\n");
            for (int step = 0; step < steps; step++) {
                scenario.step(step);
                if (step % stride != 0) {
                    continue;
                }
                VehicleModelOutput out = scenario.model().output();
                VehicleDynamicsModelOutput vd = out.vehicleDynamicsOutput;
                writer.write(
                        String.format(
                                Locale.ROOT,
                                "%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,"
                                        + "%.17g,%.17g,%.17g,%.17g,%.17g,%.17g%n",
                                step,
                                vd.positionM.x,
                                vd.positionM.y,
                                vd.orientationRad.z,
                                vd.velocityMps.x,
                                vd.velocityMps.y,
                                vd.angularVelocityRadps.z,
                                out.wheelSpeedsRadps.frontLeft,
                                out.wheelSpeedsRadps.frontRight,
                                out.wheelSpeedsRadps.rearLeft,
                                out.wheelSpeedsRadps.rearRight,
                                out.steeringAnglePerWheelRad.frontLeft,
                                vd.accelerationMps2.x,
                                vd.accelerationMps2.y,
                                vd.longitudinalTireForceTireFramePerWheelN.frontLeft,
                                vd.lateralTireForceTireFramePerWheelN.frontLeft,
                                vd.verticalTireForcePerWheelN.frontLeft));
            }
        }
    }
}
