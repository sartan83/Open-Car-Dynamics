package de.tum.ocd.model.poc;

import de.tum.ocd.model.VehicleModel;
import de.tum.ocd.model.aerodynamics.DefaultAerodynamicsModel;
import de.tum.ocd.model.drivetrain.DrivetrainFxModel;
import de.tum.ocd.model.drivetrain.FxDriverInput;
import de.tum.ocd.model.steering.PT1DriverInput;
import de.tum.ocd.model.steering.PT1SteeringActuatorModel;
import de.tum.ocd.model.tire.LinearTireModel;
import de.tum.ocd.model.vehicledynamics.VehicleDynamicsSingleTrackModel;

/**
 * Proof-of-concept scenario used for the parity test and the benchmark: single track vehicle
 * dynamics with a linear tire model and default aerodynamics, driven by the Fx drivetrain and the
 * PT1 steering actuator.
 *
 * <p>The configuration and the excitation are identical to
 * {@code java/tools/cpp_reference/reference_trace.cpp} so that both traces can be compared step by
 * step.
 */
public final class SingleTrackFxPt1Scenario {
    public static final double STEP_SIZE_S = 0.0008;

    private final VehicleModel<FxDriverInput, PT1DriverInput> model;
    private final FxDriverInput fxInput = new FxDriverInput();
    private final PT1DriverInput steeringInput = new PT1DriverInput();

    public SingleTrackFxPt1Scenario() {
        DefaultAerodynamicsModel aero = new DefaultAerodynamicsModel();
        LinearTireModel[] tires = {
            new LinearTireModel(), new LinearTireModel(), new LinearTireModel(), new LinearTireModel()
        };
        for (LinearTireModel tire : tires) {
            // The default linear tire coefficients are placeholders; use stiffnesses that keep the
            // fixed step size stable.
            tire.parameters().cSx = 15.0;
            tire.parameters().cAlpha = 12.0;
        }
        VehicleDynamicsSingleTrackModel vehicleDynamics =
                new VehicleDynamicsSingleTrackModel(tires[0], tires[1], tires[2], tires[3], aero);
        DrivetrainFxModel drivetrain = new DrivetrainFxModel();
        PT1SteeringActuatorModel steering = new PT1SteeringActuatorModel();

        model = new VehicleModel<>(drivetrain, steering, vehicleDynamics);
        model.setIntegrationStepSizeS(STEP_SIZE_S);
    }

    public VehicleModel<FxDriverInput, PT1DriverInput> model() {
        return model;
    }

    /** Steering angle request of the reference scenario. */
    public static double steeringInputRad(int step) {
        return 0.02 * Math.sin(2.0 * Math.PI * 0.5 * step * STEP_SIZE_S);
    }

    /** Longitudinal force request of the reference scenario. */
    public static double fxInputN(int step) {
        return 4000.0 + 2000.0 * Math.sin(2.0 * Math.PI * 0.2 * step * STEP_SIZE_S);
    }

    /** Applies the scenario inputs for {@code step} and advances the model by one step. */
    public void step(int step) {
        fxInput.fxN = fxInputN(step);
        steeringInput.steeringAngleRad = steeringInputRad(step);
        model.setDrivetrainInput(fxInput);
        model.setSteeringInput(steeringInput);
        model.step();
    }
}
