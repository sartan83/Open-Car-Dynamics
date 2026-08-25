package de.tum.ocd.model.drivetrain;

import de.tum.ocd.types.DataPerWheel;

/** Driver input of the RWD/LSD drivetrain, counterpart of {@code DrivetrainEquations_RWD_LSD::DriverInput}. */
public final class RwdLsdDriverInput {
    /** Torque on the rear axle. */
    public double transmissionOutputTorqueNm;

    /** Inertia of the engine reduced to the wheels. */
    public double currentEngineInertiaAtWheelsKgm2;

    public final DataPerWheel brakeTorquePerWheelNm = new DataPerWheel();
}
