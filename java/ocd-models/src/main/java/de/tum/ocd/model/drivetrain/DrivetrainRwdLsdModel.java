package de.tum.ocd.model.drivetrain;

import de.tum.ocd.model.DrivetrainModel;
import de.tum.ocd.types.DataPerWheel;

/** Counterpart of {@code tam::ocd::drivetrain::DrivetrainModel_RWD_LSD}. */
public final class DrivetrainRwdLsdModel implements DrivetrainModel<RwdLsdDriverInput> {
    /** Parameters of the RWD/LSD drivetrain. */
    public static final class Parameters {
        public double iWheelFrontKgm2 = 1.15;
        public double iWheelRearKgm2 = 1.35;
        public double finalDriveRatio = 3.0;
        public double lsdPreload = 0.0;
        public double lsdLockDrive = 0.0;
        public double lsdLockCoast = 0.0;
    }

    private static final int OMEGA_FL = 0;
    private static final int OMEGA_FR = 1;
    private static final int OMEGA_REAR_AXLE = 2;
    private static final int OMEGA_DIFF_REAR = 3;
    private static final int STATE_VECTOR_LENGTH = 4;

    private final Parameters p = new Parameters();
    private final double[] x = new double[STATE_VECTOR_LENGTH];
    private final double[] xDot = new double[STATE_VECTOR_LENGTH];
    private final DataPerWheel load = new DataPerWheel();
    private final DataPerWheel wheelSpeeds = new DataPerWheel();
    private final RwdLsdDriverInput driverInput = new RwdLsdDriverInput();

    private double iWheelLowSpeedKgm2;
    private double mLsdNm;

    public Parameters parameters() {
        return p;
    }

    @Override
    public int stateVectorLength() {
        return STATE_VECTOR_LENGTH;
    }

    @Override
    public void readStateVector(double[] state, int offset) {
        x[OMEGA_FL] = state[offset + OMEGA_FL];
        x[OMEGA_FR] = state[offset + OMEGA_FR];
        x[OMEGA_REAR_AXLE] = state[offset + OMEGA_REAR_AXLE];
        x[OMEGA_DIFF_REAR] = state[offset + OMEGA_DIFF_REAR];
    }

    @Override
    public void writeDerivative(double[] derivative, int offset) {
        derivative[offset + OMEGA_FL] = xDot[OMEGA_FL];
        derivative[offset + OMEGA_FR] = xDot[OMEGA_FR];
        derivative[offset + OMEGA_REAR_AXLE] = xDot[OMEGA_REAR_AXLE];
        derivative[offset + OMEGA_DIFF_REAR] = xDot[OMEGA_DIFF_REAR];
    }

    @Override
    public void setDriverInput(RwdLsdDriverInput input) {
        driverInput.transmissionOutputTorqueNm = input.transmissionOutputTorqueNm;
        driverInput.currentEngineInertiaAtWheelsKgm2 = input.currentEngineInertiaAtWheelsKgm2;
        driverInput.brakeTorquePerWheelNm.copyFrom(input.brakeTorquePerWheelNm);
    }

    @Override
    public void setLoad(DataPerWheel drivetrainLoadTorquePerWheelNm) {
        load.copyFrom(drivetrainLoadTorquePerWheelNm);
    }

    @Override
    public void evaluate() {
        calcIWheelLowSpeedKgm2();
        calcLsdTorqueNm();

        final double iRearReducedKgm2 =
                2 * p.iWheelRearKgm2 + driverInput.currentEngineInertiaAtWheelsKgm2;
        final DataPerWheel brake = driverInput.brakeTorquePerWheelNm;

        xDot[OMEGA_FL] =
                (-load.frontLeft - brake.frontLeft) / (p.iWheelFrontKgm2 + iWheelLowSpeedKgm2);
        xDot[OMEGA_FR] =
                (-load.frontRight - brake.frontRight) / (p.iWheelFrontKgm2 + iWheelLowSpeedKgm2);
        xDot[OMEGA_REAR_AXLE] =
                (driverInput.transmissionOutputTorqueNm
                                - load.rearLeft
                                - load.rearRight
                                - brake.rearLeft
                                - brake.rearRight)
                        / (iRearReducedKgm2 + 2 * iWheelLowSpeedKgm2);
        xDot[OMEGA_DIFF_REAR] =
                (-2 * mLsdNm - load.rearLeft - brake.rearLeft + load.rearRight + brake.rearRight)
                        / (2 * (p.iWheelRearKgm2 + iWheelLowSpeedKgm2));

        // Do not allow negative wheel speeds.
        for (int i = OMEGA_FL; i <= OMEGA_REAR_AXLE; i++) {
            if (x[i] < 0.00001) {
                xDot[i] = Math.max(0.0, xDot[i]);
            }
        }
        if (x[OMEGA_REAR_AXLE] + x[OMEGA_DIFF_REAR] < 0.00001) {
            xDot[OMEGA_DIFF_REAR] = Math.max(0.0, xDot[OMEGA_DIFF_REAR]);
        }
        if (x[OMEGA_REAR_AXLE] - x[OMEGA_DIFF_REAR] < 0.00001) {
            xDot[OMEGA_DIFF_REAR] = Math.min(0.0, xDot[OMEGA_DIFF_REAR]);
        }
    }

    @Override
    public DataPerWheel wheelSpeeds() {
        wheelSpeeds.set(
                x[OMEGA_FL],
                x[OMEGA_FR],
                x[OMEGA_REAR_AXLE] + x[OMEGA_DIFF_REAR],
                x[OMEGA_REAR_AXLE] - x[OMEGA_DIFF_REAR]);
        return wheelSpeeds;
    }

    /** Additional inertia at low speeds to avoid oscillations due to the fixed step integration. */
    private void calcIWheelLowSpeedKgm2() {
        final double omegaMean =
                (x[OMEGA_FL] + x[OMEGA_FR] + 2 * x[OMEGA_REAR_AXLE]) / 4;
        iWheelLowSpeedKgm2 = Math.max(0.0, 15 * p.iWheelRearKgm2 * (1 - omegaMean / 20));
    }

    /** J. Looman, Zahnradgetriebe, p. 409. */
    private void calcLsdTorqueNm() {
        final double sigmaDiff = Math.tanh(x[OMEGA_DIFF_REAR]);
        final double ratio =
                driverInput.transmissionOutputTorqueNm > 0 ? p.lsdLockDrive : p.lsdLockCoast;
        final double lsdTorqueFrictionNm = ratio * driverInput.transmissionOutputTorqueNm;
        mLsdNm =
                lsdTorqueFrictionNm > p.lsdPreload
                        ? sigmaDiff * lsdTorqueFrictionNm
                        : sigmaDiff * p.lsdPreload;
    }
}
