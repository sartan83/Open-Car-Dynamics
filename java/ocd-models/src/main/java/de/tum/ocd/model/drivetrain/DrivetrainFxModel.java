package de.tum.ocd.model.drivetrain;

import de.tum.ocd.model.DrivetrainModel;
import de.tum.ocd.types.DataPerWheel;

/**
 * Counterpart of {@code tam::ocd::drivetrain::DrivetrainFxModel}: a longitudinal force request
 * wrapped around the RWD/LSD drivetrain.
 */
public final class DrivetrainFxModel implements DrivetrainModel<FxDriverInput> {
    /** Parameters of the Fx wrapper. */
    public static final class Parameters {
        public double brakeBiasFront = 0.6;
        public double wheelRadiusM = 0.3;
        public double inertiaKgm2 = 0.0;
    }

    private final Parameters p = new Parameters();
    private final DrivetrainRwdLsdModel baseModel = new DrivetrainRwdLsdModel();
    private final RwdLsdDriverInput baseInput = new RwdLsdDriverInput();

    public Parameters parameters() {
        return p;
    }

    /** Parameters of the wrapped RWD/LSD drivetrain. */
    public DrivetrainRwdLsdModel.Parameters baseParameters() {
        return baseModel.parameters();
    }

    @Override
    public int stateVectorLength() {
        return baseModel.stateVectorLength();
    }

    @Override
    public void readStateVector(double[] x, int offset) {
        baseModel.readStateVector(x, offset);
    }

    @Override
    public void writeDerivative(double[] xDot, int offset) {
        baseModel.writeDerivative(xDot, offset);
    }

    @Override
    public void setDriverInput(FxDriverInput input) {
        baseInput.currentEngineInertiaAtWheelsKgm2 = p.inertiaKgm2;
        if (input.fxN >= 0.0) {
            baseInput.transmissionOutputTorqueNm = input.fxN * p.wheelRadiusM;
            baseInput.brakeTorquePerWheelNm.fill(0.0);
        } else {
            baseInput.transmissionOutputTorqueNm = 0.0;
            final double fxFront = -p.brakeBiasFront * input.fxN;
            final double fxRear = -(1.0 - p.brakeBiasFront) * input.fxN;
            baseInput.brakeTorquePerWheelNm.setFrontAndRear(
                    fxFront * p.wheelRadiusM / 2, fxRear * p.wheelRadiusM / 2);
        }
        baseModel.setDriverInput(baseInput);
    }

    @Override
    public void setLoad(DataPerWheel drivetrainLoadTorquePerWheelNm) {
        baseModel.setLoad(drivetrainLoadTorquePerWheelNm);
    }

    @Override
    public void evaluate() {
        baseModel.evaluate();
    }

    @Override
    public DataPerWheel wheelSpeeds() {
        return baseModel.wheelSpeeds();
    }
}
