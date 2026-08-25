package de.tum.ocd.model.steering;

import de.tum.ocd.model.SteeringActuatorModel;
import de.tum.ocd.types.DataPerWheel;

/** Counterpart of {@code tam::ocd::steering_actuator::PT1SteeringActuatorModel}. */
public final class PT1SteeringActuatorModel implements SteeringActuatorModel<PT1DriverInput> {
    /** Parameters of the PT1 steering actuator. */
    public static final class Parameters {
        public double tPT1 = 0.06;
        public double angleMaxRad = 0.3;
        public double angleRateMaxRadps = 0.5;
        public double staticOffsetRad = 0.0;
    }

    private static final int STATE_POSITION_RAD = 0;
    private static final int STATE_VECTOR_LENGTH = 1;

    private final Parameters p = new Parameters();
    private final DataPerWheel steeringAngles = new DataPerWheel();

    private double positionRad;
    private double positionRateRadps;
    private double requestedSteeringAngleRad;
    private double measuredSteeringAngleRad;
    private double actualSteeringAngleRad;

    public Parameters parameters() {
        return p;
    }

    @Override
    public int stateVectorLength() {
        return STATE_VECTOR_LENGTH;
    }

    @Override
    public void readStateVector(double[] x, int offset) {
        positionRad = x[offset + STATE_POSITION_RAD];
    }

    @Override
    public void writeDerivative(double[] xDot, int offset) {
        xDot[offset + STATE_POSITION_RAD] = positionRateRadps;
    }

    @Override
    public void setDriverInput(PT1DriverInput input) {
        requestedSteeringAngleRad = input.steeringAngleRad;
    }

    @Override
    public void setLoad(DataPerWheel steeringLoadTorquePerWheelNm) {
        // The PT1 actuator is not load dependent.
    }

    @Override
    public void evaluate() {
        double xDot = (requestedSteeringAngleRad - positionRad) / p.tPT1;
        // Enforce the maximum rate
        xDot = Math.min(Math.max(xDot, -p.angleRateMaxRadps), p.angleRateMaxRadps);
        // Enforce the maximum angle
        if (positionRad <= -p.angleMaxRad) {
            xDot = Math.max(0.0, xDot);
        }
        if (positionRad >= p.angleMaxRad) {
            xDot = Math.min(0.0, xDot);
        }
        positionRateRadps = xDot;
        measuredSteeringAngleRad = positionRad;
        actualSteeringAngleRad = measuredSteeringAngleRad + p.staticOffsetRad;
    }

    @Override
    public DataPerWheel steeringAngles() {
        // Parallel steering on the front axle, no rear axle steering.
        steeringAngles.set(actualSteeringAngleRad, actualSteeringAngleRad, 0.0, 0.0);
        return steeringAngles;
    }

    /** Measured steering angle, the feedback signal of the actuator. */
    public double measuredSteeringAngleRad() {
        return measuredSteeringAngleRad;
    }
}
