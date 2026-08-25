package de.tum.ocd.model.vehicledynamics;

import de.tum.ocd.math.Interpolation;
import de.tum.ocd.model.AerodynamicsModel;
import de.tum.ocd.model.TireModel;
import de.tum.ocd.model.VehicleDynamicsModel;
import de.tum.ocd.types.AeroModelInput;
import de.tum.ocd.types.AeroModelOutput;
import de.tum.ocd.types.DataPerWheel;
import de.tum.ocd.types.ExternalInfluences;
import de.tum.ocd.types.TireModelInput;
import de.tum.ocd.types.TireModelOutput;
import de.tum.ocd.types.VehicleDynamicsModelOutput;

/**
 * Counterpart of {@code tam::ocd::vehicle_dynamics::VehicleDynamicsSingleTrackModel}.
 *
 * <p>The C++ template parameters for the tire and aerodynamics model are replaced by constructor
 * injection: the models are stored in {@code final} fields so that the JIT can devirtualize the
 * calls after the call sites have become monomorphic.
 *
 * <p>All per-wheel intermediate results are kept in preallocated {@code double[4]} arrays instead of
 * {@code DataPerWheel<Eigen::Vector2d>} so that a step does not allocate.
 */
public final class VehicleDynamicsSingleTrackModel implements VehicleDynamicsModel {
    /** Parameters of the single track vehicle dynamics model. */
    public static final class Parameters {
        public double massVehicleKg = 800.0;
        public double momentOfInertiaZKgm2 = 1000.0;
        public double wheelbaseM = 3.2;
        public double cogDistanceFromFrontAxleM = 1.724;
        public double rollingRadiusFrontM = 0.3;
        public double rollingRadiusRearM = 0.3;
        public double rollingResistanceCoefficient = 0.025;
        public double[] rollingRadiusVelocityPointsMps = {0.0, 100.0};
        public double[] rollingRadiusVelocityFactors = {1.0, 1.0};
    }

    private static final int X_M = 0;
    private static final int Y_M = 1;
    private static final int PSI_RAD = 2;
    private static final int V_X_MPS = 3;
    private static final int V_Y_MPS = 4;
    private static final int PSI_DOT_RADPS = 5;
    private static final int STATE_VECTOR_LENGTH = 6;

    private static final int FL = 0;
    private static final int FR = 1;
    private static final int RL = 2;
    private static final int RR = 3;
    private static final int WHEEL_COUNT = 4;

    private static final double G_CONST = 9.81;

    /** {@code tam::constants::g_earth} is a float in C++, which is visible in the output. */
    private static final double G_EARTH = 9.81f;

    private final Parameters p = new Parameters();
    private final TireModel[] tireModels = new TireModel[WHEEL_COUNT];
    private final AerodynamicsModel aeroModel;

    private final double[] x = new double[STATE_VECTOR_LENGTH];
    private final double[] xDot = new double[STATE_VECTOR_LENGTH];

    private final double[] wheelSpeedsRadps = new double[WHEEL_COUNT];
    private final double[] steeringAngleRad = new double[WHEEL_COUNT];
    private final double[] lambdaMue = new double[WHEEL_COUNT];

    private final double[] effectiveSteeringAngleRad = new double[WHEEL_COUNT];
    private final double[] dynamicTireRadiusM = new double[WHEEL_COUNT];
    private final double[] verticalTireForceN = new double[WHEEL_COUNT];
    private final double[] velWheelOverGroundX = new double[WHEEL_COUNT];
    private final double[] velWheelOverGroundY = new double[WHEEL_COUNT];
    private final double[] velWheelOverGroundTireFrameX = new double[WHEEL_COUNT];
    private final double[] velWheelOverGroundTireFrameY = new double[WHEEL_COUNT];
    private final double[] velTireRotationMps = new double[WHEEL_COUNT];
    private final double[] tireLongitudinalSlip = new double[WHEEL_COUNT];
    private final double[] tireSlipAngleRad = new double[WHEEL_COUNT];
    private final double[] tireForceTireFrameX = new double[WHEEL_COUNT];
    private final double[] tireForceTireFrameY = new double[WHEEL_COUNT];
    private final double[] tireForceX = new double[WHEEL_COUNT];
    private final double[] tireForceY = new double[WHEEL_COUNT];
    private final double[] tireRollingResistanceN = new double[WHEEL_COUNT];

    private final AeroModelInput aeroInput = new AeroModelInput();
    private final AeroModelOutput aeroOutput = new AeroModelOutput();
    private final TireModelInput tireInput = new TireModelInput();
    private final TireModelOutput tireOutput = new TireModelOutput();

    private final DataPerWheel drivetrainLoadTorqueNm = new DataPerWheel();
    private final DataPerWheel steeringLoadTorqueNm = new DataPerWheel();
    private final VehicleDynamicsModelOutput output = new VehicleDynamicsModelOutput();

    private double externalForceX;
    private double externalForceY;
    private double externalForceZ;
    private double externalTorqueY;
    private double externalTorqueZ;

    private double lR;
    private double aeroForceX;
    private double aeroForceY;
    private double aeroForceZ;
    private double aeroTorqueY;
    private double aeroTorqueZ;
    private double resultingForceX;
    private double resultingForceY;
    private double resultingTorqueZ;

    public VehicleDynamicsSingleTrackModel(
            TireModel tireFrontLeft,
            TireModel tireFrontRight,
            TireModel tireRearLeft,
            TireModel tireRearRight,
            AerodynamicsModel aeroModel) {
        this.tireModels[FL] = tireFrontLeft;
        this.tireModels[FR] = tireFrontRight;
        this.tireModels[RL] = tireRearLeft;
        this.tireModels[RR] = tireRearRight;
        this.aeroModel = aeroModel;
        java.util.Arrays.fill(lambdaMue, 1.0);
    }

    public Parameters parameters() {
        return p;
    }

    @Override
    public int stateVectorLength() {
        return STATE_VECTOR_LENGTH;
    }

    @Override
    public void readStateVector(double[] state, int offset) {
        for (int i = 0; i < STATE_VECTOR_LENGTH; i++) {
            x[i] = state[offset + i];
        }
    }

    @Override
    public void writeDerivative(double[] derivative, int offset) {
        for (int i = 0; i < STATE_VECTOR_LENGTH; i++) {
            derivative[offset + i] = xDot[i];
        }
    }

    @Override
    public void setWheelSpeeds(DataPerWheel wheelSpeeds) {
        wheelSpeedsRadps[FL] = wheelSpeeds.frontLeft;
        wheelSpeedsRadps[FR] = wheelSpeeds.frontRight;
        wheelSpeedsRadps[RL] = wheelSpeeds.rearLeft;
        wheelSpeedsRadps[RR] = wheelSpeeds.rearRight;
    }

    @Override
    public void setSteeringAngles(DataPerWheel steeringAngles) {
        steeringAngleRad[FL] = steeringAngles.frontLeft;
        steeringAngleRad[FR] = steeringAngles.frontRight;
        steeringAngleRad[RL] = steeringAngles.rearLeft;
        steeringAngleRad[RR] = steeringAngles.rearRight;
    }

    @Override
    public void setExternalInfluences(ExternalInfluences externalInfluences) {
        externalForceX = externalInfluences.externalForceN.x;
        externalForceY = externalInfluences.externalForceN.y;
        externalForceZ = externalInfluences.externalForceN.z;
        externalTorqueY = externalInfluences.externalTorqueNm.y;
        externalTorqueZ = externalInfluences.externalTorqueNm.z;
        lambdaMue[FL] = externalInfluences.lambdaMue.frontLeft;
        lambdaMue[FR] = externalInfluences.lambdaMue.frontRight;
        lambdaMue[RL] = externalInfluences.lambdaMue.rearLeft;
        lambdaMue[RR] = externalInfluences.lambdaMue.rearRight;
        aeroInput.windMps.copyFrom(externalInfluences.windMps);
    }

    @Override
    public DataPerWheel wheelLoad() {
        return drivetrainLoadTorqueNm;
    }

    @Override
    public DataPerWheel steeringLoad() {
        return steeringLoadTorqueNm;
    }

    @Override
    public VehicleDynamicsModelOutput output() {
        return output;
    }

    @Override
    public void evaluate() {
        calculateIntermediateResults();
        calculateDrivetrainLoadTorqueNm();
        // The single track model does not model steering load torque.
        steeringLoadTorqueNm.fill(0.0);

        final double psi = x[PSI_RAD];
        final double vx = x[V_X_MPS];
        final double vy = x[V_Y_MPS];
        final double psiDot = x[PSI_DOT_RADPS];

        xDot[X_M] = Math.cos(psi) * vx - Math.sin(psi) * vy;
        xDot[Y_M] = Math.sin(psi) * vx + Math.cos(psi) * vy;
        xDot[PSI_RAD] = psiDot;
        xDot[V_X_MPS] = resultingForceX / p.massVehicleKg + psiDot * vy;
        xDot[V_Y_MPS] = resultingForceY / p.massVehicleKg - psiDot * vx;
        xDot[PSI_DOT_RADPS] = resultingTorqueZ / p.momentOfInertiaZKgm2;

        writeOutput();
    }

    private void calculateIntermediateResults() {
        lR = p.wheelbaseM - p.cogDistanceFromFrontAxleM;
        calculateEffectiveSteeringAngle();
        calcDynamicTireRadius();
        calculateAerodynamics();
        calculateVerticalTireForceN();
        calculateVelocityWheelOverGroundMps();
        calculateVelocityWheelOverGroundTireFrameMps();
        calculateVelocityTireRotationMps();
        calculateTireLongitudinalSlip();
        calculateTireSlipAngleRad();
        calculateTireForcesTireFrameN();
        calculateTireForcesN();
        calculateTireRollingResistanceN();
        calculateResultingForceN();
        calculateResultingTorqueNm();
    }

    /** Single track: average the left/right steering angles per axle. */
    private void calculateEffectiveSteeringAngle() {
        final double meanFront = 0.5 * (steeringAngleRad[FL] + steeringAngleRad[FR]);
        final double meanRear = 0.5 * (steeringAngleRad[RL] + steeringAngleRad[RR]);
        effectiveSteeringAngleRad[FL] = meanFront;
        effectiveSteeringAngleRad[FR] = meanFront;
        effectiveSteeringAngleRad[RL] = meanRear;
        effectiveSteeringAngleRad[RR] = meanRear;
    }

    private void calcDynamicTireRadius() {
        final double scale =
                Interpolation.interp(
                        x[V_X_MPS], p.rollingRadiusVelocityPointsMps, p.rollingRadiusVelocityFactors);
        dynamicTireRadiusM[FL] = p.rollingRadiusFrontM * scale;
        dynamicTireRadiusM[FR] = p.rollingRadiusFrontM * scale;
        dynamicTireRadiusM[RL] = p.rollingRadiusRearM * scale;
        dynamicTireRadiusM[RR] = p.rollingRadiusRearM * scale;
    }

    private void calculateAerodynamics() {
        aeroInput.vxMps = x[V_X_MPS];
        aeroInput.vyMps = x[V_Y_MPS];
        aeroInput.pitchAngleRad = 0.0;
        aeroInput.zM = 0.0;
        aeroModel.evaluate(aeroInput, aeroOutput);
        aeroForceX = aeroOutput.forceCogN.x;
        aeroForceY = aeroOutput.forceCogN.y;
        aeroForceZ = aeroOutput.forceCogN.z;
        aeroTorqueY = aeroOutput.torqueNm.y;
        aeroTorqueZ = aeroOutput.torqueNm.z;
    }

    /**
     * Quasi-static vertical load distribution including aero and external forces/moments. The z-up
     * convention means downforce is a negative F_z, hence {@code -F_z} adds load.
     */
    private void calculateVerticalTireForceN() {
        final double totalVerticalLoad = p.massVehicleKg * G_CONST - aeroForceZ - externalForceZ;
        // Positive pitch moment = nose down = increases front axle load. Roll is neglected.
        final double pitchMoment = aeroTorqueY + externalTorqueY;
        final double frontAxleLoad = (totalVerticalLoad * lR + pitchMoment) / p.wheelbaseM;
        final double rearAxleLoad = totalVerticalLoad - frontAxleLoad;
        verticalTireForceN[FL] = Math.max(0.001, frontAxleLoad / 2.0);
        verticalTireForceN[FR] = verticalTireForceN[FL];
        verticalTireForceN[RL] = Math.max(0.001, rearAxleLoad / 2.0);
        verticalTireForceN[RR] = verticalTireForceN[RL];
    }

    /** Single track: no track width, so left equals right. */
    private void calculateVelocityWheelOverGroundMps() {
        final double vFrontY = x[V_Y_MPS] + p.cogDistanceFromFrontAxleM * x[PSI_DOT_RADPS];
        final double vRearY = x[V_Y_MPS] - lR * x[PSI_DOT_RADPS];
        velWheelOverGroundX[FL] = x[V_X_MPS];
        velWheelOverGroundX[FR] = x[V_X_MPS];
        velWheelOverGroundX[RL] = x[V_X_MPS];
        velWheelOverGroundX[RR] = x[V_X_MPS];
        velWheelOverGroundY[FL] = vFrontY;
        velWheelOverGroundY[FR] = vFrontY;
        velWheelOverGroundY[RL] = vRearY;
        velWheelOverGroundY[RR] = vRearY;
    }

    private void calculateVelocityWheelOverGroundTireFrameMps() {
        for (int i = 0; i < WHEEL_COUNT; i++) {
            final double angle = effectiveSteeringAngleRad[i];
            final double cos = Math.cos(angle);
            final double sin = Math.sin(angle);
            velWheelOverGroundTireFrameX[i] = cos * velWheelOverGroundX[i] + sin * velWheelOverGroundY[i];
            velWheelOverGroundTireFrameY[i] =
                    -sin * velWheelOverGroundX[i] + cos * velWheelOverGroundY[i];
        }
    }

    private void calculateVelocityTireRotationMps() {
        for (int i = 0; i < WHEEL_COUNT; i++) {
            velTireRotationMps[i] = dynamicTireRadiusM[i] * wheelSpeedsRadps[i];
        }
    }

    private void calculateTireLongitudinalSlip() {
        for (int i = 0; i < WHEEL_COUNT; i++) {
            final double velOverGround = velWheelOverGroundTireFrameX[i];
            final double slip =
                    (velTireRotationMps[i] - velOverGround) / Math.max(3.0, velOverGround);
            tireLongitudinalSlip[i] = Math.min(Math.max(slip, -1.0), 1.0);
        }
    }

    private void calculateTireSlipAngleRad() {
        for (int i = 0; i < WHEEL_COUNT; i++) {
            tireSlipAngleRad[i] =
                    -Math.atan2(
                            velWheelOverGroundTireFrameY[i],
                            Math.max(1.0, velWheelOverGroundTireFrameX[i]));
        }
    }

    private void calculateTireForcesTireFrameN() {
        if (isAtRest()) {
            for (int i = 0; i < WHEEL_COUNT; i++) {
                tireForceTireFrameX[i] = 0.0;
                tireForceTireFrameY[i] = 0.0;
            }
            return;
        }
        // Evaluation order and mirroring follow the C++ implementation.
        evaluateTireModel(FL, false);
        evaluateTireModel(RL, false);
        evaluateTireModel(FR, true);
        evaluateTireModel(RR, true);
    }

    private boolean isAtRest() {
        return x[V_X_MPS] * x[V_X_MPS] < 0.001
                && x[V_Y_MPS] * x[V_Y_MPS] < 0.001
                && wheelSpeedsRadps[FL] * wheelSpeedsRadps[FL] < 0.001
                && wheelSpeedsRadps[FR] * wheelSpeedsRadps[FR] < 0.001
                && wheelSpeedsRadps[RL] * wheelSpeedsRadps[RL] < 0.001
                && wheelSpeedsRadps[RR] * wheelSpeedsRadps[RR] < 0.001;
    }

    /** Mirrors the tire model for the right hand side wheels to account for asymmetry. */
    private void evaluateTireModel(int wheel, boolean mirror) {
        final int mirrorFactor = mirror ? -1 : 1;
        // No camber in the single track model.
        tireInput.set(
                tireLongitudinalSlip[wheel],
                mirrorFactor * tireSlipAngleRad[wheel],
                verticalTireForceN[wheel],
                0.0);
        tireModels[wheel].evaluate(tireInput, tireOutput);
        tireForceTireFrameX[wheel] = tireOutput.longitudinalForceN * lambdaMue[wheel];
        tireForceTireFrameY[wheel] = mirrorFactor * tireOutput.lateralForceN * lambdaMue[wheel];
    }

    /** Rotates the tire frame forces into the vehicle frame. */
    private void calculateTireForcesN() {
        for (int i = 0; i < WHEEL_COUNT; i++) {
            final double angle = -effectiveSteeringAngleRad[i];
            final double cos = Math.cos(angle);
            final double sin = Math.sin(angle);
            tireForceX[i] = cos * tireForceTireFrameX[i] + sin * tireForceTireFrameY[i];
            tireForceY[i] = -sin * tireForceTireFrameX[i] + cos * tireForceTireFrameY[i];
        }
    }

    private void calculateTireRollingResistanceN() {
        for (int i = 0; i < WHEEL_COUNT; i++) {
            tireRollingResistanceN[i] = verticalTireForceN[i] * p.rollingResistanceCoefficient;
        }
    }

    private void calculateResultingForceN() {
        final double lowSpeedScale = clamp(0.2 * (x[V_X_MPS] - 2.0), 0.0, 1.0);
        resultingForceX =
                tireForceX[FL]
                        + tireForceX[FR]
                        + tireForceX[RL]
                        + tireForceX[RR]
                        + aeroForceX
                        + externalForceX * lowSpeedScale;
        resultingForceY =
                tireForceY[FL]
                        + tireForceY[FR]
                        + tireForceY[RL]
                        + tireForceY[RR]
                        + aeroForceY
                        + externalForceY * lowSpeedScale;
    }

    private void calculateResultingTorqueNm() {
        resultingTorqueZ =
                (tireForceY[FL] + tireForceY[FR]) * p.cogDistanceFromFrontAxleM
                        - (tireForceY[RL] + tireForceY[RR]) * lR
                        + aeroTorqueZ
                        + externalTorqueZ;
    }

    private void calculateDrivetrainLoadTorqueNm() {
        drivetrainLoadTorqueNm.set(
                (tireForceTireFrameX[FL] + tireRollingResistanceN[FL]) * dynamicTireRadiusM[FL],
                (tireForceTireFrameX[FR] + tireRollingResistanceN[FR]) * dynamicTireRadiusM[FR],
                (tireForceTireFrameX[RL] + tireRollingResistanceN[RL]) * dynamicTireRadiusM[RL],
                (tireForceTireFrameX[RR] + tireRollingResistanceN[RR]) * dynamicTireRadiusM[RR]);
    }

    private void writeOutput() {
        output.positionM.set(x[X_M], x[Y_M], 0.0);
        output.orientationRad.set(0.0, 0.0, x[PSI_RAD]);
        output.velocityMps.set(x[V_X_MPS], x[V_Y_MPS], 0.0);
        output.angularVelocityRadps.set(0.0, 0.0, x[PSI_DOT_RADPS]);
        output.angularAccelerationRadps2.set(0.0, 0.0, xDot[PSI_DOT_RADPS]);
        setPerWheel(output.tireLongitudinalSlipPerWheel, tireLongitudinalSlip);
        setPerWheel(output.tireSlipAnglePerWheelRad, tireSlipAngleRad);
        setPerWheel(output.longitudinalTireForceTireFramePerWheelN, tireForceTireFrameX);
        setPerWheel(output.lateralTireForceTireFramePerWheelN, tireForceTireFrameY);
        setPerWheel(output.verticalTireForcePerWheelN, verticalTireForceN);
        // Convert the local accelerations to global accelerations, as an IMU would measure them.
        output.accelerationMps2.set(
                xDot[V_X_MPS] - x[PSI_DOT_RADPS] * x[V_Y_MPS],
                xDot[V_Y_MPS] + x[PSI_DOT_RADPS] * x[V_X_MPS],
                G_EARTH);
    }

    private static void setPerWheel(DataPerWheel target, double[] source) {
        target.set(source[FL], source[FR], source[RL], source[RR]);
    }

    private static double clamp(double value, double low, double high) {
        return Math.min(Math.max(value, low), high);
    }
}
