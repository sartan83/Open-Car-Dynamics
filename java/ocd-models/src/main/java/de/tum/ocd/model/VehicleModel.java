package de.tum.ocd.model;

import de.tum.ocd.math.DormandPrince45;
import de.tum.ocd.math.OdeSystem;
import de.tum.ocd.types.DataPerWheel;
import de.tum.ocd.types.ExternalInfluences;
import de.tum.ocd.types.VehicleModelOutput;

/**
 * Counterpart of {@code tam::ocd::VehicleModel<DT_MODEL_T, SA_MODEL_T, VD_MODEL_T>}.
 *
 * <p>The compile-time concatenation of the submodel state vectors is replaced by a runtime layout:
 * the offsets are queried from the submodels once in the constructor and are then constant for the
 * lifetime of the instance, so the composed state vector is a single preallocated {@code double[]}
 * exactly as in the Eigen version.
 *
 * @param <DI> drivetrain driver input type
 * @param <SI> steering actuator driver input type
 */
public final class VehicleModel<DI, SI> implements OdeSystem {
    private final DrivetrainModel<DI> drivetrainModel;
    private final SteeringActuatorModel<SI> steeringActuatorModel;
    private final VehicleDynamicsModel vehicleDynamicsModel;

    private final int offsetVehicleDynamics;
    private final int offsetDrivetrain;
    private final int offsetSteeringActuator;
    private final int stateVectorLength;

    private final double[] x;
    private final DormandPrince45 integrator;

    private final DataPerWheel wheelSpeedsRadps = new DataPerWheel();
    private final DataPerWheel steeringAnglePerWheelRad = new DataPerWheel();
    private final DataPerWheel drivetrainLoadTorquePerWheelNm = new DataPerWheel();
    private final DataPerWheel steeringLoadTorquePerWheelNm = new DataPerWheel();
    private final ExternalInfluences externalInfluences = new ExternalInfluences();
    private final VehicleModelOutput modelOutput = new VehicleModelOutput();

    private double integrationStepSizeS = 0.0008;

    public VehicleModel(
            DrivetrainModel<DI> drivetrainModel,
            SteeringActuatorModel<SI> steeringActuatorModel,
            VehicleDynamicsModel vehicleDynamicsModel) {
        this.drivetrainModel = drivetrainModel;
        this.steeringActuatorModel = steeringActuatorModel;
        this.vehicleDynamicsModel = vehicleDynamicsModel;

        this.offsetVehicleDynamics = 0;
        this.offsetDrivetrain = vehicleDynamicsModel.stateVectorLength();
        this.offsetSteeringActuator = offsetDrivetrain + drivetrainModel.stateVectorLength();
        this.stateVectorLength =
                offsetSteeringActuator + steeringActuatorModel.stateVectorLength();

        this.x = new double[stateVectorLength];
        this.integrator = new DormandPrince45(stateVectorLength);
        reset();
    }

    /** Integration step size of the fixed step integrator. */
    public void setIntegrationStepSizeS(double integrationStepSizeS) {
        this.integrationStepSizeS = integrationStepSizeS;
    }

    public double integrationStepSizeS() {
        return integrationStepSizeS;
    }

    @Override
    public int stateVectorLength() {
        return stateVectorLength;
    }

    /** Offset of the vehicle dynamics states inside the composed state vector. */
    public int offsetVehicleDynamics() {
        return offsetVehicleDynamics;
    }

    /** Offset of the drivetrain states inside the composed state vector. */
    public int offsetDrivetrain() {
        return offsetDrivetrain;
    }

    /** Offset of the steering actuator states inside the composed state vector. */
    public int offsetSteeringActuator() {
        return offsetSteeringActuator;
    }

    /** Composed state vector. Exposed for initialization and inspection, not for the hot path. */
    public double[] stateVector() {
        return x;
    }

    public void setDrivetrainInput(DI input) {
        drivetrainModel.setDriverInput(input);
    }

    public void setSteeringInput(SI input) {
        steeringActuatorModel.setDriverInput(input);
    }

    public ExternalInfluences externalInfluences() {
        return externalInfluences;
    }

    public VehicleModelOutput output() {
        return modelOutput;
    }

    /** Resets the inputs and the intermediate signals passed between the submodels. */
    public void reset() {
        wheelSpeedsRadps.fill(0.0);
        steeringAnglePerWheelRad.fill(0.0);
        drivetrainLoadTorquePerWheelNm.fill(0.0);
        steeringLoadTorquePerWheelNm.fill(0.0);
        externalInfluences.reset();
        setStateVectorOfModels(x);
    }

    /** Advances the model by one fixed integration step. Allocation free. */
    public void step() {
        integrator.step(this, 0.0, x, integrationStepSizeS);
        setStateVectorOfModels(x);

        modelOutput.vehicleDynamicsOutput.copyFrom(vehicleDynamicsModel.output());
        modelOutput.wheelSpeedsRadps.copyFrom(wheelSpeedsRadps);
        modelOutput.drivetrainLoadTorquePerWheelNm.copyFrom(drivetrainLoadTorquePerWheelNm);
        modelOutput.steeringAnglePerWheelRad.copyFrom(steeringAnglePerWheelRad);
        modelOutput.steeringLoadTorquePerWheelNm.copyFrom(steeringLoadTorquePerWheelNm);
    }

    @Override
    public void evaluate(double t, double[] state, double[] derivative) {
        setStateVectorOfModels(state);

        // Evaluate the steering actuator
        steeringActuatorModel.setLoad(steeringLoadTorquePerWheelNm);
        steeringActuatorModel.evaluate();
        steeringAnglePerWheelRad.copyFrom(steeringActuatorModel.steeringAngles());
        steeringActuatorModel.writeDerivative(derivative, offsetSteeringActuator);

        // Evaluate the vehicle dynamics
        vehicleDynamicsModel.setWheelSpeeds(wheelSpeedsRadps);
        vehicleDynamicsModel.setSteeringAngles(steeringAnglePerWheelRad);
        vehicleDynamicsModel.setExternalInfluences(externalInfluences);
        vehicleDynamicsModel.evaluate();
        drivetrainLoadTorquePerWheelNm.copyFrom(vehicleDynamicsModel.wheelLoad());
        steeringLoadTorquePerWheelNm.copyFrom(vehicleDynamicsModel.steeringLoad());
        vehicleDynamicsModel.writeDerivative(derivative, offsetVehicleDynamics);

        // Evaluate the drivetrain
        drivetrainModel.setLoad(drivetrainLoadTorquePerWheelNm);
        drivetrainModel.evaluate();
        wheelSpeedsRadps.copyFrom(drivetrainModel.wheelSpeeds());
        drivetrainModel.writeDerivative(derivative, offsetDrivetrain);
    }

    private void setStateVectorOfModels(double[] state) {
        vehicleDynamicsModel.readStateVector(state, offsetVehicleDynamics);
        drivetrainModel.readStateVector(state, offsetDrivetrain);
        steeringActuatorModel.readStateVector(state, offsetSteeringActuator);
    }
}
