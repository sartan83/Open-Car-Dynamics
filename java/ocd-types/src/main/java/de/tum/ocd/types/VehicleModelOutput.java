package de.tum.ocd.types;

/** Counterpart of {@code tam::ocd::types::VehicleModelOutput}. */
public final class VehicleModelOutput {
    public final VehicleDynamicsModelOutput vehicleDynamicsOutput = new VehicleDynamicsModelOutput();
    public final DataPerWheel wheelSpeedsRadps = new DataPerWheel();
    public final DataPerWheel drivetrainLoadTorquePerWheelNm = new DataPerWheel();
    public final DataPerWheel steeringAnglePerWheelRad = new DataPerWheel();
    public final DataPerWheel steeringLoadTorquePerWheelNm = new DataPerWheel();
}
