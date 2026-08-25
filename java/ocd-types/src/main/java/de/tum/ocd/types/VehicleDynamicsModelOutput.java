package de.tum.ocd.types;

/** Counterpart of {@code tam::ocd::types::VehicleDynamicsModelOutput}. */
public final class VehicleDynamicsModelOutput {
    public final Vector3D positionM = new Vector3D();
    public final Vector3D velocityMps = new Vector3D();
    public final Vector3D accelerationMps2 = new Vector3D();
    public final Vector3D orientationRad = new Vector3D();
    public final Vector3D angularVelocityRadps = new Vector3D();
    public final Vector3D angularAccelerationRadps2 = new Vector3D();
    public final DataPerWheel tireLongitudinalSlipPerWheel = new DataPerWheel();
    public final DataPerWheel tireSlipAnglePerWheelRad = new DataPerWheel();
    public final DataPerWheel longitudinalTireForceTireFramePerWheelN = new DataPerWheel();
    public final DataPerWheel lateralTireForceTireFramePerWheelN = new DataPerWheel();
    public final DataPerWheel verticalTireForcePerWheelN = new DataPerWheel();

    public void copyFrom(VehicleDynamicsModelOutput other) {
        positionM.copyFrom(other.positionM);
        velocityMps.copyFrom(other.velocityMps);
        accelerationMps2.copyFrom(other.accelerationMps2);
        orientationRad.copyFrom(other.orientationRad);
        angularVelocityRadps.copyFrom(other.angularVelocityRadps);
        angularAccelerationRadps2.copyFrom(other.angularAccelerationRadps2);
        tireLongitudinalSlipPerWheel.copyFrom(other.tireLongitudinalSlipPerWheel);
        tireSlipAnglePerWheelRad.copyFrom(other.tireSlipAnglePerWheelRad);
        longitudinalTireForceTireFramePerWheelN.copyFrom(
                other.longitudinalTireForceTireFramePerWheelN);
        lateralTireForceTireFramePerWheelN.copyFrom(other.lateralTireForceTireFramePerWheelN);
        verticalTireForcePerWheelN.copyFrom(other.verticalTireForcePerWheelN);
    }
}
