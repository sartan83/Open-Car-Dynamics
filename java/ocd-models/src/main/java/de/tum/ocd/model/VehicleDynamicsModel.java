package de.tum.ocd.model;

import de.tum.ocd.types.DataPerWheel;
import de.tum.ocd.types.ExternalInfluences;
import de.tum.ocd.types.VehicleDynamicsModelOutput;

/** Counterpart of {@code tam::ocd::interfaces::VehicleDynamicsModelBase}. */
public interface VehicleDynamicsModel extends StatefulSubmodel {
    void setWheelSpeeds(DataPerWheel wheelSpeedsRadps);

    void setSteeringAngles(DataPerWheel steeringAnglePerWheelRad);

    void setExternalInfluences(ExternalInfluences externalInfluences);

    /** Load torque acting on the drivetrain, valid after {@link #evaluate()}. */
    DataPerWheel wheelLoad();

    /** Load torque acting on the steering actuator, valid after {@link #evaluate()}. */
    DataPerWheel steeringLoad();

    /** Model output, valid after {@link #evaluate()}. */
    VehicleDynamicsModelOutput output();
}
