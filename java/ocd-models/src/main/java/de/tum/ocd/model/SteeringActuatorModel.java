package de.tum.ocd.model;

import de.tum.ocd.types.DataPerWheel;

/**
 * Counterpart of {@code tam::ocd::interfaces::SteeringActuatorModelBase}.
 *
 * @param <I> driver input type
 */
public interface SteeringActuatorModel<I> extends StatefulSubmodel {
    void setDriverInput(I input);

    void setLoad(DataPerWheel steeringLoadTorquePerWheelNm);

    /** Steering angle per wheel, valid after {@link #evaluate()}. */
    DataPerWheel steeringAngles();
}
