package de.tum.ocd.model;

import de.tum.ocd.types.DataPerWheel;

/**
 * Counterpart of {@code tam::ocd::interfaces::DrivetrainModelBase}.
 *
 * @param <I> driver input type. Mutable input objects are used instead of boxed primitives so that
 *     setting an input never allocates.
 */
public interface DrivetrainModel<I> extends StatefulSubmodel {
    void setDriverInput(I input);

    void setLoad(DataPerWheel drivetrainLoadTorquePerWheelNm);

    /** Wheel speeds, valid after {@link #evaluate()}. */
    DataPerWheel wheelSpeeds();
}
