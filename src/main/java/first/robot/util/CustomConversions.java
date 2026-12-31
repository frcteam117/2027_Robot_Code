package first.robot.util;

import first.robot.subsystems.elevatorSuperstructure.elevator.ElevatorConstants;

public class CustomConversions {
    public static double elevatorRotationsToMeters(double pulleyRotations) {
        double circumferenceMeters = 2.0 * Math.PI * ElevatorConstants.mechanismPulleyRadius;
        double heightMeters = pulleyRotations * circumferenceMeters;

        return heightMeters;
    }
}
