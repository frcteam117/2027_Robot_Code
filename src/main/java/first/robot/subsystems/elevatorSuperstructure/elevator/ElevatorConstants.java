package first.robot.subsystems.elevatorSuperstructure.elevator;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;

public class ElevatorConstants {
  public static final int leaderCANID = 15;
  public static final int followerCANID = 14;
  // TODO: adjust these for the in -> rot calculation
  public static final double topRotations =
      24.45; // probably incorrect value, maybe must divide by 3. or measure manually
  //   public static final int midRotations = 50; // these 3 are in mechanism rotations (NOT geared
  // down)
public static final double mechanismMass = 5; // in kg
  public static final double mechanismPulleyRadius = 0.05; // in m

  public static final double bottomRotations = 0;
  public static final double rotRate = 5; // 5.0; // TODO: adjust when testing for vel changes

  public static final double gearRatio =
      3.0; // TODO: change, and add rads -> mps conversion to elevator inputs
  public static final double mechanismMOI = 0.005; // the carriage mass in kg * pulley radius^2

  public static final TalonFXConfiguration talonFXConfigs = new TalonFXConfiguration();
  public static final TalonFXConfiguration talonFXFollowerConfigs = new TalonFXConfiguration();

  public static final String tuningPrefix = "/Tuning/Elevator_";

  public static final LoggedNetworkNumber tunable_kS =
      new LoggedNetworkNumber(tuningPrefix + "kS", 0);
  public static final LoggedNetworkNumber tunable_kV =
      new LoggedNetworkNumber(tuningPrefix + "kV", 0.3);
  public static final LoggedNetworkNumber tunable_kA =
      new LoggedNetworkNumber(tuningPrefix + "kA", 0);
  public static final LoggedNetworkNumber tunable_kP =
      new LoggedNetworkNumber(tuningPrefix + "kP", 15); // higher = more accurate (less error)
  // no kI
  public static final LoggedNetworkNumber tunable_kD =
      new LoggedNetworkNumber(tuningPrefix + "kD", 0);
  public static final LoggedNetworkNumber tunable_kG =
      new LoggedNetworkNumber(tuningPrefix + "kG", 0.28); // 0.0102
  // set slot 0 gains
  public ElevatorConstants() {
    var slot0Configs = talonFXConfigs.Slot0;
    // FIX ALL THE VALUES THEY ARE WRONG
    slot0Configs.kS = tunable_kS.getAsDouble();
    slot0Configs.kV = tunable_kV.getAsDouble();
    slot0Configs.kA = tunable_kA.getAsDouble();
    slot0Configs.kP = tunable_kP.getAsDouble();
    slot0Configs.kI = 0;
    slot0Configs.kD = tunable_kD.getAsDouble();
    slot0Configs.kG = tunable_kG.getAsDouble();

    slot0Configs.GravityType = GravityTypeValue.valueOf(0);

    var feedbackConfigs = talonFXConfigs.Feedback;
    feedbackConfigs.SensorToMechanismRatio =
        ElevatorConstants.gearRatio; // to fix the mechanism rotations conversion issue :)

    var motionMagicConfigs = talonFXConfigs.MotionMagic;
    motionMagicConfigs.MotionMagicCruiseVelocity = rotRate;
    motionMagicConfigs.MotionMagicAcceleration = rotRate * 2;
    motionMagicConfigs.MotionMagicJerk = rotRate * 20;
  }
}
