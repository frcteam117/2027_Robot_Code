package first.robot.subsystems.elevatorSuperstructure.elevator;


import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;

public class ElevatorConstants {
  public static final int leaderCANID = 15;
  public static final int followerCANID = 14;
  // value where the carriage reaches the initial top and the elevator expands upward as well
  public static final double firstStageRotations = 9.17; // ADD ACTUAL VALUE FROM ROBOT
  public static final double topRotations =
      24.45;
  public static final double xOffsetFromOrigin = 0.0635; // in m
  // GUESSING ON THIS: ADD ACTUAL VALUE FROM CAD VVV
  public static final double zOffsetFromBellypan = 0.0635*2.5; // in m
  public static final double mechanismHeightStage1 = 1.1161829086; // in m
  public static final double mechanismWidth = 0.0508; // in m
  
  public static final double mechanismMass = 5; // in kg
  public static final double mechanismPulleyRadius = 0.05; // in m

  public static final double bottomRotations = 0;
  public static final double rotRate = 5; // 5.0; // TODO: adjust when testing for vel changes

  public static final double gearRatio =
      3.0; // TODO: change, and add rads -> mps conversion to elevator inputs
  public static final double mechanismMOI = 0.005; // the carriage mass in kg * pulley radius^2

  public static final TalonFXConfiguration talonFXConfigs = new TalonFXConfiguration();
  public static final TalonFXConfiguration talonFXFollowerConfigs = new TalonFXConfiguration();

  public static final String tuningPrefix = "/Elevator/";

  // REAL:
  public static final TunableDouble tunable_kS =
      Tunables.addDouble(tuningPrefix + "kS", 0);
  public static final TunableDouble tunable_kV =
      Tunables.addDouble(tuningPrefix + "kV", 1); //
  public static final TunableDouble tunable_kA =
      Tunables.addDouble(tuningPrefix + "kA", 0.1); //
  public static final TunableDouble tunable_kP =
      Tunables.addDouble(tuningPrefix + "kP", 50); // higher = more accurate (less error)
  // no kI
  public static final TunableDouble tunable_kD =
      Tunables.addDouble(tuningPrefix + "kD", 0);
  public static final TunableDouble tunable_kG =
      Tunables.addDouble(tuningPrefix + "kG", 0.28); // 0.0102


// SIM:
//   public static final TunableDouble tunable_kS =
//       Tunables.addDouble(tuningPrefix + "kS", 0.1);
//   public static final TunableDouble tunable_kV =
//       Tunables.addDouble(tuningPrefix + "kV", 0.5); //
//   public static final TunableDouble tunable_kA =
//       Tunables.addDouble(tuningPrefix + "kA", 0.1); //
//   public static final TunableDouble tunable_kP =
//       Tunables.addDouble(tuningPrefix + "kP", 10); // higher = more accurate (less error)
//   // no kI
//   public static final TunableDouble tunable_kD =
//       Tunables.addDouble(tuningPrefix + "kD", 0);
//   public static final TunableDouble tunable_kG =
//       Tunables.addDouble(tuningPrefix + "kG", 0.28); // 0.0102
  // set slot 0 gains
  static {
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
