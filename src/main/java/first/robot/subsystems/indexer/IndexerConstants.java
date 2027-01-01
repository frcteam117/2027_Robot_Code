package first.robot.subsystems.indexer;

import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfigurator;

import first.robot.Constants;
import first.robot.generated.TunerConstants;

public class IndexerConstants {
  public static final CANBus kCANBus = TunerConstants.kCANBus1; // TODO: THIS MIGHT BE WRONG
  public static final int CAN_ID = 62; // TODO: THIS IS WRONG
  public static final double simMOI = 0.005; // TODO: THIS IS ALSO WRONG
  public static final double gearRatio = 3; // TODO: ALSO WRONG

  public static final double fastSpeed = 67; // TODO: WRONG AS WELL
  public static final double slowSpeed = 21; // TODO: YEAH THIS IS WRONG

  public static final TalonFXConfiguration talonFXConfigs = new TalonFXConfiguration();
  public static final CurrentLimitsConfigs currentLimits = new CurrentLimitsConfigs();

  public static Slot0Configs slot0Configs = talonFXConfigs.Slot0;

  public static final TunableDouble tunable_kS;
  public static final TunableDouble tunable_kV;
  public static final TunableDouble tunable_kA;
  public static final TunableDouble tunable_kP;
  public static final TunableDouble tunable_kI;
  public static final TunableDouble tunable_kD;

  static {
    final String tuningPrefix = "Indexer/";
    switch (Constants.currentMode) {
      case REAL:
        tunable_kS = Tunables.addDouble(tuningPrefix + "kS", 0.05);// TODO: Yeah the pid is obviously wrong as well...
        tunable_kV = Tunables.addDouble(tuningPrefix + "kV", 0.12);
        tunable_kA = Tunables.addDouble(tuningPrefix + "kA", 0.01);
        tunable_kP = Tunables.addDouble(tuningPrefix + "kP", 0.1);
        tunable_kI = Tunables.addDouble(tuningPrefix + "kI", 0.0);
        tunable_kD = Tunables.addDouble(tuningPrefix + "kD", 0.0);
        break;

      case SIM:
        tunable_kS = Tunables.addDouble(tuningPrefix + "kS", 0.0);
        tunable_kV = Tunables.addDouble(tuningPrefix + "kV", 0.12);
        tunable_kA = Tunables.addDouble(tuningPrefix + "kA", 0.01);
        tunable_kP = Tunables.addDouble(tuningPrefix + "kP", 0.1);
        tunable_kI = Tunables.addDouble(tuningPrefix + "kI", 0.0);
        tunable_kD = Tunables.addDouble(tuningPrefix + "kD", 0.0);
        break;

      default:
        tunable_kS = Tunables.addDouble(tuningPrefix + "kS", 0.0);
        tunable_kV = Tunables.addDouble(tuningPrefix + "kV", 0.0);
        tunable_kA = Tunables.addDouble(tuningPrefix + "kA", 0.0);
        tunable_kP = Tunables.addDouble(tuningPrefix + "kP", 0.0);
        tunable_kI = Tunables.addDouble(tuningPrefix + "kI", 0.0);
        tunable_kD = Tunables.addDouble(tuningPrefix + "kD", 0.0);
        break;
    }

    slot0Configs.kS = tunable_kS.getAsDouble();
    slot0Configs.kV = tunable_kV.getAsDouble();
    slot0Configs.kA = tunable_kA.getAsDouble();
    slot0Configs.kP = tunable_kP.getAsDouble();
    slot0Configs.kI = tunable_kI.getAsDouble();
    slot0Configs.kD = tunable_kD.getAsDouble();
    
    talonFXConfigs.Feedback.SensorToMechanismRatio = gearRatio;
    currentLimits.StatorCurrentLimit = 67; // TODO: MORE WRONG STUFF
    talonFXConfigs.withCurrentLimits(currentLimits);
    talonFXConfigs.withSlot0(slot0Configs);
  }

}
