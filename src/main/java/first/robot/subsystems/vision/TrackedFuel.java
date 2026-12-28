package first.robot.subsystems.vision;

import java.util.List;
import java.util.UUID;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.RobotController;

public class TrackedFuel {
  //
  private final double acceptableDistOffset =
      0.05; // pose can be 0.05 meters off and still be considered the same fuel
  // private final double rotOffset = ;
  //
  private List<Fuel> trackedFuel;

  public class Fuel {
    public String id;
    public Pose2d lastSeenPose;
    public double lastSeenTimeStamp;

    public Fuel(Pose2d initialPose, double initialTimeStamp) {
      // they need specific identification methods, but i'm not sure if this is best
      // also #whatif2arethesame
      this.id = UUID.randomUUID().toString();
      this.lastSeenPose = initialPose;
      this.lastSeenTimeStamp = initialTimeStamp;
    }
  }

  public TrackedFuel(List<Fuel> fuel) {
    this.trackedFuel = fuel;
  }

  // ** loops through tracked poses & updates existing fuel and adds new ones */
  // TODO: use hash sets to save memory/time?
  // because right now it loops through the whole list several times per loop and thats not great
  // esp
  // with more gamepieces
  // TODO: figure out how to actually use a hash set for this
  public void updateOneFuelPositionWithTime(Pose2d pose, double timeStamp) {
    boolean addFuel = true;
    if (trackedFuel.size() > 0) {
      for (Fuel fuel : trackedFuel) {
        if (isPoseNear(fuel.lastSeenPose, pose, acceptableDistOffset)) {
          fuel.lastSeenPose = pose;
          fuel.lastSeenTimeStamp = timeStamp;
          addFuel = false;
          break;
        }
      }
    }
    if (addFuel) {
      trackedFuel.add(new Fuel(pose, timeStamp));
    }
  }

  /** removes all fuel that havent been seen in 3 seconds or more from trackedFuel */
  // TODO: fix the index thingy
  // iterate backwards so u dont mess up the other indexes ^^
  public void clearOutdatedFuel() {
    if (trackedFuel.size() > 0) {
      for (int i = trackedFuel.size() - 1; i >= 0; i--) {
        var fuel = trackedFuel.get(i);
        double timeSinceSeen = RobotController.getTime() - fuel.lastSeenTimeStamp;
        if (timeSinceSeen > 3e6) { // 3 million microseconds
          if (!(trackedFuel.size() < 2)) {
            trackedFuel.remove(i);
          }
        }
      }
    }
  }

  public List<Fuel> getFuel() {
    return trackedFuel;
  }

  /** returns the position of the fuel with a given ID */
  public Pose2d getFuelPoseFromID(String id) {
    if (id != null) {
      if (trackedFuel.size() > 0) {
        for (Fuel fuel : trackedFuel) {
          if (fuel.id.equals(id)) {
            return fuel.lastSeenPose;
          }
        }
      }
      return null;
    } else {
      return null;
    }
  }

  /** Checks if pose1 is within an acceptable offset of pose2 */
  private boolean isPoseNear(Pose2d pose1, Pose2d pose2, double acceptableOffset) {
    boolean isNear =
        (Math.abs(pose1.getMeasureX().baseUnitMagnitude() - pose2.getMeasureX().baseUnitMagnitude())
                <= acceptableOffset)
            && (Math.abs(
                    pose1.getMeasureY().baseUnitMagnitude()
                        - pose2.getMeasureY().baseUnitMagnitude())
                <= acceptableOffset);
    return isNear;
  }
}
