package first.robot.subsystems.indexer;

import org.wpilib.command2.Command;

public class IndexerCommands {
  public static Command runForwardFast(IndexerSubsystem indexer) {
    return indexer.run(()->{indexer.setVelocity(IndexerConstants.fastSpeed);});
  }

  public static Command runForwardSlow(IndexerSubsystem indexer) {
    return indexer.run(()->{indexer.setVelocity(IndexerConstants.slowSpeed);});
  }

  public static Command runBackwardFast(IndexerSubsystem indexer) {
    return indexer.run(()->{indexer.setVelocity(0-IndexerConstants.fastSpeed);});
  }

  public static Command runBackwardSlow(IndexerSubsystem indexer) {
    return indexer.run(()->{indexer.setVelocity(0-IndexerConstants.slowSpeed);});
  }
  
  public static Command stop(IndexerSubsystem indexer) {
    return indexer.run(() -> {
      indexer.stop();
    });
  }
}
