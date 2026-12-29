package first.robot.opmode;

import first.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.PeriodicOpMode;

class DriveBackThenShoot extends PeriodicOpMode {
  private final Robot robot;

  public DriveBackThenShoot(Robot robot) {
    this.robot = robot;
  }

  public Command autoCommand() {
    return Command.noRequirements(
            coroutine -> {
              coroutine.await(robot.drivetrain.arcadeDrive(() -> -0.2, () -> 0));
              coroutine.awaitAll(robot.intakeLauncher.shoot(), robot.feeder.feed());
            })
        .named("Drive Back Then Shoot");
  }

  @Override
  public void start() {
    Scheduler.getDefault().schedule(autoCommand());
    Scheduler.getDefault().schedule(robot.intakeLauncher.shoot());
    Scheduler.getDefault().schedule(robot.feeder.feed());
  }
}
