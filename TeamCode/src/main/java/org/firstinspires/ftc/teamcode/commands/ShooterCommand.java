package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

public class ShooterCommand extends CommandBase {
  private final ShooterSubsystem shooter;
  private final BooleanSupplier toggleButton;
  private final BooleanSupplier fireRequested;
  private boolean toggleWasPressed;
  private boolean manualEnabled;

  public ShooterCommand(ShooterSubsystem shooter, BooleanSupplier toggleButton,
      BooleanSupplier fireRequested) {
    this.shooter = shooter;
    this.toggleButton = toggleButton;
    this.fireRequested = fireRequested;
    addRequirements(shooter);
  }

  @Override
  public void initialize() {
    toggleWasPressed = toggleButton.getAsBoolean();
    manualEnabled = false;
    shooter.stop();
  }

  @Override
  public void execute() {
    boolean pressed = toggleButton.getAsBoolean();
    if (pressed && !toggleWasPressed) {
      manualEnabled = !manualEnabled;
    }
    toggleWasPressed = pressed;
    if (manualEnabled || fireRequested.getAsBoolean()) {
      double velocity = ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND;
      if (velocity != shooter.getTargetTicksPerSecond() && Double.isFinite(velocity)
          && velocity > 0 && velocity <= RobotConstants.SHOOTER_FREE_SPEED_TICKS_PER_SECOND) {
        shooter.setTargetTicksPerSecond(velocity);
      }
      if (isActive()) shooter.update();
    } else if (isActive()) {
      shooter.stop();
    }
  }

  public boolean isActive() {
    return shooter.isActive();
  }

  @Override
  public void end(boolean interrupted) {
    shooter.stop();
  }
}
