package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.constants.ShooterConfig;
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
      double rpm = ShooterConfig.SHOOTER_TARGET_RPM;
      if (rpm != shooter.getTargetRpm() && Double.isFinite(rpm)
          && rpm > 0 && rpm <= RobotConstants.SHOOTER_FREE_SPEED_RPM) {
        shooter.setTargetRpm(rpm);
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
