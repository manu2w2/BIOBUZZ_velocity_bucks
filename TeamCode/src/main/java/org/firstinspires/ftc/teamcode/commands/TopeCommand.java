package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.subsystems.TwoPositionServoSubsystem;

public class TopeCommand extends CommandBase {
  private final TwoPositionServoSubsystem tope;
  private final BooleanSupplier holdButton;
  private boolean armed;

  public TopeCommand(TwoPositionServoSubsystem tope, BooleanSupplier holdButton) {
    this.tope = tope;
    this.holdButton = holdButton;
    addRequirements(tope);
  }

  @Override
  public void initialize() {
    armed = !holdButton.getAsBoolean();
    tope.setActive(false);
  }

  @Override
  public void execute() {
    boolean pressed = holdButton.getAsBoolean();
    if (!pressed) armed = true;
    tope.setActive(armed && pressed);
  }

  @Override
  public void end(boolean interrupted) {
    tope.stop();
  }
}
