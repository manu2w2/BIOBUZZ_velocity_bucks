package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;

public class IntakeCommand extends CommandBase {
  private final IntakeSubsystem intake;
  private final TransferSubsystem transfer;
  private final BooleanSupplier toggleButton;
  private final BooleanSupplier reverse;
  private final BooleanSupplier feedRequested;
  private boolean toggleWasPressed;
  private boolean collectionEnabled;
  private String status = "Detenidos";

  public IntakeCommand(IntakeSubsystem intake, TransferSubsystem transfer,
      BooleanSupplier toggleButton, BooleanSupplier reverse, BooleanSupplier feedRequested) {
    this.intake = intake;
    this.transfer = transfer;
    this.toggleButton = toggleButton;
    this.reverse = reverse;
    this.feedRequested = feedRequested;
    addRequirements(intake, transfer);
  }

  @Override
  public void initialize() {
    toggleWasPressed = toggleButton.getAsBoolean();
    collectionEnabled = false;
    stopIntake();
  }

  @Override
  public void execute() {
    boolean pressed = toggleButton.getAsBoolean();
    boolean reversePressed = reverse.getAsBoolean();
    if (pressed && !toggleWasPressed && !reversePressed) {
      collectionEnabled = !collectionEnabled;
    }
    toggleWasPressed = pressed;

    if (reversePressed) {
      intake.outtake();
      transfer.outtake();
      status = "Reversa";
    } else if (feedRequested.getAsBoolean()) {
      intake.feed();
      transfer.feed();
      status = "Alimentando";
    } else if (collectionEnabled) {
      intake.intake();
      transfer.collect();
      status = "Recogiendo";
    } else {
      stopIntake();
    }
  }

  @Override
  public void end(boolean interrupted) {
    stopIntake();
  }

  public String getStatus() {
    return status;
  }

  private void stopIntake() {
    status = "Detenidos";
    try {
      transfer.stop();
    } finally {
      intake.stop();
    }
  }
}
