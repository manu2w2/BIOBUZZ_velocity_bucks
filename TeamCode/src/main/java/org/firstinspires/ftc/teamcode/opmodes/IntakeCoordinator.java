package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TwoPositionServoSubsystem;

/** Aplica las órdenes al tope, intake y transfer con las lecturas más recientes del scheduler. */
final class IntakeCoordinator {
  private final IntakeSubsystem intake;
  private final TransferSubsystem transfer;
  private final TwoPositionServoSubsystem tope;
  private boolean toggleWasPressed;
  private boolean collectionEnabled;
  private boolean gateOpen;
  private double openUntil;
  private double closeUntil;
  private double intakePower;
  private double transferPower;
  private String status = "Detenidos";

  IntakeCoordinator(IntakeSubsystem intake, TransferSubsystem transfer,
      TwoPositionServoSubsystem tope) {
    this.intake = intake;
    this.transfer = transfer;
    this.tope = tope;
  }

  void start(double now, boolean togglePressed) {
    toggleWasPressed = togglePressed;
    collectionEnabled = false;
    gateOpen = false;
    stopMotors();
    tope.setActive(false);
    closeUntil = now + closeSeconds();
  }

  void update(double now, boolean toggle, boolean reverse, boolean requested, ShooterSubsystem shooter) {
    // Guarda el estado de recolección para retomarlo después de soltar el gatillo.
    if (toggle && !toggleWasPressed && !reverse && !requested) {
      collectionEnabled = !collectionEnabled;
    }
    toggleWasPressed = toggle;
    double feedIntake = ShooterConfig.feedIntakePower;
    double feedTransfer = ShooterConfig.feedTransferPower;
    boolean feedPowerValid = validPower(feedIntake, feedTransfer);
    boolean shooterReady = shooter.isActive() && shooter.validReading();
    boolean topeAvailable = tope.available();
    boolean nextGateOpen = requested && !reverse && shooterReady && topeAvailable && feedPowerValid;

    // Corta la alimentación antes de cerrar el tope y espera el cierre para recoger o invertir.
    if (gateOpen && !nextGateOpen) {
      stopMotors();
      closeUntil = now + closeSeconds();
    } else if (!gateOpen && nextGateOpen) {
      stopMotors();
      double seconds = ShooterConfig.topeOpenSeconds;
      openUntil = now + (seconds > 0 && seconds <= 3 ? seconds : 0.20);
    }
    gateOpen = nextGateOpen;
    tope.setActive(gateOpen);
    if (gateOpen && now < openUntil) {
      status = "Abriendo tope";
    } else if (gateOpen) {
      intake.feed(feedIntake);
      transfer.feed(feedTransfer);
      intakePower = RobotConstants.INTAKE_FORWARD_SIGN * feedIntake;
      transferPower = RobotConstants.TRANSFER_FORWARD_SIGN * feedTransfer;
      status = "Alimentando";
    } else if (now < closeUntil) {
      stopMotors();
      status = "Cerrando tope";
    } else if (reverse) {
      intake.outtake();
      transfer.outtake();
      intakePower = -RobotConstants.INTAKE_FORWARD_SIGN * RobotConstants.INTAKE_POWER;
      transferPower = -RobotConstants.TRANSFER_FORWARD_SIGN * RobotConstants.INTAKE_POWER;
      status = "Reversa";
    } else if (!requested && collectionEnabled) {
      intake.intake();
      transfer.collect();
      intakePower = RobotConstants.INTAKE_FORWARD_SIGN * RobotConstants.INTAKE_POWER;
      transferPower = RobotConstants.TRANSFER_FORWARD_SIGN * RobotConstants.INTAKE_POWER;
      status = "Recogiendo";
    } else {
      stopMotors();
      if (!requested) status = "En espera";
      else if (!topeAvailable) status = "Tope no disponible";
      else if (!feedPowerValid) status = "Revisar potencias de alimentacion";
      else status = "Shooter sin consigna o lectura valida";
    }
  }

  private void stopMotors() {
    intakePower = 0;
    transferPower = 0;
    try {
      transfer.stop();
    } finally {
      intake.stop();
    }
  }

  private static boolean validPower(double intake, double transfer) {
    return intake >= 0 && intake <= 1 && transfer > 0 && transfer <= 1;
  }

  private static double closeSeconds() {
    double seconds = ShooterConfig.topeCloseSeconds;
    return seconds > 0 && seconds <= 3 ? seconds : 0.40;
  }

  String status() { return status; }
  double intakePower() { return intakePower; }
  double transferPower() { return transferPower; }
  boolean gateOpen() { return gateOpen; }
}
