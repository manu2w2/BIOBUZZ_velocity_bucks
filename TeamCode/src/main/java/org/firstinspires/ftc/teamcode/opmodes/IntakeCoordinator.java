package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.control.BurstFeed;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TwoPositionServoSubsystem;

/** Aplica las órdenes al tope, intake y transfer con las lecturas más recientes del scheduler. */
final class IntakeCoordinator {
  private final IntakeSubsystem intake;
  private final TransferSubsystem transfer;
  private final TwoPositionServoSubsystem tope;
  private final BurstFeed burst = new BurstFeed();
  private boolean toggleWasPressed;
  private boolean collectionEnabled;
  private boolean gateOpen;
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
    stopMotors();
    tope.setActive(false);
    closeUntil = now + closeSeconds();
  }

  void update(double now, boolean toggle, boolean reverse, boolean requested, boolean aimReady,
      ShooterSubsystem shooter) {
    // Guarda el estado de recolección para retomarlo después de soltar el gatillo.
    if (toggle && !toggleWasPressed && !reverse && !requested) {
      collectionEnabled = !collectionEnabled;
    }
    toggleWasPressed = toggle;
    double feedIntake = ShooterConfig.feedIntakePower;
    double feedTransfer = ShooterConfig.feedTransferPower;
    boolean feedPowerValid = validPower(feedIntake, feedTransfer);
    BurstFeed.State state = burst.update(now, requested, reverse, aimReady && now >= closeUntil,
        shooter.isActive() && shooter.validReading(), shooter.getVelocityTicksPerSecond(),
        shooter.getTargetTicksPerSecond(), tope.available() && feedPowerValid);

    boolean nextGateOpen = burst.gateOpen();
    // Detén ambos motores mientras el servo cambia de posición. El cierre también demora la reversa.
    if (!gateOpen && nextGateOpen) stopMotors();
    if (gateOpen && !nextGateOpen) {
      stopMotors();
      closeUntil = now + closeSeconds();
    }
    gateOpen = nextGateOpen;
    tope.setActive(gateOpen);
    if (now < closeUntil) {
      stopMotors();
      status = "Cerrando tope";
    } else if (reverse) {
      intake.outtake();
      transfer.outtake();
      intakePower = -RobotConstants.INTAKE_FORWARD_SIGN * RobotConstants.INTAKE_POWER;
      transferPower = -RobotConstants.TRANSFER_FORWARD_SIGN * RobotConstants.INTAKE_POWER;
      status = "Reversa";
    } else if (state == BurstFeed.State.FEEDING) {
      intake.feed(feedIntake);
      transfer.feed(feedTransfer);
      intakePower = RobotConstants.INTAKE_FORWARD_SIGN * feedIntake;
      transferPower = RobotConstants.TRANSFER_FORWARD_SIGN * feedTransfer;
      status = "Alimentando";
    } else if (!requested && collectionEnabled) {
      intake.intake();
      transfer.collect();
      intakePower = RobotConstants.INTAKE_FORWARD_SIGN * RobotConstants.INTAKE_POWER;
      transferPower = RobotConstants.TRANSFER_FORWARD_SIGN * RobotConstants.INTAKE_POWER;
      status = "Recogiendo";
    } else {
      stopMotors();
      switch (state) {
        case WAITING:
          if (!tope.available()) status = "Tope no disponible";
          else if (!feedPowerValid) status = "Revisar potencias de alimentacion";
          else if (!aimReady) status = "Esperando permiso de apuntado";
          else status = burst.speedStatus();
          break;
        case OPENING:
          status = "Tope abriendo / " + burst.speedStatus();
          break;
        case RECOVERING:
          status = "Pausa de alimentacion / " + burst.speedStatus();
          break;
        default:
          status = "En espera";
      }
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
