package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.OdometryAimConfig;
import org.firstinspires.ftc.teamcode.control.TurretAimGeometry;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/** Tracks a selected field point; it does not decide whether a CELL is currently scorable. */
public class TurretAimCommand extends CommandBase {
  private final TurretSubsystem turret;
  private final PinpointSubsystem odometry;
  private final BooleanSupplier centerButton;
  private final BooleanSupplier aimButton;
  private final BooleanSupplier pauseButton;
  private final boolean red;
  private boolean centerWasPressed;
  private boolean aimWasPressed;
  private boolean pauseWasPressed;
  private boolean tracking;
  private boolean paused;
  private String status = "Confirmar centro con Y";
  private double poseX = Double.NaN;
  private double poseY = Double.NaN;
  private double poseHeading = Double.NaN;

  public TurretAimCommand(TurretSubsystem turret, PinpointSubsystem odometry,
      BooleanSupplier centerButton, BooleanSupplier aimButton, BooleanSupplier pauseButton, boolean red) {
    this.turret = turret;
    this.odometry = odometry;
    this.centerButton = centerButton;
    this.aimButton = aimButton;
    this.pauseButton = pauseButton;
    this.red = red;
    addRequirements(turret, odometry);
  }

  @Override
  public void initialize() {
    tracking = false;
    paused = false;
    turret.stop();
    centerWasPressed = centerButton.getAsBoolean();
    aimWasPressed = aimButton.getAsBoolean();
    pauseWasPressed = pauseButton.getAsBoolean();
  }

  @Override
  public void execute() {
    boolean center = centerButton.getAsBoolean();
    boolean aim = aimButton.getAsBoolean();
    boolean pause = pauseButton.getAsBoolean();
    boolean centerPressed = center && !centerWasPressed;
    boolean aimPressed = aim && !aimWasPressed;
    if (pause && !pauseWasPressed) {
      paused = !paused;
      turret.stop();
      status = paused ? "Pausa: freno de torreta activo"
          : tracking ? "Reanudando seguimiento" : "Seguimiento apagado";
    }
    centerWasPressed = center;
    aimWasPressed = aim;
    pauseWasPressed = pause;

    try {
      if (paused) {
        poseX = Double.NaN;
        poseY = Double.NaN;
        poseHeading = Double.NaN;
        return;
      }
      Pose2D pose = odometry.readPose();
      poseX = pose == null ? Double.NaN : pose.getX(DistanceUnit.INCH);
      poseY = pose == null ? Double.NaN : pose.getY(DistanceUnit.INCH);
      poseHeading = pose == null ? Double.NaN : pose.getHeading(AngleUnit.DEGREES);
      if (centerPressed && !tracking) {
        status = turret.confirmCenter() ? "Centro confirmado" : "Configuracion de torreta invalida";
      }
      if (aimPressed) {
        if (tracking) {
          stopTracking("Seguimiento apagado");
        } else if (pose != null && turret.isCalibrated()) {
          tracking = true;
        } else {
          status = "Requiere Pinpoint listo y centro confirmado";
        }
      }
      if (tracking) {
        if (pose == null || !turret.isCalibrated()) {
          stopTracking("Pose o calibracion invalida");
        } else {
          boolean right = TurretAimGeometry.rightSide(poseX, poseY, OdometryAimConfig.splitOnX,
              OdometryAimConfig.splitCoordinateInches, OdometryAimConfig.rightOnGreaterSide);
          double tx = red ? (right ? OdometryAimConfig.redRightX : OdometryAimConfig.redLeftX)
              : (right ? OdometryAimConfig.blueRightX : OdometryAimConfig.blueLeftX);
          double ty = red ? (right ? OdometryAimConfig.redRightY : OdometryAimConfig.redLeftY)
              : (right ? OdometryAimConfig.blueRightY : OdometryAimConfig.blueLeftY);
          double target = TurretAimGeometry.targetDegrees(poseX, poseY, poseHeading,
              OdometryAimConfig.turretForwardInches, OdometryAimConfig.turretLeftInches,
              OdometryAimConfig.turretZeroDegrees, tx, ty);
          if (!turret.setTargetDegrees(target)) {
            stopTracking("Objetivo fuera de alcance o invalido");
          } else {
            turret.update();
            status = right ? "Objetivo derecho" : "Objetivo izquierdo";
          }
        }
      }
    } catch (RuntimeException e) {
      stopTracking("Error de lectura de odometria o torreta");
    }
  }

  private void stopTracking(String reason) {
    tracking = false;
    status = reason;
    turret.stop();
  }
  public String getStatus() {
    return status;
  }
  public double getPoseX() {
    return poseX;
  }
  public double getPoseY() {
    return poseY;
  }
  public double getPoseHeading() {
    return poseHeading;
  }
  @Override
  public void end(boolean interrupted) {
    tracking = false;
    turret.stop();
  }
}
