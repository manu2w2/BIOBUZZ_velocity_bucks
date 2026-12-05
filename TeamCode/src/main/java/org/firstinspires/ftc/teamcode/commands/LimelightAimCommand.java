package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.constants.CellVisionConfig;
import org.firstinspires.ftc.teamcode.subsystems.LimelightCellVision;
import org.firstinspires.ftc.teamcode.subsystems.LimelightCellVision.Observation;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

public final class LimelightAimCommand extends CommandBase {
  private final TurretSubsystem turret;
  private final LimelightCellVision vision;
  private final BooleanSupplier centerButton;
  private final BooleanSupplier pauseButton;
  private boolean centerWasHeld;
  private boolean pauseWasHeld;
  private boolean paused;
  private double lastAppliedFrame = Double.NaN;
  private String status = "Confirmar centro con Y del mando 2";
  private Observation target;

  public LimelightAimCommand(TurretSubsystem turret, LimelightCellVision vision,
      BooleanSupplier centerButton, BooleanSupplier pauseButton) {
    this.turret = turret;
    this.vision = vision;
    this.centerButton = centerButton;
    this.pauseButton = pauseButton;
    addRequirements(turret);
  }

  @Override
  public void initialize() {
    centerWasHeld = centerButton.getAsBoolean();
    pauseWasHeld = pauseButton.getAsBoolean();
    paused = false;
    brake("Confirmar centro con Y del mando 2");
  }

  @Override
  public void execute() {
    boolean center = centerButton.getAsBoolean();
    boolean pause = pauseButton.getAsBoolean();
    boolean centerPressed = center && !centerWasHeld;
    if (pause && !pauseWasHeld) paused = !paused;
    centerWasHeld = center;
    pauseWasHeld = pause;

    try {
      if (paused) {
        brake("Pausa: freno de torreta activo");
        return;
      }
      if (!turret.isCalibrated() && !(centerPressed && turret.confirmCenter())) {
        brake("Confirmar centro con Y del mando 2");
        return;
      }
      Observation observation = vision.read(System.nanoTime());
      if (observation == null) {
        brake("Esperando CELL valida de la alianza");
        return;
      }
      if (observation.frame != lastAppliedFrame) {
        double error = observation.txDegrees - CellVisionConfig.txOffsetDegrees;
        if (!turret.setRelativeTargetDegrees(CellVisionConfig.invertTx ? -error : error)) {
          brake("Objetivo fuera de alcance o invalido");
          return;
        }
        lastAppliedFrame = observation.frame;
      }
      turret.update();
      target = observation;
      status = "Siguiendo CELL con Limelight";
    } catch (RuntimeException failure) {
      brake("Error de lectura Limelight o torreta");
    }
  }

  private void brake(String reason) {
    lastAppliedFrame = Double.NaN;
    target = null;
    status = reason;
    turret.stop();
  }

  public String getStatus() {
    return status;
  }

  public Observation getTarget() {
    return target;
  }

  @Override
  public void end(boolean interrupted) {
    brake("Seguimiento detenido");
  }
}
