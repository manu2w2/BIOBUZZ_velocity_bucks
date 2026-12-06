package org.firstinspires.ftc.teamcode.opmodes.pruebas;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/** Verifica el centro y el sentido del encoder con desplazamientos cortos a potencia limitada. */
@TeleOp(name = "Prueba de centro de torreta", group = "Pruebas")
public final class TurretCenterTest extends OpMode {
  private static final double TEST_DEGREES = 8;
  private static final double GUARD_DEGREES = 12;
  private static final double TEST_POWER = 0.08;
  private TurretSubsystem turret;
  private boolean previousCenter;
  private boolean outsideGuard;

  @Override
  public void init() {
    turret = new TurretSubsystem(hardwareMap);
    telemetry.addLine("Colocar manualmente en el centro antes de confirmar con Y");
  }

  @Override
  public void loop() {
    if (gamepad1.y && !previousCenter && !gamepad1.a && turret.confirmCenter()) {
      outsideGuard = false;
    }
    previousCenter = gamepad1.y;
    boolean calibrated = turret.sampleAngle();
    // Si abandona la ventana de prueba, el piloto debe volver a centrar y confirmar con Y.
    if (calibrated && Math.abs(turret.getCurrentDegrees()) > GUARD_DEGREES) outsideGuard = true;
    boolean oneDirection = gamepad1.dpad_left != gamepad1.dpad_right;
    if (calibrated && !outsideGuard && gamepad1.a && oneDirection
        && turret.setTargetDegrees(gamepad1.dpad_left ? TEST_DEGREES : -TEST_DEGREES)) {
      turret.update(TEST_POWER);
    } else {
      turret.stop();
    }
    telemetry.addLine("Y: confirmar centro. Mantener A + izquierda/derecha para mover 8 grados.");
    telemetry.addData("Centro", calibrated);
    telemetry.addData("Guardia", outsideGuard ? "Detenida; revisar sentido y volver al centro" : "Activa");
    telemetry.addData("Angulo / potencia", "%.1f grados / %.2f",
        turret.getCurrentDegrees(), turret.getOutput());
    telemetry.update();
  }

  @Override
  public void stop() {
    if (turret != null) turret.stop();
  }
}
