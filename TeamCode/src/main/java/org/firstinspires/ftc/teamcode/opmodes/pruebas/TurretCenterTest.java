package org.firstinspires.ftc.teamcode.opmodes.pruebas;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/** Verifica el centro y el sentido del encoder con desplazamientos cortos a potencia limitada. */
@TeleOp(name = "Prueba de centro de torreta", group = "Pruebas")
public final class TurretCenterTest extends OpMode {
  private static final double TEST_DEGREES = 8;
  private static final double GUARD_DEGREES = 12;
  private TurretSubsystem turret;
  private boolean previousCenter;
  private boolean outsideGuard;

  @Override
  public void init() {
    turret = new TurretSubsystem(hardwareMap);
    telemetry.setMsTransmissionInterval(100);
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
    boolean moving = gamepad1.a && (gamepad1.dpad_left != gamepad1.dpad_right);
    double target = gamepad1.dpad_left ? TEST_DEGREES : -TEST_DEGREES;
    double testPower = TurretConfig.centerTestMaxPower;
    boolean validTestPower = Double.isFinite(testPower) && testPower > 0 && testPower <= 1;
    boolean validControl = turret.isControlConfigured();
    boolean targetAccepted = false;
    if (calibrated && !outsideGuard && moving && validTestPower && validControl) {
      targetAccepted = turret.setTargetDegrees(target);
      if (targetAccepted) turret.update(testPower);
    } else {
      turret.stop();
    }
    telemetry.addLine("Y guarda el centro. Mantener A + flecha solicita 8 grados.");
    telemetry.addLine("Izquierda fisica = angulo positivo. Si gira al reves, cambia inverted en Panels.");
    telemetry.addData("TurretConfig.inverted", TurretConfig.inverted ? "SI" : "NO");
    if (!calibrated) telemetry.addData("Estado", "Centrar a mano y pulsar Y");
    else if (outsideGuard) telemetry.addData("Estado", "Fuera de +/-12 grados. Volver al centro y pulsar Y");
    else if (!validTestPower) telemetry.addData("Estado", "centerTestMaxPower debe ser mayor que 0 y hasta 1");
    else if (!validControl) telemetry.addData("Estado", "Revisar Kp, maxPower y tolerancia");
    else if (moving && !targetAccepted) telemetry.addData("Estado", "Objetivo fuera del recorrido configurado");
    else telemetry.addData("Estado", moving ? "Comando activo" : "Lista para prueba");
    telemetry.addData("Limites centerTestMaxPower / maxPower", "%.2f / %.2f",
        testPower, TurretConfig.maxPower);
    telemetry.addData("Encoder / potencia enviada", "%+.1f grados / %+.2f",
        turret.getCurrentDegrees(), turret.getOutput());
    if (moving) telemetry.addData("Angulo solicitado", "%+.1f grados", target);
    telemetry.update();
  }

  @Override
  public void stop() {
    if (turret != null) turret.stop();
  }
}
