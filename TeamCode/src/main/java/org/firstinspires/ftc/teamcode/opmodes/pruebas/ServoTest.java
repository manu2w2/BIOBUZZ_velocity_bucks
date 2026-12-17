package org.firstinspires.ftc.teamcode.opmodes.pruebas;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/** Ajusta manualmente el servo para identificar las posiciones de reposo y apertura del tope. */
@TeleOp(name = "Prueba de Servo", group = "Pruebas")
public class ServoTest extends OpMode {
  private static final String SERVO_NAME = "servo1";
  private static final double CENTER = 0.50;
  private static final double STEP = 0.05;

  private Servo servo;
  private double targetPosition = CENTER;

  @Override
  public void init() {
    servo = hardwareMap.get(Servo.class, SERVO_NAME);
    telemetry.addLine("Mando 1: cruceta izquierda/derecha para ajustar, A para centrar.");
  }

  @Override
  public void start() {
    // Descarta las pulsaciones que quedaron registradas durante INIT.
    gamepad1.dpadLeftWasPressed();
    gamepad1.dpadRightWasPressed();
    gamepad1.aWasPressed();
  }

  @Override
  public void loop() {
    boolean left = gamepad1.dpadLeftWasPressed();
    boolean right = gamepad1.dpadRightWasPressed();
    if (gamepad1.aWasPressed()) {
      targetPosition = CENTER;
      servo.setPosition(targetPosition);
    } else if (left != right) {
      double change = right ? STEP : -STEP;
      targetPosition = Range.clip(targetPosition + change, 0.0, 1.0);
      servo.setPosition(targetPosition);
    }
    telemetry.addData("Posición objetivo", "%.2f", targetPosition);
  }
}
