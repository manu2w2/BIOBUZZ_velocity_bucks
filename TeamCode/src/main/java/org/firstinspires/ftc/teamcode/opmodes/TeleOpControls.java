package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

final class TeleOpControls {
  private static final double FIRE_TRIGGER_THRESHOLD = 0.50;

  private final Gamepad driverGamepad;
  private final GamepadEx driver;

  private boolean fireTriggerArmed;
  private boolean fireRequested;
  private boolean pollenToggleWasHeld;

  TeleOpControls(Gamepad gamepad1) {
    driverGamepad = gamepad1;
    driver = new GamepadEx(gamepad1);
  }

  double strafe() {
    return driver.getLeftX();
  }

  double forward() {
    return driver.getLeftY();
  }

  double turn() {
    return driver.getRightX();
  }

  boolean toggleShooterPressed() {
    return driver.getButton(Button.RIGHT_BUMPER);
  }

  boolean toggleIntakePressed() {
    return driver.getButton(Button.LEFT_BUMPER);
  }

  boolean reverseIntakeHeld() {
    return driver.getButton(Button.B);
  }

  /** Si el gatillo ya está presionado en START, espera que el piloto lo suelte para armarlo. */
  void start() {
    fireTriggerArmed = !fireTriggerHeld();
    fireRequested = false;
    pollenToggleWasHeld = driver.getButton(Button.Y);
  }

  boolean togglePollenServoPressed() {
    boolean held = driver.getButton(Button.Y);
    boolean pressed = held && !pollenToggleWasHeld;
    pollenToggleWasHeld = held;
    return pressed;
  }

  /** Conserva la solicitud mientras el piloto sostiene el gatillo por encima del umbral. */
  void sampleFireTrigger() {
    boolean held = fireTriggerHeld();
    if (!held) fireTriggerArmed = true;
    fireRequested = fireTriggerArmed && held;
  }

  boolean fireRequested() {
    return fireRequested;
  }

  String fireStatus() {
    if (!fireTriggerArmed) return "Suelta LT para habilitar";
    return fireRequested ? "Solicitud activa" : "Manten LT al 50% o mas";
  }

  double fireTriggerPosition() {
    return driverGamepad.left_trigger;
  }

  private boolean fireTriggerHeld() {
    return driverGamepad.left_trigger >= FIRE_TRIGGER_THRESHOLD;
  }
}
