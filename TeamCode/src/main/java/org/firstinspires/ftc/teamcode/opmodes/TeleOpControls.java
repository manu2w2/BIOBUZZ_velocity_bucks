package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

final class TeleOpControls {
  private static final double FIRE_TRIGGER_THRESHOLD = 0.50;
  private static final double TURRET_TRIM_STEP_DEGREES = 2.5;

  private final Gamepad shooterGamepad;
  private final GamepadEx driver;
  private final GamepadEx operator;

  private boolean fireTriggerArmed;
  private boolean fireRequested;
  private boolean pollenToggleWasHeld;
  private boolean leftBumperWasHeld;
  private boolean rightBumperWasHeld;

  TeleOpControls(Gamepad gamepad1, Gamepad gamepad2) {
    shooterGamepad = gamepad2;
    driver = new GamepadEx(gamepad1);
    operator = new GamepadEx(gamepad2);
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
    return operator.getButton(Button.RIGHT_BUMPER);
  }

  boolean toggleIntakePressed() {
    return operator.getButton(Button.LEFT_BUMPER);
  }

  boolean reverseIntakeHeld() {
    return operator.getButton(Button.B);
  }

  /** Si el gatillo ya está presionado en START, espera que el piloto lo suelte para armarlo. */
  void start() {
    fireTriggerArmed = !fireTriggerHeld();
    fireRequested = false;
    pollenToggleWasHeld = operator.getButton(Button.Y);
    leftBumperWasHeld = driver.getButton(Button.LEFT_BUMPER);
    rightBumperWasHeld = driver.getButton(Button.RIGHT_BUMPER);
  }

  double sampleTurretTrimDelta() {
    boolean left = driver.getButton(Button.LEFT_BUMPER);
    boolean right = driver.getButton(Button.RIGHT_BUMPER);
    double increase = right && !rightBumperWasHeld ? TURRET_TRIM_STEP_DEGREES : 0;
    double decrease = left && !leftBumperWasHeld ? TURRET_TRIM_STEP_DEGREES : 0;
    leftBumperWasHeld = left;
    rightBumperWasHeld = right;
    return increase - decrease;
  }

  boolean togglePollenServoPressed() {
    boolean held = operator.getButton(Button.Y);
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
    return shooterGamepad.left_trigger;
  }

  private boolean fireTriggerHeld() {
    return fireTriggerPosition() >= FIRE_TRIGGER_THRESHOLD;
  }
}
