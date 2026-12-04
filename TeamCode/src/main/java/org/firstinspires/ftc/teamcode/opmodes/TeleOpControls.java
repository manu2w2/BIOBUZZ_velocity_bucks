package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

final class TeleOpControls {
  private static final double FIRE_TRIGGER_THRESHOLD = 0.50;

  private final Gamepad driverGamepad;
  private final GamepadEx driver;
  private final GamepadEx operator;

  private boolean fireTriggerArmed;
  private boolean fireRequested;
  private boolean pollenToggleWasHeld;

  TeleOpControls(Gamepad gamepad1, Gamepad gamepad2) {
    driverGamepad = gamepad1;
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
    return driver.getButton(Button.RIGHT_BUMPER);
  }

  boolean toggleIntakePressed() {
    return driver.getButton(Button.LEFT_BUMPER);
  }

  boolean reverseIntakeHeld() {
    return driver.getButton(Button.B);
  }

  boolean toggleTurretPausePressed() {
    return driver.getButton(Button.A);
  }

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

  void sampleFireTrigger() {
    boolean held = fireTriggerHeld();
    if (!held) fireTriggerArmed = true;
    fireRequested = fireTriggerArmed && held;
  }

  boolean fireRequested() {
    return fireRequested;
  }

  private boolean fireTriggerHeld() {
    return driverGamepad.left_trigger >= FIRE_TRIGGER_THRESHOLD;
  }

  boolean confirmTurretCenterPressed() {
    return operator.getButton(Button.Y);
  }

  boolean toggleTrackingPressed() {
    return operator.getButton(Button.RIGHT_BUMPER);
  }
}
