package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.junit.Test;

public class TeleOpControlsTest {
  @Test public void pollenToggleFiresOncePerNewOperatorYPress() {
    Gamepad driver = new Gamepad();
    Gamepad operator = new Gamepad();
    TeleOpControls controls = new TeleOpControls(driver, operator);

    operator.y = true;
    controls.start();
    assertFalse(controls.togglePollenServoPressed());

    operator.y = false;
    driver.y = true;
    assertFalse(controls.togglePollenServoPressed());

    operator.y = true;
    assertTrue(controls.togglePollenServoPressed());
    assertFalse(controls.togglePollenServoPressed());
    operator.y = false;
    assertFalse(controls.togglePollenServoPressed());
    operator.y = true;
    assertTrue(controls.togglePollenServoPressed());
  }

  @Test public void shooterUsesOnlyTheSecondControllerAndArmsAfterTriggerRelease() {
    Gamepad driver = new Gamepad();
    Gamepad operator = new Gamepad();
    TeleOpControls controls = new TeleOpControls(driver, operator);
    driver.left_trigger = 1;
    driver.right_bumper = true;
    operator.left_trigger = 1;
    controls.start();

    controls.sampleFireTrigger();
    assertFalse(controls.fireRequested());
    assertFalse(controls.toggleShooterPressed());

    operator.left_trigger = 0.49f;
    controls.sampleFireTrigger();
    assertFalse(controls.fireRequested());
    operator.left_trigger = 0.5f;
    controls.sampleFireTrigger();
    assertTrue(controls.fireRequested());
    operator.right_bumper = true;
    assertTrue(controls.toggleShooterPressed());
  }

  @Test public void driverBumpersTrimOncePerPressAndOperatorControlsIntake() {
    Gamepad driver = new Gamepad();
    Gamepad operator = new Gamepad();
    TeleOpControls controls = new TeleOpControls(driver, operator);
    driver.right_bumper = true;
    controls.start();
    assertEquals(0, controls.sampleTurretTrimDelta(), 0);

    driver.right_bumper = false;
    operator.right_bumper = true;
    assertEquals(0, controls.sampleTurretTrimDelta(), 0);
    driver.right_bumper = true;
    assertEquals(2.5, controls.sampleTurretTrimDelta(), 0);
    assertEquals(0, controls.sampleTurretTrimDelta(), 0);
    driver.left_bumper = true;
    assertEquals(-2.5, controls.sampleTurretTrimDelta(), 0);
    assertEquals(0, controls.sampleTurretTrimDelta(), 0);
    driver.b = true;
    assertFalse(controls.toggleIntakePressed());
    assertFalse(controls.reverseIntakeHeld());
    operator.left_bumper = true;
    operator.b = true;
    assertTrue(controls.toggleIntakePressed());
    assertTrue(controls.reverseIntakeHeld());

    driver.left_bumper = driver.right_bumper = false;
    assertEquals(0, controls.sampleTurretTrimDelta(), 0);
    driver.left_bumper = driver.right_bumper = true;
    assertEquals(0, controls.sampleTurretTrimDelta(), 0);
  }
}
