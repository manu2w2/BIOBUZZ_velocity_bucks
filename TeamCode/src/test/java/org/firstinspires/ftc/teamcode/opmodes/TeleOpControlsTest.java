package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.junit.Test;

public class TeleOpControlsTest {
  @Test public void pollenToggleFiresOncePerNewDriverYPress() {
    Gamepad driver = new Gamepad();
    Gamepad operator = new Gamepad();
    TeleOpControls controls = new TeleOpControls(driver, operator);

    driver.y = true;
    controls.start();
    assertFalse(controls.togglePollenServoPressed());

    driver.y = false;
    operator.y = true;
    assertFalse(controls.togglePollenServoPressed());
    assertTrue(controls.confirmTurretCenterPressed());

    driver.y = true;
    assertTrue(controls.togglePollenServoPressed());
    assertFalse(controls.togglePollenServoPressed());
    driver.y = false;
    assertFalse(controls.togglePollenServoPressed());
    driver.y = true;
    assertTrue(controls.togglePollenServoPressed());
  }
}
