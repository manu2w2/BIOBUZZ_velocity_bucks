package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.control.MovingShotAim.Side;
import org.firstinspires.ftc.teamcode.control.MovingShotAim.Solution;
import org.junit.Test;

public class MovingShotAimTest {
  private static final double EPS = 1e-9;

  @Test public void selectsBothCellsInEachAllianceAndKeepsTheSideInsideTheMargin() {
    MovingShotAim red = new MovingShotAim(true);
    MovingShotAim blue = new MovingShotAim(false);
    assertFalse(red.selectSide(0));
    assertNull(red.side());
    assertNull(red.solve(0, 0, 0, 0, 0, 1));

    assertFalse(red.selectSide(-8));
    blue.selectSide(-8);
    assertEquals(-12.74, red.solve(-50, -8, 0, 0, 0, 1).x, EPS);
    assertEquals(12.76, blue.solve(50, -8, 0, 0, 0, 1).x, EPS);
    assertEquals(-16.52, red.solve(-50, -8, 0, 0, 0, 1).y, EPS);
    assertEquals(-16.52, blue.solve(50, -8, 0, 0, 0, 1).y, EPS);
    assertFalse(red.selectSide(1));
    assertEquals(Side.PUBLICO, red.side());

    assertTrue(red.selectSide(8));
    assertTrue(blue.selectSide(8));
    assertEquals(16.52, red.solve(-50, 8, 0, 0, 0, 1).y, EPS);
    assertEquals(16.52, blue.solve(50, 8, 0, 0, 0, 1).y, EPS);
    assertFalse(red.selectSide(-1));
    assertEquals(Side.PUNTUACION, red.side());
    assertTrue(red.selectSide(-8));
  }

  @Test public void lateralMotionMirrorsTheCorrectionAndRadialMotionLeavesTheAngle() {
    MovingShotAim aim = new MovingShotAim(true);
    aim.selectSide(-16.52);
    Solution still = aim.solve(-50, -16.52, 0, 0, 0, .5);
    Solution left = aim.solve(-50, -16.52, 0, 0, 10, .5);
    Solution right = aim.solve(-50, -16.52, 0, 0, -10, .5);
    Solution radial = aim.solve(-50, -16.52, 0, 10, 0, .5);
    assertEquals(0, still.angle, EPS);
    assertEquals(-21.52, left.y, EPS);
    assertEquals(-11.52, right.y, EPS);
    assertTrue(left.angle < 0);
    assertEquals(-left.angle, right.angle, EPS);
    assertEquals(still.angle, radial.angle, EPS);
    assertEquals(-17.74, radial.x, EPS);
  }

  @Test public void usesTheChassisHeadingAndWrapsAcross180Degrees() {
    MovingShotAim aim = new MovingShotAim(true);
    aim.selectSide(-16.52);
    assertEquals(-90, aim.solve(-50, -16.52, 90, 0, 0, 0).angle, EPS);
    assertEquals(1, aim.solve(20, -16.52, 179, 0, 0, 0).angle, EPS);
    assertEquals(-1, aim.solve(20, -16.52, -179, 0, 0, 0).angle, EPS);
    assertNull(aim.solve(-12.74, -16.52, 0, 0, 0, 0));
  }
}
