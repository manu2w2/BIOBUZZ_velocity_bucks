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
    assertFalse(red.selectSide(72));
    assertNull(red.side());
    assertTrue(Double.isNaN(red.distanceToCellInches(22, 72)));
    assertNull(red.solve(0, 0, 0, 0, 0, 1));

    assertFalse(red.selectSide(64));
    blue.selectSide(64);
    assertEquals(59.26, red.solve(22, 64, 0, 0, 0, 1).x, EPS);
    assertEquals(84.76, blue.solve(122, 64, 0, 0, 0, 1).x, EPS);
    assertEquals(55.48, red.solve(22, 64, 0, 0, 0, 1).y, EPS);
    assertEquals(55.48, blue.solve(122, 64, 0, 0, 0, 1).y, EPS);
    assertEquals(5, red.distanceToCellInches(56.26, 59.48), EPS);
    assertFalse(red.selectSide(73));
    assertEquals(Side.PUBLICO, red.side());

    assertTrue(red.selectSide(80));
    assertTrue(blue.selectSide(80));
    assertEquals(88.52, red.solve(22, 80, 0, 0, 0, 1).y, EPS);
    assertEquals(88.52, blue.solve(122, 80, 0, 0, 0, 1).y, EPS);
    assertEquals(5, blue.distanceToCellInches(81.76, 84.52), EPS);
    assertFalse(red.selectSide(71));
    assertEquals(Side.PUNTUACION, red.side());
    assertTrue(red.selectSide(64));
  }

  @Test public void lateralMotionMirrorsTheCorrectionAndRadialMotionLeavesTheAngle() {
    MovingShotAim aim = new MovingShotAim(true);
    aim.selectSide(55.48);
    Solution still = aim.solve(22, 55.48, 0, 0, 0, .5);
    Solution left = aim.solve(22, 55.48, 0, 0, 10, .5);
    Solution right = aim.solve(22, 55.48, 0, 0, -10, .5);
    Solution radial = aim.solve(22, 55.48, 0, 10, 0, .5);
    assertEquals(0, still.angle, EPS);
    assertEquals(50.48, left.y, EPS);
    assertEquals(60.48, right.y, EPS);
    assertTrue(left.angle < 0);
    assertEquals(-left.angle, right.angle, EPS);
    assertEquals(still.angle, radial.angle, EPS);
    assertEquals(54.26, radial.x, EPS);
    assertEquals(still.x - 22, aim.distanceToCellInches(22, 55.48), EPS);
  }

  @Test public void usesTheChassisHeadingAndWrapsAcross180Degrees() {
    MovingShotAim aim = new MovingShotAim(true);
    aim.selectSide(55.48);
    assertEquals(-90, aim.solve(22, 55.48, 90, 0, 0, 0).angle, EPS);
    assertEquals(1, aim.solve(92, 55.48, 179, 0, 0, 0).angle, EPS);
    assertEquals(-1, aim.solve(92, 55.48, -179, 0, 0, 0).angle, EPS);
    assertNull(aim.solve(59.26, 55.48, 0, 0, 0, 0));
  }
}
