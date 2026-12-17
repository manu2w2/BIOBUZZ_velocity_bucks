package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.constants.PanelsConfig.OdometryAimConfig;
import org.firstinspires.ftc.teamcode.control.MovingShotAim.Side;
import org.firstinspires.ftc.teamcode.control.MovingShotAim.Solution;
import org.junit.Test;

public class MovingShotAimTest {
  private static final double EPS = 1e-9;
  private static final double PIVOT_FORWARD_IN = 21.6 / 25.4;

  @Test public void selectsBothCellsInEachAllianceAndKeepsTheSideInsideTheMargin() {
    double originalMargin = OdometryAimConfig.sideMarginIn;
    MovingShotAim red;
    MovingShotAim blue;
    try {
      OdometryAimConfig.sideMarginIn = 3;
      red = new MovingShotAim(true);
      blue = new MovingShotAim(false);
    } finally {
      OdometryAimConfig.sideMarginIn = originalMargin;
    }
    assertFalse(red.selectSide(67.75));
    assertNull(red.side());
    assertTrue(Double.isNaN(red.distanceToCellInches(20.75, 70.75, 0)));
    assertNull(red.solve(0, 0, 0, 0, 0, 0, 1));

    assertFalse(red.selectSide(62.75));
    blue.selectSide(62.75);
    assertEquals(58.01, red.solve(20.75, 62.75, 0, 0, 0, 0, 1).x, EPS);
    assertEquals(83.51, blue.solve(120.75, 62.75, 0, 0, 0, 0, 1).x, EPS);
    assertEquals(54.23, red.solve(20.75, 62.75, 0, 0, 0, 0, 1).y, EPS);
    assertEquals(54.23, blue.solve(120.75, 62.75, 0, 0, 0, 0, 1).y, EPS);
    assertEquals(5, red.distanceToCellInches(55.01 - PIVOT_FORWARD_IN, 58.23, 0), EPS);
    assertFalse(red.selectSide(73.75));
    assertEquals(Side.PUBLICO, red.side());

    assertTrue(red.selectSide(73.76));
    assertTrue(blue.selectSide(78.75));
    assertEquals(87.27, red.solve(20.75, 78.75, 0, 0, 0, 0, 1).y, EPS);
    assertEquals(87.27, blue.solve(120.75, 78.75, 0, 0, 0, 0, 1).y, EPS);
    assertEquals(5, blue.distanceToCellInches(
        OdometryAimConfig.blueScoringX - 3 - PIVOT_FORWARD_IN,
        OdometryAimConfig.blueScoringY - 4, 0), EPS);
    assertFalse(red.selectSide(67.75));
    assertEquals(Side.PUNTUACION, red.side());
    assertTrue(red.selectSide(67.74));
  }

  @Test public void lateralMotionMirrorsTheCorrectionAndRadialMotionLeavesTheAngle() {
    MovingShotAim aim = new MovingShotAim(true);
    aim.selectSide(54.23);
    Solution still = aim.solve(20.75, 54.23, 0, 0, 0, 0, .5);
    Solution left = aim.solve(20.75, 54.23, 0, 0, 0, 10, .5);
    Solution right = aim.solve(20.75, 54.23, 0, 0, 0, -10, .5);
    Solution radial = aim.solve(20.75, 54.23, 0, 0, 10, 0, .5);
    assertEquals(0, still.angle, EPS);
    assertEquals(49.23, left.y, EPS);
    assertEquals(59.23, right.y, EPS);
    assertTrue(left.angle < 0);
    assertEquals(-left.angle, right.angle, EPS);
    assertEquals(still.angle, radial.angle, EPS);
    assertEquals(53.01, radial.x, EPS);
    assertEquals(still.x - 20.75 - PIVOT_FORWARD_IN,
        aim.distanceToCellInches(20.75, 54.23, 0), EPS);
  }

  @Test public void usesTheChassisHeadingAndWrapsAcross180Degrees() {
    MovingShotAim aim = new MovingShotAim(true);
    aim.selectSide(54.23);
    double lateral = PIVOT_FORWARD_IN * Math.sin(Math.toRadians(179));
    assertEquals(1, aim.solve(90.75, 54.23 - lateral, 179, 0, 0, 0, 0).angle, EPS);
    assertEquals(-1, aim.solve(90.75, 54.23 + lateral, -179, 0, 0, 0, 0).angle, EPS);
    assertNull(aim.solve(58.01 - PIVOT_FORWARD_IN, 54.23, 0, 0, 0, 0, 0));
  }

  @Test public void rotatesThePivotWithTheChassisHeadingAndAppliesShooterZeroOnlyToTheAngle() {
    MovingShotAim aim = new MovingShotAim(true);
    aim.selectSide(54.23);
    double x = 48.01;
    double y = 54.23 - PIVOT_FORWARD_IN;
    assertEquals(-102, aim.solve(x, y, 90, 12, 0, 0, 0).angle, EPS);
    assertEquals(10, aim.distanceToCellInches(x, y, 90), EPS);
  }

  @Test public void appliesTheFieldOffsetsToTheCenterAndDistanceAtInitialization() {
    double originalX = OdometryAimConfig.cellOffsetXInches;
    double originalY = OdometryAimConfig.cellOffsetYInches;
    try {
      OdometryAimConfig.cellOffsetXInches = 2;
      OdometryAimConfig.cellOffsetYInches = -1;
      MovingShotAim aim = new MovingShotAim(false);
      OdometryAimConfig.cellOffsetXInches = 0;
      OdometryAimConfig.cellOffsetYInches = 0;

      aim.selectSide(78.75);
      assertEquals(85.51, aim.cellX(), EPS);
      assertEquals(86.27, aim.cellY(), EPS);
      Solution nominal = aim.solve(82.51, 82.27, 0, 0, 0, 0, 0);
      assertEquals(aim.cellX(), nominal.x, EPS);
      assertEquals(aim.cellY(), nominal.y, EPS);
      assertEquals(5, aim.distanceToCellInches(82.51 - PIVOT_FORWARD_IN, 82.27, 0), EPS);

      aim.selectSide(58.75);
      assertEquals(85.51, aim.cellX(), EPS);
      assertEquals(53.23, aim.cellY(), EPS);
    } finally {
      OdometryAimConfig.cellOffsetXInches = originalX;
      OdometryAimConfig.cellOffsetYInches = originalY;
    }
  }
}
