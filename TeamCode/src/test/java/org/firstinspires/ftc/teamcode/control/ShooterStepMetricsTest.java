package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.*;
import org.junit.Test;

public class ShooterStepMetricsTest {
  @Test public void measuresRiseFromRestAndFromTheMeasuredSpeed() {
    ShooterStepMetrics fromRest = new ShooterStepMetrics(1, 2500, 3, 0, false);
    fromRest.sample(1.25, 2249, false);
    assertTrue(Double.isNaN(fromRest.rise));
    fromRest.sample(1.5, 2250, false);
    assertEquals(0.5, fromRest.rise, 1e-9);

    ShooterStepMetrics next = new ShooterStepMetrics(5, 2500, 3, 2000, true);
    next.sample(5.125, 2250, false);
    next.sample(5.25, 2449, true);
    assertTrue(next.summary().contains("t90 sin medir"));
    next.sample(5.5, 2450, false);
    next.sample(6, 2500, false);
    assertEquals(0.5, next.rise, 1e-9);
    assertEquals(0.375, next.saturated, 1e-9);
  }

  @Test public void handlesAZeroOrDescendingChange() {
    ShooterStepMetrics unchanged = new ShooterStepMetrics(0, 2500, 3, 2500, false);
    unchanged.sample(1, 2520, false);
    assertTrue(unchanged.summary().contains("t90 sin medir"));

    ShooterStepMetrics falling = new ShooterStepMetrics(0, 2000, 3, 2500, false);
    falling.sample(0.25, 2070, false);
    assertTrue(Double.isNaN(falling.rise));
    falling.sample(0.5, 2050, false);
    assertEquals(0.5, falling.rise, 1e-9);
  }
}
