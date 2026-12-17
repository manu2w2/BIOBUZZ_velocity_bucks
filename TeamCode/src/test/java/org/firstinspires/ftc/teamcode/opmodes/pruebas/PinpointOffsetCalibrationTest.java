package org.firstinspires.ftc.teamcode.opmodes.pruebas;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.mockito.ArgumentMatchers.contains;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.mockConstruction;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.opmodes.pruebas.PinpointOffsetTest.Estimate;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem.Sample;
import org.junit.Test;
import org.mockito.MockedConstruction;

public class PinpointOffsetCalibrationTest {
  @Test public void capturesAHalfTurnAndDisplaysTheSignedOffsetsInMillimeters() {
    PinpointOffsetTest opMode = new PinpointOffsetTest();
    opMode.telemetry = mock(Telemetry.class);
    opMode.hardwareMap = mock(HardwareMap.class);
    opMode.gamepad1 = mock(Gamepad.class);
    when(opMode.gamepad1.aWasPressed()).thenReturn(false, true, false);
    when(opMode.gamepad1.bWasPressed()).thenReturn(false, false, true);
    Sample start = pose(7, 135, 0);
    Sample end = pose(7 + 80 / 25.4, 135 + 240 / 25.4, -180);

    try (MockedConstruction<PinpointSubsystem> sensors = mockConstruction(PinpointSubsystem.class,
        (sensor, context) -> when(sensor.readSample()).thenReturn(start, start, end))) {
      opMode.init();
      opMode.init_loop();
      opMode.start();
      opMode.loop();
      opMode.loop();

      verify(sensors.constructed().get(0)).finishInitialization();
      verify(opMode.telemetry).addLine(contains("X -120.00 / Y -40.00"));
    }
  }

  @Test public void correctsExistingOffsetsForAClockwiseTurnAcrossTheHeadingWrap() {
    double forwardError = 10 / 25.4;
    double leftError = -20 / 25.4;
    double startRadians = Math.toRadians(-135);
    double endRadians = Math.toRadians(65);
    Sample start = pose(
        50 + forwardError * Math.cos(startRadians) - leftError * Math.sin(startRadians),
        60 + forwardError * Math.sin(startRadians) + leftError * Math.cos(startRadians), -135);
    Sample end = pose(
        50 + forwardError * Math.cos(endRadians) - leftError * Math.sin(endRadians),
        60 + forwardError * Math.sin(endRadians) + leftError * Math.cos(endRadians), 65);

    Estimate result = PinpointOffsetTest.estimate(start, end, -100, -50);
    assertEquals(-160, result.turnDegrees, 1e-9);
    assertEquals(-120, result.xMm, 1e-9);
    assertEquals(-40, result.yMm, 1e-9);
  }

  @Test public void preservesTheCurrentOffsetsWhenThePoseDoesNotDrift() {
    Estimate result = PinpointOffsetTest.estimate(pose(7, 135, 0), pose(7, 135, 170), -120, -40);
    assertEquals(-120, result.xMm, 1e-9);
    assertEquals(-40, result.yMm, 1e-9);
    assertEquals(0, result.driftInches, 1e-9);
  }

  @Test public void rejectsTurnsTooFarFromAHalfTurn() {
    assertNull(PinpointOffsetTest.estimate(pose(7, 135, 0), pose(9, 138, 90), -120, -40));
  }

  private static Sample pose(double x, double y, double heading) {
    return new Sample(x, y, heading, 0, 0, 0);
  }
}
