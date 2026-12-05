package org.firstinspires.ftc.teamcode.opmodes.pruebas;

import static org.junit.Assert.*;
import static org.mockito.Mockito.*;

import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.control.ShooterVelocityController;
import org.firstinspires.ftc.teamcode.opmodes.ShooterPanels;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;
import org.mockito.ArgumentCaptor;
import org.mockito.MockedConstruction;

public class ShooterTuningTest {
  private static final double CHARACTERIZATION_TICKS_PER_SECOND_PER_VOLT = 100;
  private final double originalS = ShooterConfig.kSVolts;
  private final double originalV = ShooterConfig.kVVoltsPerTickPerSecond;
  private final int originalMode = ShooterConfig.testMode;
  private final double originalBand = ShooterConfig.settlingBandPercent;
  private MockedConstruction<ShooterSubsystem> hardware;
  private MockedConstruction<ShooterPanels> panels;
  private final TelemetryManager panel = mock(TelemetryManager.class);
  private ShooterSubsystem shooter;
  private ShooterTuning tuner;

  @Before public void setUp() {
    hardware = mockConstruction(ShooterSubsystem.class);
    panels = mockConstruction(ShooterPanels.class, (mock, context) ->
        when(mock.begin(anyDouble(), any())).thenReturn(panel));
    tuner = new ShooterTuning();
    tuner.gamepad1 = new Gamepad();
    tuner.telemetry = mock(Telemetry.class);
    tuner.init();
    tuner.start();
    shooter = hardware.constructed().get(0);
    when(shooter.validReading()).thenReturn(true);
    when(shooter.batteryVolts()).thenReturn(12.0);
    when(shooter.controller()).thenReturn(new ShooterVelocityController());
  }

  @After public void tearDown() {
    ShooterConfig.testMode = originalMode;
    ShooterConfig.settlingBandPercent = originalBand;
    ShooterConfig.kSVolts = originalS;
    ShooterConfig.kVVoltsPerTickPerSecond = originalV;
    panels.close();
    hardware.close();
  }

  private void loop(double now, boolean x, boolean a) {
    tuner.gamepad1.x = x;
    tuner.gamepad1.a = a;
    tuner.loop(now);
  }

  private void finishCharacterization() {
    ShooterConfig.testMode = 1;
    loop(0, true, false);
    when(shooter.getEncoderPosition()).thenReturn(1, 2);
    when(shooter.getVelocityTicksPerSecond()).thenReturn(14.0);
    when(shooter.appliedVolts()).thenReturn(0.2);
    loop(0.25, true, false);
    loop(0.5, true, false);
    for (int level = 1; level <= 5; level++) {
      double volts = 0.2 + (ShooterConfig.maxTestVolts - 0.2) * level / 5;
      when(shooter.appliedVolts()).thenReturn(volts);
      when(shooter.getVelocityTicksPerSecond()).thenReturn((volts - 0.1) * CHARACTERIZATION_TICKS_PER_SECOND_PER_VOLT);
      loop(level, true, false);
      loop(level + 0.5, true, false);
    }
    verify(panel).addData(eq("Estado"), contains("pulsa A"));
  }

  @Test public void discardsProposalWhenSwitchingModesEvenIfAIsPressed() {
    finishCharacterization();
    when(shooter.getVelocityTicksPerSecond()).thenReturn(0.0);
    ShooterConfig.testMode = 2;
    loop(6, false, true);
    ShooterConfig.testMode = 1;
    loop(7, false, false);
    loop(8, false, true);
    assertEquals(originalV, ShooterConfig.kVVoltsPerTickPerSecond, 0);
    verify(panel, never()).addData("Estado", "kS y kV aplicados");
  }

  @Test public void appliesOnceAtRestWithValidReadingAndXReleased() {
    finishCharacterization();
    loop(6, true, true);
    loop(7, false, false);
    when(shooter.getVelocityTicksPerSecond()).thenReturn(7.0 / 3);
    loop(8, false, true);
    assertEquals(originalV, ShooterConfig.kVVoltsPerTickPerSecond, 0);
    when(shooter.getVelocityTicksPerSecond()).thenReturn(0.0);
    when(shooter.validReading()).thenReturn(false);
    loop(9, false, false);
    loop(10, false, true);
    assertEquals(originalV, ShooterConfig.kVVoltsPerTickPerSecond, 0);
    when(shooter.validReading()).thenReturn(true);
    loop(11, false, false);
    loop(12, false, true);
    assertEquals(1.0 / CHARACTERIZATION_TICKS_PER_SECOND_PER_VOLT, ShooterConfig.kVVoltsPerTickPerSecond, 1e-9);
    verify(panel).addData("Estado", "kS y kV aplicados");
    ShooterConfig.kVVoltsPerTickPerSecond = originalV;
    loop(13, false, false);
    loop(14, false, true);
    assertEquals(originalV, ShooterConfig.kVVoltsPerTickPerSecond, 0);
  }

  @Test public void restartingCharacterizationDiscardsItsOlderResult() {
    finishCharacterization();
    when(shooter.getVelocityTicksPerSecond()).thenReturn(0.0);
    loop(6, false, false);
    loop(7, true, false);
    loop(8, false, false);
    loop(9, false, true);
    assertEquals(originalV, ShooterConfig.kVVoltsPerTickPerSecond, 0);
    verify(panel, never()).addData("Estado", "kS y kV aplicados");
  }

  @Test public void cancelStopsOutputAndPreservesTheCompletedComparison() {
    ShooterConfig.testMode = 2;
    loop(0, true, false);
    loop(4, true, false);
    loop(8, true, false);
    when(shooter.batteryVolts()).thenReturn(11.5);
    loop(12, true, false);
    ArgumentCaptor<String> result = ArgumentCaptor.forClass(String.class);
    verify(panel, atLeastOnce()).addData(eq("Ensayo"), result.capture());
    String completed = result.getValue();
    assertTrue(completed.contains("Hub inicial 12.00 V"));
    assertTrue(completed.contains("Hub final 11.50 V"));
    loop(13, false, false);
    loop(14, true, false);
    clearInvocations(shooter);
    loop(15, false, false);
    verify(shooter).stop();
    verify(shooter).testVolts(0);
    verify(shooter, never()).update();
    clearInvocations(panel);
    loop(16, true, false);
    verify(panel).addData("Anterior comparable", completed);
    loop(17, false, false);
    ShooterConfig.settlingBandPercent = originalBand + 1;
    clearInvocations(panel);
    loop(18, true, false);
    verify(panel).addData("Anterior comparable", "");
  }
}
