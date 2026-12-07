package org.firstinspires.ftc.teamcode.opmodes.pruebas;

import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.mockConstruction;
import static org.mockito.Mockito.only;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.verifyNoMoreInteractions;
import static org.mockito.Mockito.when;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.control.MovingShotAim.Side;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem.Sample;
import org.junit.Test;
import org.mockito.MockedConstruction;

public class AimDiagnosticsTest {
  @Test public void displaysBothAlliancesAndOnlyReadsTheTurretEncoder() {
    AimDiagnostics opMode = new AimDiagnostics();
    opMode.telemetry = mock(Telemetry.class);
    opMode.hardwareMap = mock(HardwareMap.class);
    opMode.gamepad1 = new Gamepad();
    DcMotor turret = mock(DcMotor.class);
    when(opMode.hardwareMap.tryGet(DcMotor.class, RobotConstants.TURRET_MOTOR)).thenReturn(turret);
    when(turret.getCurrentPosition()).thenReturn(318, 318, 330);
    when(turret.getDirection()).thenReturn(DcMotor.Direction.FORWARD);

    try (MockedConstruction<PinpointSubsystem> sensors = mockConstruction(PinpointSubsystem.class,
        (sensor, context) -> when(sensor.readSample()).thenReturn(new Sample(22, 64, 0, 0, 0, 0)))) {
      opMode.init();
      opMode.init_loop();
      opMode.start();
      opMode.gamepad1.left_trigger = 1;
      opMode.gamepad1.y = true;
      opMode.gamepad1.right_bumper = true;
      opMode.loop();
      opMode.stop();

      PinpointSubsystem sensor = sensors.constructed().get(0);
      verify(sensor, times(2)).readSample();
      verify(sensor).finishInitialization();
      verify(opMode.telemetry).addData("Encoder actual / cero (ticks)", "%d / %d", 330, 318);
      verify(opMode.telemetry, times(2)).addData("Pinpoint", "Pose lista");
      verify(opMode.telemetry, times(2)).addData("Rojo CELL / distancia",
          "%s / %.1f pulg", Side.PUBLICO, Math.hypot(59.26 - 22, 55.48 - 64));
      verify(opMode.telemetry, times(2)).addData("Azul CELL / distancia",
          "%s / %.1f pulg", Side.PUBLICO, Math.hypot(84.76 - 22, 55.48 - 64));
      verify(opMode.telemetry, times(2)).addData(eq("Rojo angulo nominal"), eq("%.1f grados"), anyDouble());
      verify(opMode.telemetry, times(2)).addData(eq("Azul angulo nominal"), eq("%.1f grados"), anyDouble());
      verify(opMode.hardwareMap, only()).tryGet(DcMotor.class, RobotConstants.TURRET_MOTOR);
      verify(turret, times(3)).getCurrentPosition();
      verify(turret).getDirection();
      verifyNoMoreInteractions(turret);
    }
  }
}
