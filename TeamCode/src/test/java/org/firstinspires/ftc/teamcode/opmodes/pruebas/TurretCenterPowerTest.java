package org.firstinspires.ftc.teamcode.opmodes.pruebas;

import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.mockConstruction;
import static org.mockito.Mockito.verify;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.TurretConfig;
import org.junit.Test;
import org.mockito.MockedConstruction;

public class TurretCenterPowerTest {
  @Test public void appliesLiveTestPowerWithoutExceedingTheSharedLimit() {
    double previousTestPower = TurretConfig.centerTestMaxPower;
    double previousMaxPower = TurretConfig.maxPower;
    double previousKp = TurretConfig.positionKp;
    DcMotor hardware = mock(DcMotor.class);
    try (MockedConstruction<MotorEx> motors = mockConstruction(MotorEx.class,
        (motor, context) -> motor.motor = hardware)) {
      TurretConfig.centerTestMaxPower = 0.20;
      TurretConfig.maxPower = 0.70;
      TurretConfig.positionKp = 0.10;
      TurretCenterTest opMode = new TurretCenterTest();
      opMode.hardwareMap = mock(HardwareMap.class);
      opMode.telemetry = mock(Telemetry.class);
      opMode.gamepad1 = new Gamepad();
      opMode.init();
      MotorEx motor = motors.constructed().get(0);

      opMode.gamepad1.y = true;
      opMode.loop();
      opMode.gamepad1.y = false;
      opMode.gamepad1.a = true;
      opMode.gamepad1.dpad_left = true;
      opMode.loop();
      verify(motor).set(0.20);

      TurretConfig.centerTestMaxPower = 0.26;
      opMode.loop();
      verify(motor).set(0.26);

      TurretConfig.maxPower = 0.15;
      opMode.loop();
      verify(motor).set(0.15);

      clearInvocations(motor);
      opMode.gamepad1.a = false;
      opMode.loop();
      verify(motor).set(0);
    } finally {
      TurretConfig.centerTestMaxPower = previousTestPower;
      TurretConfig.maxPower = previousMaxPower;
      TurretConfig.positionKp = previousKp;
    }
  }
}
