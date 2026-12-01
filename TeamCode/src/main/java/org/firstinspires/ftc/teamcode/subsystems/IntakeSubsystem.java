package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;

public class IntakeSubsystem extends SubsystemBase {
  private final Motor intakeMotor;

  public IntakeSubsystem(HardwareMap hardwareMap) {
    intakeMotor = new Motor(hardwareMap, RobotConstants.INTAKE_MOTOR);
    intakeMotor.motor.setPower(0);
    intakeMotor.setInverted(false);
    intakeMotor.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    intakeMotor.setRunMode(Motor.RunMode.RawPower);
    intakeMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
  }

  public void intake() {
    intakeMotor.set(RobotConstants.INTAKE_FORWARD_SIGN * RobotConstants.INTAKE_POWER);
  }

  public void outtake() {
    intakeMotor.set(-RobotConstants.INTAKE_FORWARD_SIGN * RobotConstants.INTAKE_POWER);
  }

  public void feed() {
    intakeMotor.set(RobotConstants.INTAKE_FORWARD_SIGN * RobotConstants.INTAKE_FEED_POWER);
  }

  public void stop() {
    intakeMotor.set(0);
  }
}
