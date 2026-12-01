package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;

public class TransferSubsystem extends SubsystemBase {
  private final Motor transferMotor;

  public TransferSubsystem(HardwareMap hardwareMap) {
    transferMotor = new Motor(hardwareMap, RobotConstants.TRANSFER_MOTOR);
    transferMotor.motor.setPower(0);
    transferMotor.setInverted(false);
    transferMotor.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    transferMotor.setRunMode(Motor.RunMode.RawPower);
    transferMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
  }

  public void feed() {
    setPower(RobotConstants.TRANSFER_FORWARD_SIGN * RobotConstants.TRANSFER_FEED_POWER);
  }

  public void collect() {
    setPower(RobotConstants.TRANSFER_FORWARD_SIGN * RobotConstants.INTAKE_POWER);
  }

  public void outtake() {
    setPower(-RobotConstants.TRANSFER_FORWARD_SIGN * RobotConstants.INTAKE_POWER);
  }

  public void stop() {
    transferMotor.set(0);
  }

  private void setPower(double power) {
    if (transferMotor.get() != power) {
      transferMotor.set(power);
    }
  }
}
