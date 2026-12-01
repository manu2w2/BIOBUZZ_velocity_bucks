package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import java.util.List;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.control.ShooterVelocityController;

public class ShooterSubsystem extends SubsystemBase {
  private final MotorEx motor;
  private final ShooterVelocityController controller = new ShooterVelocityController();
  private final List<VoltageSensor> voltageSensors;
  private double batteryVolts, ticksPerSecond;
  private boolean valid;
  private String fault = "";
  private double targetRpm;
  private double measuredRpm;
  private double outputPower;
  private long lastUpdateNanos;

  public ShooterSubsystem(HardwareMap hardwareMap) {
    voltageSensors = hardwareMap.getAll(VoltageSensor.class);
    motor = new MotorEx(hardwareMap, RobotConstants.SHOOTER_MOTOR);
    motor.motor.setPower(0);
    motor.setInverted(true);
    motor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
    // The software controller owns the output; encoder readings remain available.
    motor.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    motor.setRunMode(Motor.RunMode.RawPower);
  }

  public void setTargetRpm(double rpm) {
    if (!Double.isFinite(rpm) || rpm < 0 || rpm > RobotConstants.SHOOTER_FREE_SPEED_RPM) {
      throw new IllegalArgumentException("Invalid shooter target RPM");
    }
    if (rpm == 0) {
      stop();
      return;
    }
    targetRpm = rpm;
    controller.reset();
    lastUpdateNanos = 0;
  }

  /** Called while the shooter command owns the subsystem. */
  public void update() {
    if (!sample()) {
      disableOutput();
      return;
    }
    if (targetRpm <= 0) return;
    long now = System.nanoTime();
    double dt = (now - lastUpdateNanos) * 1e-9;
    lastUpdateNanos = now;
    applyVolts(controller.calculateVolts(ShooterVelocityController.toTicksPerSecond(targetRpm),
        ticksPerSecond, dt));
  }

  private boolean sample() {
    batteryVolts = Double.NaN;
    ticksPerSecond = Double.NaN;
    try {
      ticksPerSecond = motor.getVelocity();
      for (VoltageSensor sensor : voltageSensors) {
        double volts = sensor.getVoltage();
        if (volts > 0 && Double.isFinite(volts)) {
          batteryVolts = volts;
          break;
        }
      }
    } catch (RuntimeException unavailable) {
      batteryVolts = Double.NaN;
    }
    measuredRpm = ShooterVelocityController.toRpm(ticksPerSecond);
    valid = Double.isFinite(batteryVolts) && Double.isFinite(measuredRpm);
    fault = !Double.isFinite(measuredRpm) ? "Encoder invalido"
        : !Double.isFinite(batteryVolts) ? "Voltaje del Hub invalido" : "";
    return valid;
  }

  private void applyVolts(double volts) {
    if (!Double.isFinite(volts)) {
      valid = false;
      fault = "Ganancias invalidas";
      disableOutput();
      return;
    }
    outputPower = Math.max(0, Math.min(RobotConstants.SHOOTER_MAX_POWER, volts / batteryVolts));
    motor.set(outputPower);
  }

  private void disableOutput() {
    controller.reset();
    lastUpdateNanos = 0;
    outputPower = 0;
    motor.set(0);
  }

  public void testVolts(double volts) {
    targetRpm = 0;
    if (sample()) applyVolts(volts);
    else disableOutput();
  }

  public void sampleForTest() {
    if (!sample()) disableOutput();
  }

  public void applyTestVolts(double volts) {
    if (valid && targetRpm == 0) applyVolts(volts);
  }

  public double appliedVolts() {
    return outputPower == 0 ? 0 : outputPower * batteryVolts;
  }

  public double batteryVolts() { return batteryVolts; }
  public boolean validReading() { return valid; }
  public String fault() { return fault; }
  public ShooterVelocityController controller() { return controller; }

  public boolean isActive() {
    return targetRpm > 0;
  }

  public double getTargetRpm() {
    return targetRpm;
  }
  public double getVelocityRpm() {
    return measuredRpm;
  }
  public double getOutputPower() {
    return outputPower;
  }

  public void runAtMaxPowerForTest() {
    if (!sample()) {
      stop();
      return;
    }
    targetRpm = 0;
    outputPower = RobotConstants.SHOOTER_MAX_POWER;
    motor.set(outputPower);
  }

  public void setPower(double power) {
    outputPower = power;
    motor.set(outputPower);
  }

  public void outtake(){
    outputPower = RobotConstants.SHOOTER_REVERSE_POWER;
    motor.set(outputPower);
  }

  public int getEncoderPosition() {
    return motor.motor.getCurrentPosition();
  }

  public void stop() {
    targetRpm = 0;
    outputPower = 0;
    lastUpdateNanos = 0;
    controller.reset();
    // Use set(0) to keep MotorEx's cached power consistent for the next start.
    motor.set(0);
  }
}
