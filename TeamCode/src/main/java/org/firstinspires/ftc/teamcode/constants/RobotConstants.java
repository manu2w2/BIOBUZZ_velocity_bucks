package org.firstinspires.ftc.teamcode.constants;

public class RobotConstants {
  // Hardware map names (Mecanum Chassis)
  public static final String FRONT_LEFT_MOTOR = "front_left";
  public static final String FRONT_RIGHT_MOTOR = "front_right";
  public static final String BACK_LEFT_MOTOR = "back_left";
  public static final String BACK_RIGHT_MOTOR = "back_right";

  public static final double DRIVE_MAX_POWER = 0.9;

  // Intake and transfer
  public static final String INTAKE_MOTOR = "intakeMotor";
  public static final String TRANSFER_MOTOR = "transferMotor";

  // Power signs for moving pieces toward the shooter.
  public static final double INTAKE_FORWARD_SIGN = -1.0;
  public static final double TRANSFER_FORWARD_SIGN = 1.0;
  public static final double INTAKE_POWER = 0.90;
  public static final double INTAKE_FEED_POWER = 0.5;
  public static final double TRANSFER_FEED_POWER = 0.5;

  // Tope (normalized servo positions)
  public static final String TOPE_SERVO = "servo1";

  // Calibrate both positions with Prueba de Servo before enabling the tope.
  public static final double TOPE_REST_POSITION = 0.5;
  public static final double TOPE_ACTIVE_POSITION = 0.2;

  public static final String POLLEN_SERVO = "pollenServo";

  // Shooter motor configuration name.
  public static final String SHOOTER_MOTOR = "shooterMotor";
  // REV HD Hex bare motor encoder; wheel transmission is 1:1.
  public static final double SHOOTER_TICKS_PER_REVOLUTION = 28.0;
  public static final double SHOOTER_FREE_SPEED_TICKS_PER_SECOND = 2170;
  public static final double SHOOTER_FREE_SPEED_RPM =
      SHOOTER_FREE_SPEED_TICKS_PER_SECOND * 60 / SHOOTER_TICKS_PER_REVOLUTION;
  public static final double SHOOTER_D_FILTER_SEC = 0.10;
  public static final double SHOOTER_MAX_POWER = 1.0;
  public static final double SHOOTER_REVERSE_POWER = 0.5;

  // Turret and odometry
  public static final String TURRET_MOTOR = "turretMotor";
  public static final String PINPOINT_ODOMETRY = "pinpoint";
}
