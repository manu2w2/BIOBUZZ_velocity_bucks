package org.firstinspires.ftc.teamcode.constants;

public class RobotConstants {
  // Hardware map names (Mecanum Chassis)
  public static final String FRONT_LEFT_MOTOR = "front_left";
  public static final String FRONT_RIGHT_MOTOR = "front_right";
  public static final String BACK_LEFT_MOTOR = "back_left";
  public static final String BACK_RIGHT_MOTOR = "back_right";

  // Medidas del tren motriz. Las dimensiones no incluyen los mecanismos.
  public static final double DRIVE_WIDTH_INCHES = 13.0;
  public static final double DRIVE_LENGTH_INCHES = 14.0;
  public static final double DRIVE_MASS_KG = 11.9;
  public static final double DRIVE_MAX_POWER = 0.9;

  // Nombres de los motores de recolección y alimentación en el Hardware Map.
  public static final String INTAKE_MOTOR = "intakeMotor";
  public static final String TRANSFER_MOTOR = "transferMotor";

  // El signo define el avance hacia el shooter. La recolección y el disparo usan potencias separadas.
  public static final double INTAKE_FORWARD_SIGN = -1.0;
  public static final double TRANSFER_FORWARD_SIGN = 1.0;
  public static final double INTAKE_POWER = 0.90;
  public static final double INTAKE_FEED_POWER = 0.75;
  public static final double TRANSFER_FEED_POWER = 0.81;

  // Tope del shooter. Las posiciones del servo se expresan entre 0 y 1.
  public static final String TOPE_SERVO = "servo1";

  // Calibrar ambas posiciones con Prueba de Servo antes de habilitar el tope.
  public static final double TOPE_REST_POSITION = 0.5;
  public static final double TOPE_ACTIVE_POSITION = 0.2;

  public static final String POLLEN_SERVO = "servo2";
  public static final String SHOOTER_LED = "shooterLed";

  // Motor del shooter en el Hardware Map.
  public static final String SHOOTER_MOTOR = "shooterMotor";
  // Encoder del REV HD Hex sin reducción. La transmisión hacia la rueda es 1:1.
  public static final double SHOOTER_TICKS_PER_REVOLUTION = 28.0;
  public static final int SHOOTER_STANDBY_TICKS_PER_SECOND = 500;
  public static final double SHOOTER_FREE_SPEED_TICKS_PER_SECOND = 2170; // Referencia para limitar el objetivo.
  public static final double SHOOTER_FREE_SPEED_RPM =
      SHOOTER_FREE_SPEED_TICKS_PER_SECOND * 60 / SHOOTER_TICKS_PER_REVOLUTION;
  public static final double SHOOTER_D_FILTER_SEC = 0.10;
  public static final double SHOOTER_MAX_POWER = 1.0;
  public static final double SHOOTER_REVERSE_POWER = 0.5;

  // Nombre inicial de la torreta y nombre de Pinpoint en el Hardware Map.
  public static final String TURRET_MOTOR = "turretMotor";
  public static final String PINPOINT_ODOMETRY = "pinpoint";
}
