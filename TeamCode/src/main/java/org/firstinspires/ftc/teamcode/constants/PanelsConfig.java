package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;
import dev.frozenmilk.sinister.loading.Pinned;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

// @Pinned hace que Panels y los OpModes cargados por Sloth compartan los mismos campos estáticos.
@Pinned
public final class PanelsConfig {
  private PanelsConfig() {}

  @Pinned
  @Configurable
  public static final class ShooterConfig {
    private ShooterConfig() {}

    // Feedforward (kS, kV) y corrección de velocidad (kP, kD). La salida se calcula en voltios.
    public static volatile double kS = 0.21;   // V
    public static volatile double kV = 0.0053; // V/(tick/s)
    public static volatile double kP = 0.02;   // V/(tick/s)
    public static volatile double kD = 0.005;  // V/(tick/s²)
    // Límites y referencias para el ensayo de taller y para TeleOp.
    public static volatile double maxTestVolts = 10;
    public static volatile double testTargetTicksPerSecond = 1160;
    public static volatile double SHOOTER_TARGET_TICKS_PER_SECOND = 1160;
    public static volatile double settlingBandPercent = 3;
    // 0 = verificar encoder, 1 = caracterizar el motor, 2 = medir tres escalones en lazo cerrado.
    public static volatile int testMode = 0;
    public static volatile boolean recordTrace = false;
    public static volatile boolean benchPanels = false;

    // Abrir con velocidad estable. Si se habilita la recuperación, la banda de pausa es más amplia.
    public static volatile double feedReadyBandPercent = 5.0;
    public static volatile double feedPauseBandPercent = 6.0;
    public static volatile double feedStableSeconds = 0.20;
    // Tiempo de recorrido del servo antes de arrancar o volver a habilitar los motores de alimentación.
    public static volatile double topeOpenSeconds = 0.20;
    public static volatile double topeCloseSeconds = 0.40;
    public static volatile double feedIntakePower = RobotConstants.INTAKE_FEED_POWER;
    public static volatile double feedTransferPower = RobotConstants.TRANSFER_FEED_POWER;
    public static volatile boolean pauseFeedForRecovery = false;
  }

  /** Ajustes de taller de la torreta. Verificar los valores iniciales en el robot real. */
  @Pinned
  @Configurable
  public static final class TurretConfig {
    private TurretConfig() {}

    // Nombre en el Hardware Map y sentido del motor. Aplicar antes de INIT.
    public static volatile String motorName = RobotConstants.TURRET_MOTOR;
    public static volatile boolean inverted = true; // Provisional, verificar el giro físico.
    // Encoder del motor, dos reducciones en serie y dientes de la transmisión final.
    public static volatile double motorTicksPerRevolution = 28.0;
    public static volatile double gearboxRatio3 = 2.89;
    public static volatile double gearboxRatio4 = 3.61;
    public static volatile double motorGearTeeth = 47.0;
    public static volatile double turretGearTeeth = 100.0;

    // Recorrido provisional desde el centro físico. Verificar la holgura de los cables antes de moverla.
    public static volatile double minAngleDegrees = -180.0;
    public static volatile double maxAngleDegrees = 180.0;
    // Se ajustan en vivo la potencia por grado de error, la tolerancia en grados y el límite de potencia [0, 1].
    public static volatile double positionKp = 0.1;
    public static volatile double toleranceDegrees = 1;
    public static volatile double maxPower = 0.7;
    public static volatile double centerTestMaxPower = 0.20; // Solo para la prueba de centro.

    // La asistencia y la compensación se eligen antes de INIT.
    public static volatile boolean aimEnabled = true;
    public static volatile boolean compensateMotion = false;
    public static volatile double zeroHeadingDeg = 0; // Desfase entre rumbo del chasis y shooter al centro.
    // Límites del chasis para permitir el disparo. La torreta sigue corrigiendo al rebasarlos.
    public static volatile double maxSpeedIps = 12;
    public static volatile double maxTurnDps = 25;
    public static volatile double aimStableSec = 0.15; // Alineación continua antes de permitir el disparo.
    public static volatile double maxPoseGapSec = 0.15;
    // Desde el primer avance hasta la salida de la pieza, y desde la salida hasta la CELL. -1 indica sin medir.
    public static volatile double feedDelaySec = -1;
    public static volatile double flightTimeSec = -1;

    /** Convierte vueltas completas de la torreta en cuentas del encoder del motor. */
    public static double ticksPerTurn() {
      return motorTicksPerRevolution * gearboxRatio3 * gearboxRatio4 * turretGearTeeth / motorGearTeeth;
    }
  }

  /** Pose y coordenadas de campo compartidas con Pedro. Pinpoint mide desde el pivote de la torreta. */
  @Pinned
  @Configurable
  public static final class OdometryAimConfig {
    private OdometryAimConfig() {}

    public static final DistanceUnit FIELD_UNIT = DistanceUnit.INCH;
    public static final GoBildaOdometryPods POD_TYPE = GoBildaOdometryPods.goBILDA_4_BAR_POD;
    // Distancias con signo desde el pivote a los pods y correcciones de su sentido de lectura.
    public static double xPodOffsetMm = -37.450;
    public static double yPodOffsetMm = -174.705;
    public static boolean reverseX = false;
    public static boolean reverseY = false;
    // Esquina roja del lado de puntuación, con el intake hacia el campo.
    // El pivote queda a 13 / 2 pulgadas de la pared lateral y a 13.83 / 2 de la trasera.
    public static double initialXInches = 6.5;
    public static double initialYInches = 137.085;
    public static double initialHeadingDegrees = -90;

    // Coordenadas X/Y de cada CELL en pulgadas. El origen de Pedro queda a la izquierda del público.
    // El apuntado toma una copia al pulsar INIT. Public y Scoring indican el lado del campo.
    public static volatile double redPublicX = 59.26;
    public static volatile double redPublicY = 55.48;
    public static volatile double redScoringX = 59.26;
    public static volatile double redScoringY = 88.52;
    public static volatile double bluePublicX = 84.76;
    public static volatile double bluePublicY = 55.48;
    public static volatile double blueScoringX = 84.76;
    public static volatile double blueScoringY = 88.52;
    public static final double CELL_HEIGHT_IN = 58.26; // Altura de referencia. El apuntado usa X e Y.
    // La banda alrededor de Y evita alternar de CELL por ruido al cruzar la mitad del campo.
    public static double sideBoundaryY = 72;
    public static double sideMarginIn = 3;

    public static Pose2D initialPose() {
      if (!Double.isFinite(initialXInches) || !Double.isFinite(initialYInches)
          || !Double.isFinite(initialHeadingDegrees)) {
        throw new IllegalArgumentException("Pose inicial de Pinpoint invalida");
      }
      return new Pose2D(FIELD_UNIT, initialXInches, initialYInches, AngleUnit.DEGREES,
          initialHeadingDegrees);
    }

    public static EncoderDirection xPodDirection() {
      return reverseX ? EncoderDirection.REVERSED : EncoderDirection.FORWARD;
    }

    public static EncoderDirection yPodDirection() {
      return reverseY ? EncoderDirection.REVERSED : EncoderDirection.FORWARD;
    }
  }

  @Pinned
  @Configurable
  public static final class PollenServoConfig {
    private PollenServoConfig() {}

    // Set both calibrated positions in [0, 1] before INIT to enable the servo.
    public static volatile double upPosition = 0;
    public static volatile double downPosition = 0.7;
  }
}
