# Investigación inicial de la torreta

Investigación del 17 de noviembre de 2026 y guía de puesta a punto de la torreta y Pinpoint. La configuración actual habilita el apuntado nominal con Pinpoint y deja desactivada la compensación de movimiento.

## BIOBUZZ

- La alianza lanza POLLEN y NECTAR a la CELL orientada hacia arriba para provocar el HIVE TIP. El HIVE gira entre dos estados; no es un blanco fijo. Evitar suponer que siempre está disponible la misma celda. [Manual BIOBUZZ, TU05](https://ftc-resources.firstinspires.org/ftc/game/cm-html/BIOBUZZ%20Competition%20Manual%20-%20TU05.htm).
- La regla G417 limita la interacción con el HIVE y permite inducir su movimiento lanzando elementos a la CELL orientada hacia arriba. El manual advierte que lanzar a una celda orientada hacia abajo durante el movimiento puede interferir con el TIP. Verificar manual y Q&A vigentes antes de competir. [Manual BIOBUZZ](https://ftc-resources.firstinspires.org/ftc/game/cm-html/BIOBUZZ%20Competition%20Manual%20-%20TU04.htm).
- Los AprilTag clusters de las CELLS se mueven junto al HIVE. El SDK 12 documentado en el README del proyecto advierte que no sirven como referencias fijas para localización absoluta. Pueden proporcionar información relativa al objetivo, pero antes de usar visión hay que confirmar cámara, montaje, detección válida, identidad y estado de la CELL. [FIRST: AprilTag clusters](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-apriltag-clusters/tech-tip-apriltag-clusters.html).

## Referencia Aztecbot

Aztecbot 22571 participó en el México Premier Event de julio de 2026, en la temporada DECODE. Se revisó [TurretSub de la rama premier](https://github.com/manu2w2/Aztecbot-22571/blob/f6b9bfcca766d6727c6c14d14796a6ccb8b658ae/TeamCode/src/main/java/Subsistemas/TurretSub.java) y su [TeleOp azul](https://github.com/manu2w2/Aztecbot-22571/blob/f6b9bfcca766d6727c6c14d14796a6ccb8b658ae/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opModes/teleOps/TeleOp_azulC.java).

- Emplea `MotorEx`, `PController`, encoder, conversión a grados, saturación y límites angulares; calcula el objetivo a partir de la posición y orientación del robot y un punto del campo.
- Sus relaciones, límites, ganancia y coordenadas corresponden a su robot y no se deben asumir para este. Su constructor reinicia el encoder sin homing; esto solo representa un cero físico si el mecanismo empieza en la referencia conocida. Su cálculo usa una pose de Pedro, que no debe activarse en el TeleOp actual. Su `periodic()` accede a la pose antes de comprobar `enabled` y requiere que se haya establecido.
- En BIOBUZZ, un punto fijo por sí solo no confirma cuál CELL está hacia arriba. Si se añade apuntado asistido, necesitará identificación y datos vigentes del blanco, comportamiento ante pérdida de señal, límites mecánicos verificados y una alternativa manual.

## Referencia física y geometría

El equipo confirmó HD Hex con encoder, cajas reales 2.89:1 y 3.61:1, engrane del motor de 47 dientes y de la torreta de 100, con una relación total de aproximadamente 22.197:1 y 621.5 cuentas por vuelta. TeleOp toma automáticamente como cero la posición del encoder al pulsar INIT. Coloca la torreta en su centro físico antes de ese paso. Los límites provisionales van de −90° a +90° y requieren comprobar la holgura de cables. El encoder y el cero físico determinan los límites por software.

Pinpoint sigue el **centro del chasis**. Pedro y TeleOp leen los mismos offsets y sentidos de pods desde `OdometryAimConfig`. El montaje de la torreta sitúa su pivote **21.6 mm hacia adelante** sobre el eje longitudinal del chasis. El Hardware Map usa `pinpoint`.

## Apuntado con Pinpoint

En Panels, abre **Configurables** y busca `TurretConfig` en `PanelsConfig`. Ahí se ajustan el nombre del motor, la geometría, los límites, el control y la asistencia. `OdometryAimConfig` contiene los ajustes de pose inicial, pods y coordenadas de las CELL. `motorName` debe coincidir con el motor de la torreta en el Hardware Map. Su valor inicial es `turretMotor`.

Ajusta `positionKp`, `toleranceDegrees` y `maxPower` en vivo. Para aplicar el nombre del motor, la inversión, la geometría, los límites o los parámetros de apuntado y odometría en TeleOp, detén el OpMode, aplica los cambios con la torreta en su centro físico y vuelve a pulsar **INIT**.

FIRST describe el campo como un cuadrado de aproximadamente 144 in por lado. Pedro Pathing Visualizer parte de seis losetas nominales de 24 in y descuenta 1.25 in por borde para modelar el espacio entre las paredes. El proyecto usa ese marco de 141.5 in, con origen `(0, 0)` en la esquina interior inferior izquierda vista desde el público. +X va hacia el jardín azul, +Y hacia el lado de puntuación y el rumbo positivo gira de +X hacia +Y. Para convertir una coordenada absoluta del marco anterior de 144 in al marco de Pedro, resta 1.25 in a cada eje. [Manual BIOBUZZ, §9.2](https://ftc-resources.firstinspires.org/ftc/game/manual?fid=71b3f40c-229b-4af1-a51a-08adafb29597#page=62) · [Coordenadas y obstáculos del Visualizer](https://github.com/Pedro-Pathing/Visualizer/blob/main/src/config/defaults.ts)

La pose predeterminada del centro del chasis es `(35 in, 134.5 in, −90°)` en la mitad roja. Supone que el intake apunta hacia el público (−Y) y la parte trasera del tren motriz toca la pared del lado de puntuación. El tren motriz mide 13 in de ancho por 14 in de largo y pesa 11.9 kg. Su lateral izquierdo llega a `X = 41.5 in`. El borde cercano de esa FLOWER está en `X ≈ 43.4 in` según el Visualizer, con 1.9 in de separación nominal respecto al tren motriz. En cancha, verifica el contacto y la separación con todos los mecanismos montados y ajusta la pose si cambia el punto de contacto. G304 exige tocar el perímetro y quedar fuera del volumen de puntuación de la FLOWER, sin tocarla. [Geometría del Visualizer](https://github.com/Pedro-Pathing/Visualizer/blob/main/src/config/defaults.ts) · [Manual BIOBUZZ, G304](https://ftc-resources.firstinspires.org/ftc/game/manual?fid=71b3f40c-229b-4af1-a51a-08adafb29597#page=102)

TeleOp carga la pose compartida en Pinpoint durante INIT. `Constants.createFollower()` usa esa misma pose para construir el follower de Pedro. Un autónomo puede indicar su propia posición de salida con `setPose()` en el mismo marco. Por ejemplo, `PoseFactory.degrees().of(24, 36, 90)` equivale a configurar X = 24, Y = 36 y rumbo = 90° en TeleOp. Verifica los signos con el chasis a 0° y a 90°.

La alianza y la coordenada Y del centro del chasis seleccionan la CELL nominal. Dentro de la franja de cruce se conserva el último lado elegido. Si el robot arranca dentro de esa franja, espera a salir para elegir. El blanco virtual se calcula como `CELL − velocidad × (demora de salida + tiempo de vuelo)`. TeleOp y Diagnóstico proyectan los 21.6 mm según el rumbo del chasis y usan ese pivote para calcular el ángulo y la distancia horizontal de tiro. El piloto confirma que la CELL elegida esté arriba.

Las posiciones nominales corresponden al centroide de la abertura en la cara externa de la costilla `am-5866` con la CELL elevada. La medición del STEP v26-27.2 tomó roja público y azul puntuación de la configuración del archivo y obtuvo las otras dos girando el HIVE 60° sobre su pivote. Para convertir del marco centrado del STEP al del visualizador se suman 70.75 in en X y en Y. La altura del centroide es aproximadamente 58.26 in y la distancia publicada usa la proyección horizontal. [CAD oficial de FIRST](https://ftc-resources.firstinspires.org/ftc/field) · [Medición de las aberturas](https://www.notion.so/41ce8aef8ea181638a82f331fd287fbe).

| Parámetros | Valor inicial y ajuste |
| --- | --- |
| `OdometryAimConfig.initialXInches`, `initialYInches`, `initialHeadingDegrees` | 35 in, 134.5 in y −90°. Ajustar antes de INIT si cambia la posición de salida. |
| `xPodOffsetMm`, `yPodOffsetMm` | +37.5 mm y −153.055 mm. Distancias con signo desde el centro del chasis a los pods. Ajusta en Panels y vuelve a INIT. |
| `TurretConfig.PIVOT_FORWARD_MM` | 21.6 mm del centro del chasis al pivote, hacia adelante. |
| `redPublicX`, `redPublicY` | CELL roja del lado del público. X = 58.01 in, Y = 54.23 in. |
| `redScoringX`, `redScoringY` | CELL roja del lado de puntuación. X = 58.01 in, Y = 87.27 in. |
| `bluePublicX`, `bluePublicY` | CELL azul del lado del público. X = 83.51 in, Y = 54.23 in. |
| `blueScoringX`, `blueScoringY` | CELL azul del lado de puntuación. X = 83.51 in, Y = 87.27 in. |
| `cellOffsetXInches`, `cellOffsetYInches` | 0 in en ambos ejes. Se suman a las cuatro CELL al pulsar INIT. Para ajustar una sola CELL, edita sus coordenadas X/Y. |
| `sideBoundaryY`, `sideMarginIn` | Frontera Y = 70.75 in y margen inicial de 0 in. Debajo de la frontera se elige público y encima se elige puntuación. Un margen mayor conserva el último lado dentro de la franja configurada. |
| `TurretConfig.aimEnabled`, `compensateMotion` | `true` y `false`, respectivamente. Se leen en INIT. Para activar la compensación, configura primero los tiempos medidos de salida y vuelo. |
| `zeroHeadingDeg` | 180°. Medir la diferencia entre el rumbo del chasis y la dirección del shooter con la torreta en su centro. Se lee en INIT. |
| `maxSpeedIps`, `maxTurnDps` | Límites de 12 in/s y 25°/s para indicar estabilidad de apuntado. La torreta sigue apuntando al superarlos. Se leen en INIT. |
| `aimStableSec`, `maxPoseGapSec` | 0.15 s de alineación continua y 0.15 s de intervalo máximo entre muestras. Ajustar con las trazas en INIT. |
| `feedDelaySec`, `flightTimeSec` | −1 s indica que falta medirlos. Medir con vídeo desde el primer avance ordenado hasta la salida y desde la salida hasta la CELL, respectivamente. La compensación exige ambas medidas antes de INIT. |
| `positionKp`, `toleranceDegrees`, `maxPower` | 0.10 por grado, 1° y 0.70. Se pueden ajustar en vivo. La banda de 1° se usa para indicar alineación. La torreta sigue corrigiendo hasta medio tick del encoder (≈0.29° con la relación actual). |
| `TurretConfig.inverted`, `OdometryAimConfig.reverseX`, `OdometryAimConfig.reverseY` | La torreta empieza invertida (`true`) y ambos pods sin invertir (`false`). Son editables en Panels. Aplica los cambios con un nuevo INIT en el centro. |

Con la asistencia activa, Driver Station muestra la estabilidad y la corrección acumulada. RB del mando 1 suma 2,5° al objetivo y LB resta 2,5° por pulsación. El objetivo corregido pasa por los límites de la torreta. LT del mando 2 controla el disparo directamente, incluso durante las correcciones y los cambios de CELL. La salida de una pieza exige observación física.

## Diagnóstico de solo telemetría

En la Driver Station, abre **Pruebas → Diagnostico de apuntado (solo telemetria)**. Coloca la torreta en su centro físico antes de INIT y mantén el chasis quieto hasta **Pose lista**. El OpMode configura Pinpoint, toma el cero del encoder y publica las lecturas sin mandar potencia a motores ni posiciones a servos.

- Después de START, desplaza el chasis a mano sin girarlo. En **Cuentas pod X / pod Y**, avanzar debe aumentar X y desplazarse a la izquierda debe aumentar Y. Si una cuenta baja, cambia `reverseX` o `reverseY` en Panels y vuelve a INIT. Al girar a la izquierda aumenta el rumbo. Rojo y Azul se muestran en paralelo.
- La tabla **CELL** muestra el lado seleccionado, el centro X/Y con el offset aplicado y su distancia horizontal desde el pivote. Diagnóstico muestra rojo y azul. TeleOp muestra la CELL de su alianza y la distancia que recibe el shooter. `ShooterSubsystem.targetTicksPerSecondForDistance` invierte la curva de Desmos, ajustada con velocidad en ticks/s en el eje X y distancia en pulgadas en el eje Y. La consigna de Panels sirve de respaldo si falta la distancia o la curva queda fuera del rango admitido.
- Compara el ángulo actual de la torreta con los objetivos de la pantalla. Cuando el horizonte está configurado, aparecen además el blanco virtual y la diferencia entre el ángulo nominal y el compensado. El estado **Dentro/Fuera** compara el objetivo mostrado con los límites configurados.
- Usa el estado de Pinpoint y los tiempos de ciclo y lectura para identificar pérdidas de pose o lecturas lentas. Los tiempos de salida y vuelo requieren una medición aparte con piezas.

## Medición de offsets de Pinpoint

En **Pruebas → Medir offsets de Pinpoint** puedes estimar `xPodOffsetMm` y `yPodOffsetMm` sin accionar motores. Antes de medir, verifica el sentido de los pods con **Diagnóstico de apuntado**. El pod X debe contar positivo al empujar el chasis hacia adelante y el pod Y al moverlo hacia la izquierda.

1. Con los pods tocando el piso y espacio para girar, marca en el piso el punto directamente debajo del centro del chasis. Pulsa **INIT** con el robot quieto y espera **Pose lista**. Pulsa **START** y luego **A** para capturar la referencia.
2. Gira el chasis a mano cerca de 180° y mantén su centro sobre la marca. Detén el chasis y pulsa **B**. La pantalla muestra **Offsets medidos (mm)** y la deriva de la pose con los offsets cargados en INIT.
3. Repite en el otro sentido. Si los valores difieren claramente, revisa si el centro se desplazó o si resbaló algún pod y vuelve a medir. Si coinciden, copia X e Y a `OdometryAimConfig` en Panels y vuelve a INIT. El X mide el desplazamiento lateral del pod que lee avance, positivo a la izquierda. El Y mide el desplazamiento longitudinal del pod que lee movimiento lateral, positivo hacia adelante. [Manual de goBILDA](https://www.gobilda.com/content/user_manuals/3110-0002-0001%20User%20Guide.pdf#page=2)
4. Repite el giro con los offsets nuevos y comprueba que la deriva disminuya. En cancha, vuelve a **Diagnóstico de apuntado** desde la pose de salida real y compara la pose y la CELL roja seleccionada al cruzar de puntuación a público.

## Puesta a punto

1. En **Prueba de centro de torreta**, sin pelotas, con holgura de cables y STOP accesible, coloca la torreta en el centro físico. Y del mando 1 confirma el cero. Mantener A con izquierda solicita +8° y debe girar físicamente a la izquierda. Si gira a la derecha, cambia `TurretConfig.inverted`, vuelve al centro y confirma con Y. Si el encoder informa que sale de ±12°, la prueba se detiene.

   `TurretConfig.centerTestMaxPower` arranca en 0.20 y se puede ajustar en vivo desde Panels. La prueba respeta el menor de ese valor y `maxPower`. La Driver Station muestra los dos límites, el ángulo que lee el encoder y la potencia que el código envía al motor. Suelta A para detener la torreta.
2. Verifica los sentidos de los pods en **Diagnostico de apuntado (solo telemetria)**. Mantén el chasis inmóvil hasta **Pose lista** después de INIT.
3. En TeleOp, verificar **Cero guardado en INIT** y **Pose inicial lista**. Activar `benchPanels` y `recordTrace` antes de START para el diagnóstico. Con la torreta despejada y sin piezas, comparar primero reposo y movimientos laterales en ambos sentidos con compensación apagada y encendida.
4. En banco, medir el pico de RPM con el transfer detenido y los tiempos de apertura, cierre, salida y vuelo. Probar una pieza por intento a la misma distancia y velocidad lateral. Registrar la altura de la primera, error lateral y avance residual tras cortar el transfer. Comparar tandas de dos y cuatro solo después de medir esos tiempos. Variar una sola potencia por ensayo.
5. Comparar p50, p95, p99 y máximo en Driver Station con la telemetría de taller y el CSV activados por separado. En los CSV, usar `pinpoint_ms` y `aim_ms` para distinguir lectura de procesamiento. Las pruebas de escritorio cubren la geometría y las interrupciones. Las medidas de tiempo y el comportamiento físico con piezas se validan en el Hub y en cancha.
