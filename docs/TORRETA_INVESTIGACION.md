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

Manuel midió los offsets de los pods desde el **centro del agujero de la torreta**. El punto de seguimiento de Pinpoint es ese mismo pivote, con X pod **−37.450 mm** e Y pod **−174.705 mm**. Pedro y TeleOp leen los mismos offsets y sentidos de pods desde `OdometryAimConfig`. El Hardware Map usa `pinpoint`. La pose inicial predeterminada es `(0, 0, 0°)`, en el origen de Pedro. Configura la posición y el rumbo medidos del pivote antes de INIT.

## Apuntado con Pinpoint

En Panels, abre **Configurables** y busca `TurretConfig` en `PanelsConfig`. Ahí se ajustan el nombre del motor, la geometría, los límites, el control y la asistencia. `OdometryAimConfig` contiene los ajustes de pose inicial, pods y coordenadas de las CELL. `motorName` debe coincidir con el motor de la torreta en el Hardware Map. Su valor inicial es `turretMotor`.

Ajusta `positionKp`, `toleranceDegrees` y `maxPower` en vivo. Para aplicar el nombre del motor, la inversión, la geometría, los límites o los parámetros de apuntado y odometría en TeleOp, detén el OpMode, aplica los cambios con la torreta en su centro físico y vuelve a pulsar **INIT**.

El origen `(0, 0)` de Pedro está en la esquina inferior izquierda, vista desde el público. +X va hacia el HIVE azul, +Y hacia el lado de puntuación y el rumbo positivo gira de +X hacia +Y. Un punto del marco anterior centrado en cancha se convierte sumando 72 pulgadas a X e Y. El rumbo y los vectores de velocidad conservan sus valores. [Coordenadas de Pedro Pathing](https://pedropathing.com/docs/pathing/reference/coordinates)

TeleOp carga la pose compartida en Pinpoint durante INIT. `Constants.createFollower()` usa esa misma pose para construir el follower de Pedro. Un autónomo puede indicar su propia posición de salida con `setPose()` en el mismo marco. Por ejemplo, `PoseFactory.degrees().of(24, 36, 90)` equivale a configurar X = 24, Y = 36 y rumbo = 90° en TeleOp. Verifica los signos con el chasis a 0° y a 90°.

La alianza y el lado Y seleccionan la CELL nominal. Dentro de la franja de cruce se conserva el último lado elegido. Si el robot arranca dentro de esa franja, espera a salir para elegir. El blanco virtual se calcula como `CELL − velocidad × (demora de salida + tiempo de vuelo)`. La torreta apunta desde su pivote a ese blanco en el plano horizontal. El piloto confirma que la CELL elegida esté arriba.

| Parámetros | Valor inicial y ajuste |
| --- | --- |
| `OdometryAimConfig.initialXInches`, `initialYInches`, `initialHeadingDegrees` | 0, 0 y 0°. Medir el pivote y el rumbo real antes de INIT. |
| `redPublicX`, `redPublicY` | CELL roja del lado del público. X = 59.26 in, Y = 55.48 in. |
| `redScoringX`, `redScoringY` | CELL roja del lado de puntuación. X = 59.26 in, Y = 88.52 in. |
| `bluePublicX`, `bluePublicY` | CELL azul del lado del público. X = 84.76 in, Y = 55.48 in. |
| `blueScoringX`, `blueScoringY` | CELL azul del lado de puntuación. X = 84.76 in, Y = 88.52 in. |
| `sideBoundaryY`, `sideMarginIn` | Frontera Y = 72 in y margen de 3 in por lado. Se elige público por debajo de Y = 69 in y puntuación por encima de Y = 75 in. Dentro de esa franja se conserva el último lado. |
| `TurretConfig.aimEnabled`, `compensateMotion` | `true` y `false`, respectivamente. Se leen en INIT. Para activar la compensación, configura primero los tiempos medidos de salida y vuelo. |
| `zeroHeadingDeg` | 0°. Medir la diferencia entre el rumbo del chasis y la dirección del shooter con la torreta en su centro. Se lee en INIT. |
| `maxSpeedIps`, `maxTurnDps` | Límites iniciales de 12 in/s y 25°/s. Verificar con desplazamientos y giros lentos. Se leen en INIT. |
| `aimStableSec`, `maxPoseGapSec` | 0.15 s de alineación continua y 0.15 s de intervalo máximo entre muestras. Ajustar con las trazas en INIT. |
| `feedDelaySec`, `flightTimeSec` | −1 s indica que falta medirlos. Medir con vídeo desde el primer avance ordenado hasta la salida y desde la salida hasta la CELL, respectivamente. La compensación exige ambas medidas antes de INIT. |
| `positionKp`, `toleranceDegrees`, `maxPower` | 0.01 por grado, 2° y 0.50. Se pueden ajustar en vivo. Reduce la potencia para verificar sentido y detención en banco. La geometría, los límites y la inversión del motor requieren un nuevo INIT si cambian. |

Con la asistencia activa, el tope espera RPM y alineación estables y se vuelven a comprobar al terminar la apertura. Un cambio de CELL con el gatillo sostenido exige soltarlo y volver a presionarlo. Si se pierde alineación o pose con el tope abierto, se corta la alimentación y se cierra el tope. El CSV registra esas transiciones, pero la salida de una pieza exige observación física.

## Diagnóstico de solo telemetría

En la Driver Station, abre **Pruebas → Diagnostico de apuntado (solo telemetria)**. Coloca la torreta en su centro físico antes de INIT y mantén el chasis quieto hasta **Pose lista**. El OpMode configura Pinpoint, toma el cero del encoder y publica las lecturas sin mandar potencia a motores ni posiciones a servos.

- Después de START, desplaza el chasis a mano. Comprueba X, Y, rumbo, velocidades y el cambio de CELL al cruzar el margen. Rojo y Azul se muestran en paralelo, sin seleccionar alianza.
- Compara el ángulo actual de la torreta con los objetivos de la pantalla. Cuando el horizonte está configurado, aparecen además el blanco virtual y la diferencia entre el ángulo nominal y el compensado. El estado **Dentro/Fuera** compara el objetivo mostrado con los límites configurados.
- Usa el estado de Pinpoint y los tiempos de ciclo y lectura para identificar pérdidas de pose o lecturas lentas. Los tiempos de salida y vuelo requieren una medición aparte con piezas.

## Puesta a punto

1. En **Prueba de centro de torreta**, sin pelotas, con holgura de cables y STOP accesible, colocar la torreta en el centro físico. Y del mando 1 confirma el cero. Mantener A con izquierda o derecha solicita ±8° a potencia de hasta 0.08. Si el encoder informa que sale de ±12°, la prueba se detiene y requiere volver a confirmar el centro. Verificar signo y detención antes de probar recorridos mayores.
2. Verificar los sentidos de los pods. La X de Pinpoint debe crecer al avanzar, la Y al desplazarse a la izquierda. Mantener el chasis inmóvil hasta **Pose inicial lista** después de INIT. El programa no establece una nueva pose en movimiento si se pulsa START demasiado pronto.
3. En TeleOp, verificar **Cero guardado en INIT** y **Pose inicial lista**. Activar `benchPanels` y `recordTrace` antes de START para el diagnóstico. Con la torreta despejada y sin piezas, comparar primero reposo y movimientos laterales en ambos sentidos con compensación apagada y encendida.
4. En banco, medir el pico de RPM con el transfer detenido y los tiempos de apertura, cierre, salida y vuelo. Probar una pieza por intento a la misma distancia y velocidad lateral. Registrar la altura de la primera, error lateral y avance residual tras cortar el transfer. Comparar tandas de dos y cuatro solo después de medir esos tiempos. Variar una sola potencia o la pausa de recuperación por ensayo.
5. Comparar p50, p95, p99 y máximo en Driver Station con la telemetría de taller y el CSV activados por separado. En los CSV, usar `pinpoint_ms` y `aim_ms` para distinguir lectura de procesamiento. Las pruebas de escritorio cubren la geometría y las interrupciones. Las medidas de tiempo y el comportamiento físico con piezas se validan en el Hub y en cancha.
