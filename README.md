# Velocity Bucks #39347 | BIOBUZZ

**Velocity Bucks #39347** es un equipo independiente de FIRST Tech Challenge (FTC) de Mérida, Yucatán, México. Diseñamos, programamos y construimos robots mientras aprendemos en equipo.

Este repositorio reúne el código del robot para la temporada BIOBUZZ 2026–2027 y genera la aplicación Android Robot Controller. Conoce más sobre el equipo en nuestro [sitio web](https://manu2w2.github.io/VelocityBucks/) y consulta el [registro de FIRST](https://ftc-events.firstinspires.org/2026/region/MX).

## Comenzar

1. Clona este repositorio: `git clone https://github.com/manu2w2/BIOBUZZ_velocity_bucks.git`.
2. Abre la carpeta del proyecto en Android Studio **Narwhal 3 Feature Drop o posterior** y espera a que Gradle sincronice las dependencias. Se requiere el SDK de Android y un JDK compatible; AGP 8.13.2 requiere JDK 17 o superior. La configuración local del SDK permanece en `local.properties`, que no se comparte por Git.
3. Comprueba con el equipo qué rama contiene el trabajo que necesitas. El repositorio tiene `master` y `dev`; no asumas que ambas tienen el mismo estado.
4. Modifica el código del equipo en `TeamCode` y compila antes de compartir los cambios.

En Windows, desde la raíz del proyecto:

```powershell
.\gradlew.bat :TeamCode:compileDebugJavaWithJavac :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
```

En macOS o Linux usa `./gradlew` con las mismas tareas. La primera ejecución puede requerir conexión para descargar Gradle y las dependencias. El APK de depuración se genera en `TeamCode/build/outputs/apk/debug/`. Una compilación correcta no valida el comportamiento físico del robot; si Gradle indica `NO-SOURCE`, esa tarea no ejecutó pruebas.

## Organización

- [`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/): código del equipo, organizado en `opmodes`, `commands`, `subsystems`, `constants`, `control`, `pedroPathing` y `samples`.
- [`FtcRobotController/`](FtcRobotController/): módulo del SDK y ejemplos oficiales.
- [`docs/TELEOP_Y_DEPENDENCIAS.md`](docs/TELEOP_Y_DEPENDENCIAS.md): descripción del TeleOp, hardware, dependencias y verificaciones pendientes; revisa su fecha y contrástala con el código actual.
- [`docs/TORRETA_INVESTIGACION.md`](docs/TORRETA_INVESTIGACION.md): investigación y configuración de la torreta.
- [`docs/FTC_SDK_README.md`](docs/FTC_SDK_README.md): README y notas de versiones originales del SDK.
- [Guía de contribución](.github/CONTRIBUTING.md): recomendaciones para trabajar en equipo.

## Sistema de disparo en TeleOp

Selecciona **SolversLib: TeleOp Rojo** o **SolversLib: TeleOp Azul** según tu alianza. Coloca la torreta en su centro físico antes de **INIT** y mantén el chasis quieto mientras Pinpoint calibra. El código toma como cero la posición actual de la torreta y usa la pose inicial configurada en Panels.

| Mando | Control | Acción |
| --- | --- | --- |
| 1 | **Sticks** | Manejan el chasis. |
| 1 | **RB / LB** | Suman / restan 2,5° por pulsación al apuntado de la torreta. |
| 2 | **LB** | Alterna la recolección con intake y transfer. |
| 2 | **RB** | Alterna entre la espera y la velocidad de disparo para mantenerla entre ráfagas. |
| 2 | **LT ≥ 50 %** | Pide la velocidad de disparo y solicita una ráfaga mientras lo sostienes. |
| 2 | **B sostenida** | Cancela la ráfaga, cierra el tope e invierte intake y transfer tras el cierre. |
| 2 | **Y** | Alterna la posición del servo de polen. |

Desde **START**, el shooter gira en espera cerca de **500 ticks/s** en lazo abierto. Con LT sostenido, acelera hacia la consigna de disparo y, en cuanto tiene una consigna y lecturas válidas, el tope recibe la orden de apertura. Intake y transfer arrancan **0,20 s** después, ajustables con `topeOpenSeconds` en Panels. LT puede alimentar mientras la rueda acelera, la torreta corrige o el chasis se mueve. Al soltar LT se corta la alimentación, el tope cierra y la rueda vuelve a espera si RB está desactivado. El tiempo de cierre predeterminado es **0,40 s** antes de retomar la recogida o permitir la reversa.

La consigna de disparo se calcula con la distancia a la CELL. Si la distancia falta o queda fuera del alcance de la curva, se usa el respaldo de **1160 ticks/s** (≈ **2486 RPM**), editable en Panels. El controlador usa ticks/s enteros para la consigna y la velocidad medida. Consulta **Disparo**, **LT mando 2**, **Apuntado**, **Ajuste torreta (mando 1)**, **Shooter actual / meta** y **Tope** en Driver Station. [Guía completa de TeleOp](docs/TELEOP_Y_DEPENDENCIAS.md#intake-transfer-shooter-y-tope)

El indicador muestra rojo con el shooter apagado, amarillo en espera o fuera de la banda de disparo, azul dentro de la banda y morado desde la orden de apertura del tope. La banda usa `ShooterConfig.settlingBandPercent` (±3 % de inicio). Conecta el indicador a un puerto de servo libre del Hub y configúralo como **Servo** con el nombre `shooterLed`. [LED goBILDA 3118-0808-0002](https://www.gobilda.com/rgb-indicator-light-pwm-controlled/)

### Configuración en Panels

En el widget **Configurables**, busca los grupos de `PanelsConfig`.

| Grupo | Ajustes principales |
| --- | --- |
| `ShooterConfig` | Velocidad objetivo, ganancias FF + PD, tiempos del tope, potencias de alimentación, recuperación, telemetría y CSV. |
| `TurretConfig` | Motor del Hardware Map (`turretMotor`), inversión, encoder, relaciones, límites, tolerancia, potencia y asistencia. |
| `OdometryAimConfig` | Pose de salida, offsets y sentido de los pods, X/Y de las cuatro CELL y margen para cambiar de lado. |

La pose inicial predeterminada es `(35 in, 134.5 in, −90°)` en el marco de 141.5 in de Pedro Pathing Visualizer. En la salida roja, la referencia es la parte trasera del tren motriz contra la pared del lado de puntuación, con el intake hacia el público y la FLOWER a la izquierda. Si arrancas en otra posición, copia la pose del visualizador a Panels antes de **INIT**. Confirma que el `motorName` corresponde a la torreta y reinicia el OpMode para aplicar cambios de geometría, límites, asistencia o pose. Las ganancias del shooter y `positionKp`, `toleranceDegrees` y `maxPower` de la torreta se leen en ejecución. [Parámetros de torreta, Pinpoint y CELL](docs/TORRETA_INVESTIGACION.md#apuntado-con-pinpoint)

## Versiones del proyecto

| Componente | Versión configurada |
| --- | --- |
| FTC SDK | 12.0.0 |
| Gradle / Android Gradle Plugin | 9.1.0 / 8.13.2 |
| Nivel de código Java | 8 (distinto del JDK que ejecuta Gradle) |
| SolversLib | 0.3.6 |
| Pedro Pathing revhub / tuning | 3.0.2 / 1.0.3 |
| FTC Dashboard / Panels | 0.5.1 / 1.0.12 |

Consulta los archivos Gradle para el detalle y evita actualizar componentes por separado sin comprobar compatibilidad. La [documentación oficial de FTC](https://ftc-docs.firstinspires.org/) y los [ejemplos del SDK](FtcRobotController/src/main/java/org/firstinspires/ftc/robotcontroller/external/samples/) son referencias útiles.

## Pruebas en el robot

Antes de ejecutar un OpMode, confirma la configuración y los nombres de hardware con el robot real. Prueba movimientos y mecanismos por separado, con supervisión, espacio despejado, potencia limitada y STOP accesible. Ajustes de odometría, torreta y shooter requieren calibración y verificación física; compilar no demuestra que sean seguros ni correctos.

1. Usa **Diagnóstico de apuntado (solo telemetría)** para verificar la pose, la CELL y el ángulo. Comprueba el cero y el sentido del motor con **Prueba de centro de torreta**.
2. Usa **Prueba de Servo** para comprobar las posiciones del tope y medir su recorrido. Verifica que abra por completo en **0,20 s** antes de alimentar piezas.
3. Usa **Shooter Tuning** con la rueda despejada para revisar el encoder y medir la respuesta. Después prueba la secuencia de TeleOp por etapas. [Ajuste del shooter con Panels](docs/TELEOP_Y_DEPENDENCIAS.md#ajuste-del-shooter-con-panels)

## Licencia

Consulta [LICENSE](LICENSE) para las condiciones incluidas con el SDK de FIRST.
