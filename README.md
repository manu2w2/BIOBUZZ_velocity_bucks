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

## Versiones del proyecto

| Componente | Versión configurada |
| --- | --- |
| FTC SDK | 12.0.0 |
| Gradle / Android Gradle Plugin | 9.1.0 / 8.13.2 |
| Nivel de código Java | 8 (distinto del JDK que ejecuta Gradle) |
| SolversLib | 0.3.6 |
| Pedro Pathing revhub / tuning | 3.0.2 / 1.0.3 |
| FTC Dashboard / Panels | 0.6.0 / 1.0.12 |

Consulta los archivos Gradle para el detalle y evita actualizar componentes por separado sin comprobar compatibilidad. La [documentación oficial de FTC](https://ftc-docs.firstinspires.org/) y los [ejemplos del SDK](FtcRobotController/src/main/java/org/firstinspires/ftc/robotcontroller/external/samples/) son referencias útiles.

## Pruebas en el robot

Antes de ejecutar un OpMode, confirma la configuración y los nombres de hardware con el robot real. Prueba movimientos y mecanismos por separado, con supervisión, espacio despejado, potencia limitada y STOP accesible. Ajustes de odometría, torreta y shooter requieren calibración y verificación física; compilar no demuestra que sean seguros ni correctos.

## Licencia

Consulta [LICENSE](LICENSE) para las condiciones incluidas con el SDK de FIRST.
