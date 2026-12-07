# Simulador Cinemático y Planificador de Trayectorias — Brazo Robótico RRR (3 GDL)

Aplicación de escritorio desarrollada en **C# con Programación Orientada a Objetos (POO) y Windows Forms (.NET Framework 4.7.2)** sin librerías externas de robótica ni gráficos (`System.Math`, `GDI+` y `System.Xml.Serialization` puros).

## Arquitectura del Manipulador
- **Configuración fija:** Brazo antropomórfico espacial **RRR de 3 Grados de Libertad**:
  - **Junta 1 ($\theta_1$):** Base rotacional sobre el eje $+Z$ (`[-150°, +150°]`).
  - **Junta 2 ($\theta_2$):** Hombro en el plano radial $RZ$ (`[-30°, +150°]`).
  - **Junta 3 ($\theta_3$):** Codo relativo en el plano radial $RZ$ (`[-150°, +150°]`, Codo Arriba / Codo Abajo).
- **Dimensiones estándar (configurables en vivo):** $L_0 = 120\text{ mm}$, $L_1 = 180\text{ mm}$, $L_2 = 150\text{ mm}$ (alcance útil: $30\text{ mm}$ a $330\text{ mm}$).

## Funcionalidades Principales
1. **Dos vistas sincronizadas en tiempo real (`GDI+` con doble búfer):** `Top View` (plano $XY$) y `Side View` (plano $RZ$) controladas con `TrackBar`.
2. **Cinemática Directa (FK) e Inversa (IK) en 3D:** Con selección de postura **Codo Arriba (`ElbowUp`)** y **Codo Abajo (`ElbowDown`)**.
3. **Validación estricta y excepciones personalizadas:** Control de objetivos fuera de alcance (`TargetOutOfReachException`), singularidades mecánicas (`MechanicalSingularityException`) y topes físicos (`JointLimitExceededException`).
4. **Planificador de trayectorias (*Waypoints*) y persistencia XML:** Tabla `DataGridView`, interpolación suave animada con `Timer` y guardado/carga en `.xml`.

## Estructura del Proyecto y Roles del Equipo
- **Roshel — Diseño Visual (UI):** `Form1.Designer.cs`, `BuildUi()` en `Form1.cs` y controles del panel inferior en `Form1.Waypoints.cs`.
- **Eduardo — Modelado Físico y Seguridad:** Carpetas `Models/` (6 archivos) y `Exceptions/` (4 archivos).
- **Diego — Motor Cinemático, `GDI+`, Trayectorias XML e Integración:** Carpetas `Kinematics/`, `Rendering/`, `Planning/` y lógica de eventos en `Form1.cs` / `Form1.Waypoints.cs`.
- **Rutina de demostración incluida:** `Ejemplos/rutina_automotriz_compleja.xml` (16 *waypoints* simulando una celda automotriz *pick-and-place* + soldadura + inspección).

## Cómo ejecutar en Visual Studio
1. Clonar el repositorio en tu laptop Windows.
2. Abrir `SimuladorBrazoRRR.slnx` (en Visual Studio 2022 17.10+ / Visual Studio 2026) o abrir directamente `SimuladorBrazoRRR\SimuladorBrazoRRR.csproj`.
3. Verificar que esté instalado **.NET Framework 4.7.2 Developer Pack** (incluido con la carga de trabajo *Desarrollo de escritorio de .NET*).
4. Presionar **`F5`** para compilar y ejecutar.
5. Para probar la rutina industrial completa, hacer clic en **`Cargar XML`**, seleccionar `Ejemplos\rutina_automotriz_compleja.xml` y pulsar **`▶ Reproducir`**.
