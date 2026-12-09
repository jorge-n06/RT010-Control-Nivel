# Guía de Comunicación Directa MATLAB ↔ GUNT RT 010 (LabJack U12)

Esta guía documenta la interfaz de tiempo real desarrollada para leer sensores y enviar comandos de control directamente desde **MATLAB R2026b (64-bit)** hacia el hardware **LabJack U12** integrado en la planta **GUNT RT 010**, sin depender del controlador interno de `RT0X0.exe`.

---

## 1. Arquitectura Puente (64-bit MATLAB ↔ 32-bit `ljackuw.dll`)

La librería oficial de LabJack U12 instalada en el equipo (`C:\Program Files (x86)\GUNT\RT0X0\data\ljackuw.dll`) es de **32 bits (`x86`)**, por lo que MATLAB de 64 bits no puede cargarla directamente con `loadlibrary`. Para resolverlo de forma nativa y estable:

1. **[`u12_bridge.exe`](../src/hardware/u12_bridge/u12_bridge.cs)** *(ejecutable `.NET x86` compilado con `csc.exe`)*: carga directamente la DLL oficial `ljackuw.dll` y expone un canal privado por tubería estándar (`PING`, `INFO`, `SCAN`, `READ`, `WRITE`, `ZERO`, `QUIT`).
2. **[`GuntRT010Hardware.m`](../src/hardware/GuntRT010Hardware.m)**: clase MATLAB que gestiona el puente, verifica si `RT0X0.exe` está abierto y aplica las protecciones de seguridad.
3. **[`rt010_hw_config.m`](../src/hardware/rt010_hw_config.m)**: configuración de canales (`AI0` nivel, `AO0` bomba, `AO1` válvula), límites de voltaje `[0, 5] V`, techo de nivel seguro (`24.0 cm`) y carga automática de calibración.

### Protecciones de Seguridad Integradas
- **Bloqueo anti-conflicto:** Si `RT0X0.exe` está abierto, MATLAB impide abrir una sesión de escritura sobre `AO0`/`AO1`.
- **Saturación estricta:** Cualquier comando se recorta a `0–100%` y `[0.0, 5.0] V`.
- **Apagado automático (*Failsafe* + *Watchdog*):** Si el script termina, se interrumpe con `Ctrl+C`, MATLAB se cierra o pasan más de 5 s sin comandos, `u12_bridge.exe` pone automáticamente `AO0 = 0 V` y `AO1 = 0 V`.
- **Interlock por nivel alto:** Si la lectura supera `H_safe_max_cm = 24.0 cm`, el lazo corta la bomba (`0%`) y abre la válvula (`100%`).

---

## 2. Interfaz Gráfica en Tiempo Real (Recomendado)

Para ajustar en vivo **`Kp`, `Ki`, `Kd`, `Tf`, `Ge`, `Gde`, `Gu`, `Kc`**, cambiar la consigna `R`, abrir/cerrar la válvula `Z` o pasar a modo manual con un clic:

```matlab
cd('c:\Users\USUARIO\Desktop\EPI\proyecto_control_nivel');
addpath(genpath(pwd));
app = launch_rt010_panel();
```

* En **Planta / Destino** puedes elegir **`Simulador Planta Identificada`** (para probar cambios antes de ir al banco) o **`Planta Real (GUNT RT 010)`** (requiere cerrar `RT0X0.exe` primero).
* Incluye botones de un clic para cargar **`PID-PSO Óptimo`** y **`FIS-PSO Óptimo`** (Fase 2), indicador animado del tanque, botón **PARO EMERGENCIA (0 V)**, botón **Drenar (U=0%, Z=100%)** y guardado directo en `.dat`/`.mat`.

---

## 3. Pasos de Operación por Consola (Alternativa por Scripts)

### Paso 1: Diagnóstico en Solo Lectura (seguro en todo momento)
```matlab
cd('c:/Users/USUARIO/Desktop/EPI/proyecto_control_nivel');
addpath(genpath(pwd));
diag = run_rt010_diagnostico();
```

### Paso 2: Calibración de Canales y Recta Voltios $\rightarrow$ Centímetros (una sola vez)
1. **Cierre completamente la aplicación `RT0X0.exe`.**
2. Verifique que hay agua en el depósito inferior y el sensor conectado.
3. Ejecute en MATLAB y siga las instrucciones en pantalla:
   ```matlab
   cal = run_rt010_calibracion();
   ```
   Esto confirmará si `AO0` es bomba y `AO1` es válvula, y guardará la calibración de 2 puntos en `config/rt010_hw_calibration.mat`.

### Paso 3: Enviar Controlador PID o Difuso Mamdani desde MATLAB en Tiempo Real
Con `RT0X0.exe` cerrado y la planta calibrada:

* **Ejemplo con PID discreto (parámetros desde MATLAB):**
  ```matlab
  r_perfil = @(t) 8.0 + 4.0*(t >= 40) - 2.0*(t >= 90);
  z_perfil = @(t) 50.0 + 20.0*(t >= 70);

  log_pid = run_rt010_control_realtime( ...
      'Mode', 'PID', ...
      'Kp', 8.0, 'Ki', 0.25, 'Kd', 2.0, 'Tf', 0.4, ...
      'Duration_s', 140, 'Ts', 0.2, ...
      'SetpointProfile', r_perfil, ...
      'ValveProfile', z_perfil, ...
      'LogTag', 'ensayo_pid_real');
  ```

* **Ejemplo con Controlador Difuso Mamdani incremental:**
  ```matlab
  log_fis = run_rt010_control_realtime( ...
      'Mode', 'FIS', ...
      'FIS', 'data/results/fase1_fis_nominal.fis', ...
      'Ge', 1/6, 'Gde', 1/1.5, 'Gu', 12.0, 'Tf', 0.4, ...
      'Duration_s', 140, 'Ts', 0.2, ...
      'SetpointProfile', r_perfil, ...
      'ValveProfile', z_perfil, ...
      'LogTag', 'ensayo_fis_real');
  ```

Los archivos registrados se guardan automáticamente en `data/raw/gunt_rt0x0/` con formato `.dat` compatible con `load_gunt_rt0x0.m` y en `.mat`.
