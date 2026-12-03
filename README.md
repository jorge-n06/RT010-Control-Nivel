# Sistema de Control de Nivel RT010 (PID y Difuso Mamdani con MOPSO)

## 1. Reglas Obligatorias de Trabajo en GitHub
1. **Prohibido subir cambios directo a `main`:** Todo el desarrollo se integra en la rama `develop`.
2. **Cada subgrupo trabaja en su propia rama:**
   - `feature/planta` -> Integrante 1 (Modelo de planta y lazo abierto)
   - `feature/pid-mopso` -> Integrantes 2 y 3 (Control PID + Motor MOPSO)
   - `feature/fuzzy-mopso` -> Integrantes 4 y 5 (Control Mamdani + Sintonización MOPSO)
3. **Regla de archivos binarios (`.mlapp` y `.slx`):** Git NO puede fusionar estos archivos si dos personas los editan al mismo tiempo. Solo el integrador asignado modifica `ui/RT010_App.mlapp`. Los demás entregan funciones `.m` probadas.
4. **Antes de empezar a programar cada día:** Hacer `Pull` desde `develop` a tu rama.

## 2. Arquitectura y Contratos de Funciones (NO cambiar nombres ni entradas/salidas)
- `+planta/simularPlanta.m`: Función única que evalúa la planta para cualquier controlador.
- `+mopso/ejecutarMOPSO.m`: Motor multiobjetivo genérico compartido entre PID y Mamdani.
- `+pid/controladorPID.m` y `+pid/costoPID_MOPSO.m`: Lógica P, PI, PD, PID y su función de costo.
- `+fuzzy/gestorMamdani.m`, `+fuzzy/parametrizarFIS.m` y `+fuzzy/costoMamdani_MOPSO.m`: Importación/exportación de `.fis` Mamdani y optimización MOPSO.
