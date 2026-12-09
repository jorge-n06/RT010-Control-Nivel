# Guía de Captura Experimental en GUNT RT0X0 (`RT0X0.exe`)

Los datos base reales del banco **GUNT RT 010** tomados por Sebastián Aldana ya están integrados en `../25-08-2026/25-08-2026/` (formato `.dat`, columnas `t`, `R`, `Y`, `U`, `Z`, muestreo $T_s = 0.20\text{ s}$, nivel en **cm** de `0` a `30 cm`, bomba `U` y válvula `Z` en **%**). Si requieres registrar ensayos adicionales en `RT0X0.exe` (en simulación o banco físico), sigue esta guía.

---

## 1. Convenciones de Columnas Soportadas

El cargador `load_gunt_rt0x0.m` reconoce automáticamente:
1. **Convención estándar del laboratorio (`t`, `R`, `Y`, `U`, `Z`):**
   - `t`: tiempo (`s`)
   - `R`: referencia / *setpoint* (`cm`)
   - `Y`: nivel medido del tanque (`cm`)
   - `U`: señal de control de bomba (`0–100%`)
   - `Z`: apertura de válvula proporcional de salida (`0–100%`)
2. **Convención alemana DIN 19226 de GUNT (`Zeit`, `w`, `x`, `y`, `z`):**
   - `Zeit`: tiempo (`s`)
   - `w`: referencia (`cm` o `mm` si la cabecera indica `[mm]`)
   - `x`: nivel medido (`cm` o `mm`)
   - `y`: variable manipulada / bomba (`0–100%`)
   - `z`: variable perturbadora / válvula (`0–100%`)

---

## 2. Protocolo Recomendado para Ensayos Nuevos

Para complementar puntos de operación en lazo abierto o cerrado con válvula fija en **$Z = 50\%$**:

| Archivo sugerido | Punto de operación | Secuencia recomendada | Duración |
| :--- | :--- | :--- | :--- |
| `op1_bajo.csv` | Nivel bajo ($\sim 5\text{ cm}$) | Fijar $Z = 50\%$, estabilizar en $Y_0 \approx 5\text{ cm}$ y aplicar escalón de $+4\%$ en bomba (o en $R$). | ~250 s |
| `op2_nominal.csv` | Nivel nominal ($\sim 9\text{ cm}$) | Fijar $Z = 50\%$, estabilizar en $Y_0 \approx 9\text{ cm}$ y aplicar escalón de $+4\%$. | ~250 s |
| `op3_alto.csv` | Nivel alto ($\sim 13\text{ cm}$) | Fijar $Z = 50\%$, estabilizar en $Y_0 \approx 13\text{ cm}$ y aplicar escalón de $+4\%$. | ~250 s |
| `validacion_multiescalon.csv` | Rango amplio + válvula | Múltiples escalones en $R$ ($5\text{–}15\text{ cm}$) y en $Z$ ($0\text{–}90\%$). | ~340–500 s |

Guarda cualquier nuevo registro exportado (`.dat`, `.csv` o `.txt`, con delimitador `\t`, `;` o `,` y decimales con `.` o `,`) en `data/raw/gunt_rt0x0/` y cárgalo directamente con `load_gunt_rt0x0(ruta, 0.2)`.
