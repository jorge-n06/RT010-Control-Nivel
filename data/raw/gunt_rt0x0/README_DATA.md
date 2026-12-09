# Datos Crudos Adicionales de GUNT RT0X0 (`data/raw/gunt_rt0x0`)

Los datos reales principales de Sebastián Aldana residen en `../../../25-08-2026/25-08-2026/` (solo lectura) y son cargados directamente por `identify_foptd_and_nonlinear.m`.

Si exportas nuevas corridas desde `RT0X0.exe` (`.dat`, `.csv` o `.txt`), colócalas aquí siguiendo [docs/GUIA_CAPTURA_GUNT_RT0X0.md](../../docs/GUIA_CAPTURA_GUNT_RT0X0.md). Columnas soportadas:
- Estándar experimental: `t`, `R`, `Y`, `U`, `Z` (`Y` nivel en `cm`, `U` bomba en `%`, `Z` válvula en `%`).
- DIN 19226: `Zeit`, `w`, `x`, `y`, `z`.
