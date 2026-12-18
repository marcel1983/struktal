# 0031 — Barras solo tracción/compresión (PyNiteFEA) y base de OOFEM

Fecha: 2026-12-17. Estado: aceptada.

## PyNiteFEA para barras no lineales

Se porta a Rust, con atribución MIT en `THIRD_PARTY_NOTICES.md`, el algoritmo de barras solo tracción / solo compresión de PyNiteFEA 3.3.0 (`Analysis._first_order`, `Analysis._check_TC_convergence`, `Analysis._PDelta` y `Member3D` inactivo). Esquema v11: `frames[].tension_only` y `frames[].compression_only` (por defecto falsos, excluyentes). Los archivos anteriores a v11 con estos campos se rechazan.

- Validación: no se admiten ambos a la vez, ni liberación del axil P, ni secciones de fibra, ni casos `LinearStatic`/modales en un modelo con barras T/C (solo `NonlinearStatic` con `geometric: None` o `PDelta`).
- Cálculo: conjunto activo con tolerancia relativa `1e-9` de la mayor carga nodal. Una barra activa con axil del signo prohibido se desactiva; una inactiva se reactiva si su axil elástico de prueba desde los desplazamientos locales tiene el signo permitido. Se itera hasta que no hay cambios; si se agota `max_iterations`, `error / numerical_nonconvergence`. En `PDelta` se itera el conjunto activo por fuera y la rigidez geométrica por dentro. Una barra inactiva aporta rigidez nula y fuerzas nulas.
- Verificación: `V-TC-001` (tres barras paralelas: elástica, solo tracción y solo compresión; tracción y compresión) contra la fórmula cerrada; coincide exactamente con PyNiteFEA 3.3.0 (`compare_engines.py`, `match` en ambos casos). OpenSees no traduce estas barras: se compara con PyNite.
- Limitaciones: sin resortes de nudo T/C, sin combinaciones, sin materiales de fibra combinados; `oracle_pending` frente a SAP2000.

## Base de OOFEM para fases avanzadas

Se adopta OOFEM (LGPL-2.1-or-later) como base de referencia para las fases avanzadas de `docs/plan-opensees.md`: `src/sm/EngineeringModels/nlinearstatic.C` y `linearstability.C` para control no lineal y pandeo, `src/sm/Materials/` para leyes de hormigón/daño/plasticidad, `src/sm/Elements/Beams|Shells/` para elementos no lineales, `src/sm/EngineeringModels/nlineardynamic.C` y `src/tm/EngineeringModels/` para dinámica y transporte. **En este cambio no se copia código de OOFEM**; se deja la atribución y la licencia en `THIRD_PARTY_NOTICES.md`, y cada módulo que se porte conservará su aviso y se documentará en una decisión.
