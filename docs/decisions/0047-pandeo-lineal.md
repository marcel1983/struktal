# 0047 — Pandeo lineal (autovalores de carga)

Fecha: 2026-12-20. Estado: aceptada.

## Origen

Tarea 7 de `docs/task-queue.md` (F08-006, F4 del plan OpenSees): pandeo lineal elástico de barras. Se toma como referencia OOFEM `src/sm/EngineeringModels/linearstability.C` (LGPL-2.1-or-later; atribución en `THIRD_PARTY_NOTICES.md`): solución lineal de referencia bajo las cargas del caso para obtener los axiles, ensamblaje de la matriz de tensión inicial y resolución del problema de autovalores generalizado. No se incorpora código de OOFEM ni de OpenSees; el resolvedor de autovalores se apoya en `struktal_math::eigen`.

## Modelo (esquema v17)

- Nuevo `LoadCase::Buckling { name, loads, modes, tolerance }`:
  - `loads`: patrones de carga de referencia (como en `LinearStatic`; no vacío).
  - `modes`: número de factores críticos positivos solicitados (`>= 1`).
  - `tolerance`: tolerancia relativa de convergencia de los autovalores (por defecto `1e-10`, finita y `> 0`).
- Validación: rechaza `modes = 0`, `tolerance` no finita o `<= 0`, `loads` vacío, patrones desconocidos, áreas (la rigidez geométrica es de barras), liberaciones de extremo, desplazamientos impuestos y combinaciones que referencien un caso de pandeo. Las barras solo tracción/compresión ya están restringidas a casos `NonlinearStatic` por la validación existente.
- Migración: un archivo anterior a v17 con un caso `Buckling` se rechaza con `NewerField`; los archivos v1–v16 sin ese caso migran sin cambios. Los campos de carga se convierten a SI como en los demás casos; `modes` y `tolerance` son adimensionales.
- Resultados (`results_schema_version = 6`): `CaseResult` añade `buckling: Option<BucklingResult>` con `modes` (`load_factor`, `residual`, `shape`), `iterations` y `converged`; `joints`, `frames` y `areas` contienen la solución lineal estática de referencia bajo las cargas del caso, con sus `checks` de residuo y equilibrio. `verify` admite `buckling_load_factor` (entidad = número de modo, 1-based). La forma modal se normaliza por la mayor traslación (o mayor giro si no hay traslación) y su signo es determinista.

## Cálculo

- **Solución de referencia:** se resuelve `K_e u_ref = f_ref` con la factorización SPD ya disponible (`faer` LDLT o `skyline`), incluyendo las restricciones cinemáticas por eliminación y las cargas nodales equivalentes de los casos lineales (incluidos patrones automáticos si los hay). La respuesta de referencia se reporta en el caso.
- **Axiles de referencia:** para cada barra se obtiene el axil medio `N_ref = (F_J,1 − F_I,1)/2` (tracción positiva) a partir de las fuerzas de extremo locales de la solución lineal, como en P-Delta (`axial_forces`).
- **Matriz de tensión inicial:** para cada barra se ensambla `G = -K_g(N_ref)` con la rigidez geométrica consistente de Hermite existente (`frame3d::geometric_stiffness`), transformada por los ejes locales/offsets y reducida con el mismo `DofMap` que `K_e`. Con compresión (`N_ref < 0`), `G` es positiva en los modos de flexión; las barras `load_only` no aportan. No se usa regularización.
- **Autovalores:** se resuelve `K_e φ = λ G φ` y se devuelven los `λ > 0` crecientes (equivalentes a `λ = 1/μ` con `μ` autovalores positivos de `K_e^{-1} G`). El método es iteración de subespacio con producto interno `K_e`: se aplica `T = K_e^{-1} G`, se ortonormaliza en `K_e`, se proyecta `Vᵀ G V`, se diagonaliza con Jacobi y se ordenan los `μ` descendentes. Los modos con `μ <= 0` o numéricamente nulos (tracción, axil o modos sin rigidez geométrica) no se cuentan. La convergencia relativa de los autovalores es `<= tolerance` y se comprueba el residuo `‖K_e φ − λ G φ‖/‖K_e φ‖` (objetivo `1e-8`); máximo 400 iteraciones. Si no hay ningún autovalor positivo, el caso termina en `error / indeterminate` con el motivo; si hay menos modos positivos que los pedidos, se devuelven los disponibles con un aviso en `messages`. Sin convergencia o con residuo alto, el caso termina en `error / numerical_non_convergence` o `error / indeterminate`.
- **Relación con OOFEM:** OOFEM resuelve `K y = w K_sigma y` con `K_sigma = -InitialStressMatrix`; nuestra `G` es la misma matriz de tensión inicial negada, de modo que `λ = w` es el factor de carga crítico sobre las cargas de referencia del caso.

## Verificación

- `V-BUCK-001`: columna vertical fija en la base y libre en punta (`L = 5 m`, `A = 0.01 m²`, `I33 = 1e-4 m⁴`, `I22 = 4e-4 m⁴`, `E = 200 GPa`) con carga axial de referencia `P_ref = 1 MN` y malla de 64 tramos. Los dos primeros factores críticos son las cargas de Euler en los planos débil y fuerte, `π² E I/(4L²)/P_ref`; se comprueban ambos, el acortamiento de referencia `UZ = -P_ref L/(E A)`, la reacción `FZ = P_ref` y el axil `P = -P_ref`. Error relativo de los factores ~7e-10 y ~5e-10.
- `V-BUCK-002`: pórtico de dos columnas empotradas en la base y viga rígidamente unida (`H = 4 m`, `B = 6 m`, `E = 200 GPa`, `A = 0.01 m²`, `I33 = 1e-4 m⁴`, `I22 = 2e-4 m⁴`, `J = 1e-4 m⁴`), cargas verticales iguales `P_ref = 1 MN` en los dos nudos superiores, grados fuera del plano restringidos y malla de 64 tramos por barra. La referencia independiente es el determinante exacto de rigidez tangente de viga-columna (funciones de estabilidad `s1..s4` con `φ = L√(P/EI)`, viga con `P = 0`, rigidez axial `EA/L` retenida) en el plano X-Z, cuya primera pérdida de definición positiva se obtiene por bisección en `tools/gen_cases.py`; `λ_cr = 8.247882873`, error relativo de Struktal ~2,5e-9. Se comprueban además el acortamiento de referencia y las reacciones.
- Ambos casos pasan con `faer` y `skyline`, con la tolerancia `linear-closed-form-v1` (rtol 1e-8).
- Pruebas unitarias: `struktal-math` (problema generalizado 2×2 en ambos backends, vectores K-ortonormales, residuo, ausencia de rigidez geométrica o solo tracción → `NoBuckling`), `struktal-core` (validación del esquema v17, parámetros inválidos, rechazo de áreas/liberaciones/asientos/combinaciones, migración) y `struktal-analysis` (columna de Euler con dos planos y ambos backends, tracción/axil nulo sin factor positivo).
- Comparación externa: `tools/oracles/common.py` marca `Buckling` como `n/a` para los motores externos del arnés (el runner de OpenSeesPy no traduce un problema de autovalores de pandeo; OpenSees, PyNite y los demás oráculos usados no ofrecen una traducción directa y fiel con los elementos actuales). La referencia es la solución cerrada de Euler y la formulación continua de estabilidad; `oracle_pending` frente a SAP2000.

## Límites

- Solo barras con rigidez elástica lineal: se admiten secciones de fibra usando su rigidez elástica derivada, pero las leyes no lineales y las rótulas plásticas no intervienen; sin áreas, láminas ni sólidos; sin liberaciones de extremo, barras T/C ni desplazamientos impuestos.
- Sin imperfecciones iniciales, post-pandeo, plasticidad, torsión no uniforme, cargas de seguimiento ni combinaciones de casos de pandeo.
- Sin importación S2K de casos `Buckling`; sin contraste con SAP2000.
