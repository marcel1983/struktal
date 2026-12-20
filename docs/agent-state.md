# Estado del agente (para retomar sin el contexto de la conversación)

Actualizado: 2026-12-20. Guía de origen: `GUIA_AGENTE_MOTOR_FEM_RUST_COMPATIBILIDAD_SAP2000.md` v1 (subida por el usuario, no incluida en el repo).

## Repositorio

- Remoto público: https://github.com/marcel1983/struktal. Licencia AGPL-3.0-only desde el 2026-11-13, antes GPL-3.0 (decisión 0026); no se ha incorporado código de otros motores. Esquema de modelo v18 (v1 a v17 se migran; integra las ramas previas, añade rótulas plásticas concentradas y pushover, los modos de control no lineal por desplazamiento y longitud de arco con `Bilinear.hardening` negativo para ablandamiento lineal, el pandeo lineal `Buckling` y la geometría corotacional con P-Delta en fibras). SHA: ver `git log -1`.
- Toolchain: rustc/cargo 1.97.0. Plataformas probadas: Linux x86_64 y Windows 10 x86_64 (MSVC); benchmarks solo en Linux.
- Proyecto anterior del usuario, fuente de lo que se porta: PAS (fuera del repo). Portar con casos analíticos propios, sin archivos de SAP2000 ni afirmar como verificado lo que PAS afirma; ver decisiones 0010 y 0011.

## Plan de lo que queda

- `docs/plan-opensees.md`: única hoja de ruta, con el estado por familia F03–F20/F01–F02 y los criterios de aceptación (decisión 0030).
- `docs/plan-no-lineal.md`: detalle del plan no lineal (decisiones 0027–0032 y 0046–0048).
- `docs/task-queue.md`: única cola de tareas: tabla activa del plan OpenSees y detalle por familia F03–F20/F01–F02; decisiones de las ramas integradas renumeradas (0034–0048).

## Entregas

| Paquete | Estado | Evidencia |
|---|---|---|
| P00 | Parcial. Perfil, inventario (126 req.), convenciones, matrices S2K/API, tolerancias, formato de casos y comparador creados. **SAP2000 ya se ha ejecutado** (campaña del 2026-11-15, 11 casos); falta el build exacto — que **no se define por ahora** —, congelar el inventario y la instalación permanente. | `spec/`, `verification/`, decisión 0004 |
| P01 | Hecho para el subconjunto: modelo serializable, validación todo-o-nada, rechazo de esquema futuro, CLI (`validate`, `solve`, `capabilities`, `verify`, `compare`), manifiesto y estados por caso. Migración: v1 a v18. | `struktal-core`, `struktal-cli`, tests |
| P02 | Parcial. Tripletas→CSC determinista; backends `faer-sparse-ldlt` (por defecto: LDLT con AMD/supernodal para SPD y LU disperso con COLAMD, pivoteo parcial por filas y equilibrado para indefinidas/no simétricas) y `skyline-ldlt` (referencia: LDLT de perfil RCM para SPD y LU denso de referencia con pivoteo parcial para el resto) tras el mismo contrato; residuo; presupuesto de memoria antes de reservar; espacio nulo verificado con cotas y hueco espectral (F08-007). Falta: ensamblaje simbólico reutilizable y MUMPS opcional para inercia/rendimiento; sin inercia en LU. | `struktal-math`, decisiones 0002, 0005, 0006 y 0046 |
| P03 | Parcial: subdivisión de barras con procedencia (decisión 0015) y mallado de áreas para el análisis (decisión 0038). | `struktal-analysis/src/mesh.rs`, V-MESH-* |
| P04 | Parcial. Barra 3D Timoshenko/Euler–Bernoulli (As2, As3; decisión 0007), sección general, cargas nodales/uniformes/trapezoidales/puntuales/momentos en vano/peso propio con fuerzas de empotramiento exactas (decisión 0014), suma lineal. Falta: secciones paramétricas (y As automático) y variables, cargas térmicas, envolventes. | `struktal-elements`, `struktal-analysis`, V-LIN-001..005, V-TRAP-*, V-MOM-* |
| P05 | Parcial: liberaciones y fijación parcial (decisión 0008); offsets rígidos vectoriales (decisión 0010); diafragma, body y equal por eliminación exacta (decisión 0011); resortes de nudo y asientos (decisión 0012); barras T/C (decisión 0031); barras «solo carga» sin rigidez ni masa (decisión 0042). Falta: puntos cardinales y zonas rígidas por factor, restricciones locales y weld, ejes locales de nudo. | `release.rs`, `frame3d::offset_transformation`, `struktal-analysis/src/constraints.rs`, V-REL-*, V-OFF-*, V-DIA-*, V-BODY-*, V-EQ-*, V-SPR-*, V-SET-*, V-NULL-001, V-MECH-012 |
| P06 (láminas) | Parcial: lámina de 4 nudos, membrana QM6, placa MITC4 y taladro Hughes-Brezzi (decisión 0019); lámina de 3 nudos con membrana constante y placa MITC3 (decisión 0021); cargas uniformes y esfuerzos; secciones laminadas con A y D sin acoplamiento b (decisión 0039); mallado de áreas (decisión 0038); elementos planos y axisimétricos con 2 GDL/nudo (decisiones 0040 y 0041). Núcleo de sólido de 8 nudos sin ensamblar. Láminas alabeadas rechazadas por el 30 % de flexibilidad de la viga torcida (decisión 0043). | `shell4.rs`, `shell3.rs`, `plane.rs`, `axisym.rs`, `solid.rs`, `areas.rs`, V-SHELL-*, V-TRI-*, V-PLANE-001, V-AXI-001/002, V-MECH-009/010 |
| Dinámica | Parcial: masas, fuente de masa, modos y espectro (decisiones 0020 y 0022); carga sísmica por coeficiente de usuario con W de nudos libres en la dirección y excentricidad accidental por diafragmas (decisiones 0024 y 0044). Falta: masa faltante, combinación direccional, historia en el tiempo, coeficientes de norma y excentricidad en espectros. | `eigen.rs`, `dynamics.rs`, V-MOD-*, V-SPEC-*, V-MASS-*, V-SEIS-001..005 |
| Resto de P07–P16 | No iniciados, salvo lector S2K de P13, con malla de áreas, fuente de masa, modos, espectros, sismo por coeficiente, secciones sin rigidez como barras solo carga y casos no representables rechazados (decisiones 0018, 0021, 0022, 0034, 0042 y 0044). | `spec/features.csv` |
| No lineal | Parcial: plan de 8 fases en `docs/plan-no-lineal.md`; fase 1 hecha (P-Delta en barras, F08-005, decisión 0028) y fase 2 parcial (materiales `Bilinear`/`ElasticPerfectlyPlastic` con endurecimiento o ablandamiento lineal, barra Euler–Bernoulli, Newton con pasos de carga, decisión 0029; ley asimétrica OOFEM `isoasymm1d`, decisión 0032; control por desplazamiento y longitud de arco CALM con backend indefinido/no simétrico, decisión 0046; pandeo lineal elástico de barras por autovalores de carga con `LoadCase::Buckling`, decisión 0047; grandes desplazamientos corotacionales y P-Delta con fibras, decisión 0048), además de barras solo tracción/compresión (decisión 0031, PyNiteFEA) y pushover adaptativo con rótulas plásticas concentradas P-M-M (decisión 0045, PyNiteFEA). Casos V-PD-001/002, V-NL-001/002, V-TC-001, V-MAT-001, V-ZERO-001, V-PUSH-001, V-CTRL-001/002, V-BUCK-001/002, V-CORO-001/002/003 y comparación con OpenSees en `docs/comparativa-no-lineal.md`. Faltan hormigón/histéresis, enlaces no lineales, P-Delta en láminas, imperfecciones/post-pandeo, historia temporal, láminas/sólidos no lineales, etapas y análisis avanzados. No iguala el alcance no lineal de OpenSees. | `linear_static.rs`, `corotational.rs`, `frame3d.rs`, `fibers.rs`, `plasticity.rs`, `docs/plan-no-lineal.md` |

## Último resultado de pruebas (ejecutado)

- `cargo fmt --all -- --check`: OK.
- `cargo clippy --workspace --all-targets --locked -- -D warnings`: OK.
- `cargo test --workspace --locked`: 288 pruebas, 0 fallos. `cargo test -p struktal-math --no-default-features` (solo skyline): 26, 0 fallos.
- `struktal verify --backend {faer,skyline} verification/cases/*/case.json`: 89/89 `pass` con ambos; todos `oracle_pending` para SAP2000.
- `tools/check_cases.py`: 0 diferencias tras regenerar y conservar los redondeos conocidos.
- `tools/compare_engines.py`: comparación opcional con OpenSeesPy, PyNite, CalculiX y Frame3DD (decisiones 0013 y 0035–0037). Con OpenSeesPy 3.8.0.0 se añadieron `DisplacementControl` (con `-initial` para tangentes perfectamente plásticas) y `ArcLength` (con `alpha = psi ||f_ref||`): V-CTRL-001 y V-CTRL-002 dan `match` (23 valores cada uno; peor 1,2e-10 y 1,7e-7 de la tolerancia), usando serie temporal lineal para escalar las cargas. Con PyNiteFEA 3.3.0 se añadió `Pushover` y `sections[].plastic`: V-PUSH-001 da `match` en 19 valores (peor 6,4e-10 de la tolerancia, factor de carga); los casos con materiales no lineales son `n/a` en PyNite. En esta máquina se ejecutó CalculiX sobre V-SHELL-001 (DIFF esperado y documentado), V-SHELL-002 (`match`), V-SHELL-006 (`n/a`) y V-PLANE-001 (DIFF esperado de lámina frente a plano). La suite no lineal previa con OpenSeesPy 3.8 dio 68 `match`, 7 `FORM-DIFF`, 2 `DIFF` (V-TRI-001), 7 `ONLY-ST`, 7 `both-stop`, 16 `n/a`; V-PD-001 LIN `match`, PD `FORM-DIFF`; V-PD-002 PD `ONLY-ST`; V-NL-001/002 `match`; V-TC-001 con PyNiteFEA (`match` exacto) y V-MAT-001 verificado con fórmula/bisección; en la tarea 8, `V-CORO-001` da `match` con OpenSees `Corotational`, `V-CORO-002` `FORM-DIFF` con OpenSees `PDelta` + fibra y `V-CORO-003` `ENG-FAIL` porque OpenSees no converge al entrar en fluencia.
- `docs/oracle-coverage.md`: matriz de casos frente a OpenSees (MITC4 y DKGQ), CalculiX y Frame3DD; se amplía con `tools/compare_engines.py`.
- Benchmarks: `docs/benchmarks.md`.
- Áreas planas (F03-005b, decisión 0040): `AreaBehavior::Plane`, 2 GDL/nudo, validación y `held_joints`; resultados `F11 = σ·t`. Caso `V-PLANE-001`.
- Áreas axisimétricas (F03-005c, decisiones 0041 y 0040): `AreaBehavior::Axisymmetric` y `LoadDirection::Centrifugal`; `axisym.rs` con peso `2π r` y `εθ = u/r`; resultados `[σr, σz, τrz, σθ]`; resultantes globales excluyen sus nudos. Casos `V-AXI-001` (Lamé) y `V-AXI-002` (disco).
- Núcleo de sólido (F03-006, T-005): `solid.rs`, hexaedro de 8 nudos con `D` 3D y 2×2×2 Gauss; 6 tests propios; falta ensamblaje, validación y casos `V-SOL-*`.
- Lámina laminada (decisión 0039, F03-004): `area_sections[].layers`, `laminate.rs` con `A`, `B` y `D`; `b ≠ 0` rechazado; `V-SHELL-006`.
- Mallado de áreas (decisión 0038, F03-008): `Area.auto_mesh {m, n}`, nudos compartidos y carga repartida; falta caso formal y contraste SAP2000.
- Barras solo carga (decisión 0042, F01-014): `frames[].load_only` sin rigidez ni masa, con fuerzas de empotramiento; secciones S2K con los seis modificadores de rigidez a 0; sin liberaciones, offsets ni estaciones. Casos `V-NULL-001` y `V-MECH-012`.
- Sismo automático (decisión 0044, F06-010): `W` suma solo masas de nudos libres en la dirección; `eccentricity` reparte `MZ = ∓e B F` en cada diafragma horizontal; lector S2K lee `PercentEcc` y rechaza `EccOverride`; funciones de norma tabuladas se leen como curva dada; `AREA AUTO MESH` y `AREA EDGE CONSTRAINT` se validan. Casos `V-SEIS-001..005`.
- Rótulas plásticas concentradas y pushover adaptativo (decisión 0045, F12-002/F12-005): `sections[].plastic` (`yield_stress`, `z22`, `z33`), `LoadCase::Pushover` (`preload`, `push`, `steps`, `max_iterations`, `mechanism_tol`), superficie `SteelSection.Phi/G` de PyNiteFEA, reducción plástica `km` sin rigidez residual y pasos adaptativos con `_yield_fraction`; `results_schema_version = 4` añade `CaseResult.pushover` y `verify` admite sus consultas. V-PUSH-001 (voladizo P-M) verifica el factor de colapso y el estado final; PyNiteFEA coincide (`match`). Sin P-Delta en pushover, sin control por desplazamiento/arco en el `Pushover` concentrado (sí en `NonlinearStatic`, decisión 0046) y sin áreas/fibras/T-C/liberaciones/offsets/load_only.
- Control por desplazamiento y arco y backend indefinido/no simétrico (decisión 0046, F1/F08-004): `NonlinearControl` en `NonlinearStatic` (esquema v16) con `Load`, `Displacement {joint, component, target}` y `ArcLength {psi, step_length, initial_step_length, min_step_length, required_iterations, max_restarts}`; Newton completo sobre sistemas aumentados, predictor/correcciones CALM, reinicios y adaptación de longitud como OOFEM; `faer` LU disperso y `skyline` LU denso de referencia para `SymmetricIndefinite`/`GeneralUnsymmetric` con presupuesto y detección de singularidad; `Bilinear.hardening` admite `(-1,1)` (negativo = ablandamiento lineal). `results_schema_version = 5` añade `control`, `load_factor`, `controlled_displacement` y `final_step_length` a `NonlinearResult` y `verify` añade sus consultas. Casos V-CTRL-001 (meseta elastoplástica con control por desplazamiento) y V-CTRL-002 (punto límite de ablandamiento con arco), ambos `pass` con los dos backends y `match` con OpenSeesPy 3.8. Sin control en P-Delta ni en `Pushover` concentrado, sin búsqueda de línea/variantes de Newton/HPC, sin inercia en LU.
- Pandeo lineal (decisión 0047, F08-006): `LoadCase::Buckling { loads, modes, tolerance }` (esquema v17); solución lineal de referencia, matriz de tensión inicial `G = -K_g(N_ref)` de barras y autovalores positivos de `K φ = λ G φ` mediante iteración de subespacio en `struktal_math::eigen::buckling_modes`; `results_schema_version = 6` añade `CaseResult.buckling` y `verify` añade `buckling_load_factor`. V-BUCK-001 (columna de Euler en dos planos) y V-BUCK-002 (pórtico contra funciones de estabilidad continuas) pasan con ambos backends; oráculos externos `n/a` y `oracle_pending` SAP2000. Sin áreas, liberaciones, barras T/C ni asientos impuestos; sin post-pandeo ni imperfecciones.
- Grandes desplazamientos corotacionales y P-Delta con fibras (decisión 0048, F12-004): `GeometricNonlinearity::Corotational` (esquema v18, resultados v7) y P-Delta con secciones de fibra y pasos de carga; cinemática corotacional 3D con tríada media nodal, fuerza `Jᵀ f_local` y tangente consistente por números duales de segundo orden en `crates/struktal-elements/src/corotational.rs`; Newton con recorte adaptativo de pasos y estados de fibra confirmados por paso aceptado; `Bilinear` devuelve la tangente plástica en el borde de fluencia. V-CORO-001 (gran giro elástico contra arco circular), V-CORO-002 (P-Delta con fibra contra funciones de estabilidad exactas) y V-CORO-003 (fibra elastoplástica corotacional contra suma independiente de fibras) pasan con ambos backends. Sin áreas/láminas/sólidos, liberaciones, offsets, load_only, T/C, asientos, cargas de vano/peso propio ni control no lineal en corotacional; sin P-Delta en láminas ni en pushover concentrado; sin S2K no lineal; `oracle_pending` SAP2000.
- Campaña de contraste con SAP2000 (2026-11-15): 11 casos estáticos de 3 modelos, 276 valores, 0 diferencias; constancia en `verification/oracle/2026-11-15-campana-sap2000.md`; levanta el bloqueo de signos (decisión 0003) en estático lineal; el build exacto **no se define por ahora**.
- Importador S2K (decisión 0034): un caso de carga que no puede representar se rechaza y no se escribe modelo; `--allow-partial` conserva el comportamiento anterior. `tools/diff_s2k_import.py` comprueba la huella física del S2K (geometría, longitud, área, resultantes) sin motor intermedio; `tools/run_sap2000_campaign.py` y `tools/check_contrast_lot.py` quedan para el equipo con licencia.
- `tools/oracles/opensees_runner.py`: `STRUKTAL_OPENSEES_SHELL=dkgq` cambia la familia de lámina a ShellDKGQ/ShellDKGT (decisión 0036), solo diagnóstico. `tools/oracles/frame3dd_runner.py` (decisión 0037) y `tools/oracles/calculix_runner.py` (decisión 0035) son segunda opinión de barras y láminas.

## Contrastes con archivos reales del usuario (2026-11-27, fuera del repo)

Los archivos y resultados quedan fuera del repo (decisión 0018); no cambian ningún requisito a `verified_sap`.

- **Edificios EDF, EDF2, EDF3 y EDF4.** Importados sin modificarlos; reacciones basales del sismo por coeficiente coinciden con SAP2000, con 78 393,0 kgf de cortante y torsores −330 152,4, −325 864,4 y −12 864,0 kgf·m. Para eso hizo falta la regla de W de la decisión 0044; con la anterior (0024) el cortante salía un 1,46 % alto.
- **Ejemplo 2-012a.** U3 a un 0,18 %; el patch test es exacto. **Ejemplos 2-001 y 2-004**, gruesos y delgados, en la decisión 0034.
- **Espectro sin excentricidad.** Coincide. Con excentricidad, la forma está identificada, un torsor estático por diafragma sumado en valor absoluto con desajuste del 0,13 %; el tamaño encaja en Y, pero en X hace falta un ancho efectivo de 22,9 m no explicado. No se implementa sin el manual (decisión 0044).
- **Láminas alabeadas.** Siguen rechazadas (decisión 0043); el usuario revisará cómo lo resuelve PAS.

## Decisiones pendientes

1. Búsqueda de línea, variantes de Newton y criterios de convergencia por fuerza/desplazamiento/energía en la estática no lineal; MUMPS opcional (FFI) para inercia exacta y rendimiento en LU de gran tamaño (faer LBLᵀ intranodal descartado). Los sistemas indefinidos y el control por desplazamiento/arco ya están cubiertos con faer LU y skyline de referencia (decisión 0046).
2. Convención de signos de salida compatible con SAP2000: la de `V2/V3/M2/M3` de acciones quedó verificada en estático lineal (2026-11-15); falta la convención de salida de resultados y el resto de casos.
3. Alcance del catálogo de materiales no lineales y de resultados de estado (fase 2 del plan no lineal; faltan hormigón, histéresis y secciones mixtas).
4. Acoplamiento `b ≠ 0` de láminas laminadas, caso formal de mallado de áreas y mapeo de áreas planas/axisimétricas en el importador S2K.
5. Láminas alabeadas: taladro G/1000 con rechazo (actual) o membrana tipo Allman; espera la revisión de PAS por el usuario (decisión 0043).
6. Excentricidad accidental en espectros: requiere el manual (decisión 0044).

## Siguiente paso concreto

1. **Bucle de tareas (`docs/task-queue.md`):** siguiente tarea 9, materiales de hormigón, histéresis y daño (F12-001, OOFEM `ConcreteMaterials/`, `mazarsmodel.C`); después 10, 11, 12, 13, 14 y 15.
2. Completar ensamblaje, validación y casos del sólido de 8 nudos (T-006/T-007 de `docs/task-queue.md`).
3. Contraste con SAP2000 de `ejemplo_lineal` y `ejemplo_combos_lineal` (decisión 0024): falta modos, fuente de masa y sismo automático; la campaña estática de 11 casos ya está hecha.
4. Lo demás que bloquea modelos locales: cargas proyectadas, temperatura, ejes locales de nudo, I23 real, links.

## Comandos de reproducción

```bash
cargo test --workspace
cargo run -q -p struktal-cli -- verify verification/cases/*/case.json                    # faer
cargo run -q -p struktal-cli -- verify --backend skyline verification/cases/*/case.json
cargo build --release && python3 tools/bench.py /tmp/bench faer
python3 tools/gen_cases.py   # solo si se cambia un caso a propósito; revisar el diff de case.json
python3 tools/check_cases.py
```
