# Estado del agente (para retomar sin el contexto de la conversación)

Actualizado: 2026-12-19. Guía de origen: `GUIA_AGENTE_MOTOR_FEM_RUST_COMPATIBILIDAD_SAP2000.md` v1 (subida por el usuario, no incluida en el repo).

## Repositorio

- Remoto público: https://github.com/marcel1983/struktal. Licencia AGPL-3.0-only desde el 2026-11-13, antes GPL-3.0 (decisión 0026); no se ha incorporado código de otros motores. Esquema de modelo v13 (v1 a v12 se migran). SHA: ver `git log -1`.
- Toolchain: rustc/cargo 1.97.0. Plataformas probadas: Linux x86_64 y Windows 10 x86_64 (MSVC); benchmarks solo en Linux.
- Proyecto anterior del usuario, fuente de lo que se porta: PAS (fuera del repo). Portar con casos analíticos propios, sin archivos de SAP2000 ni afirmar como verificado lo que PAS afirma; ver decisiones 0010 y 0011.

## Plan de lo que queda

- `docs/plan-opensees.md`: plan general para alcanzar a OpenSees (PyNiteFEA y OOFEM como bases), con fases F0–F8 y mapa de módulos.
- `docs/plan-no-lineal.md`: plan detallado no lineal, decisiones 0027–0032.
- `docs/task-queue.md`: única cola de tareas: tabla activa del plan OpenSees y detalle por familia F03–F20/F01–F02 integrado desde la rama de áreas planas/axisimétricas (referencias a decisiones renumeradas 0034–0041).
- `docs/plan-opensees.md`: única hoja de ruta, con el estado por familia y los criterios de aceptación; `docs/plan-no-lineal.md` conserva el detalle no lineal.

## Entregas

| Paquete | Estado | Evidencia |
|---|---|---|
| P00 | Parcial. Perfil, inventario (125 req.), convenciones, matrices S2K/API, tolerancias, formato de casos y comparador creados. **SAP2000 ya se ha ejecutado** (campaña del 2026-11-15, 11 casos); falta el build exacto — que **no se define por ahora** —, congelar el inventario y la instalación permanente. | `spec/`, `verification/`, decisión 0004 |
| P01 | Hecho para el subconjunto: modelo v1 serializable, validación todo-o-nada, rechazo de esquema futuro, CLI (`validate`, `solve`, `capabilities`, `verify`, `compare`), manifiesto y estados por caso. Migración: v1 a v12. | `struktal-core`, `struktal-cli`, tests |
| P02 | Parcial. Tripletas→CSC determinista; backends `faer-sparse-ldlt` (por defecto, AMD, supernodal) y `skyline-ldlt` (referencia) tras el mismo contrato; residuo; presupuesto de memoria antes de reservar; espacio nulo verificado con cotas y hueco espectral (F08-007). Falta: backend para indefinidas (MUMPS u otro), ensamblaje simbólico reutilizable. | `struktal-math`, decisiones 0002, 0005 y 0006 |
| P03 | Parcial: subdivisión de barras con procedencia (decisión 0015) y mallado de áreas para el análisis (decisión 0038). | `struktal-analysis/src/mesh.rs`, V-MESH-* |
| P04 | Parcial. Barra 3D Timoshenko/Euler–Bernoulli (As2, As3; decisión 0007), sección general, cargas nodales/uniformes/trapezoidales/puntuales/momentos en vano/peso propio con fuerzas de empotramiento exactas (decisión 0014), suma lineal. Falta: secciones paramétricas (y As automático) y variables, cargas térmicas, envolventes, importación S2K mínima. | `struktal-elements`, `struktal-analysis`, V-LIN-001..005, V-TRAP-*, V-MOM-* |
| P05 | Parcial: liberaciones y fijación parcial (decisión 0008); offsets rígidos vectoriales (decisión 0010); diafragma, body y equal por eliminación exacta (decisión 0011); resortes de nudo y asientos (decisión 0012); barras T/C (decisión 0031). Falta: puntos cardinales y zonas rígidas por factor, restricciones locales y weld, ejes locales de nudo, masas. | `release.rs`, `frame3d::offset_transformation`, `struktal-analysis/src/constraints.rs`, V-REL-*, V-OFF-*, V-DIA-*, V-BODY-*, V-EQ-*, V-SPR-*, V-SET-*, V-MECH-006..008 |
| P06 (láminas) | Parcial: lámina de 4 nudos, membrana QM6, placa MITC4 y taladro Hughes-Brezzi (decisión 0019); lámina de 3 nudos con membrana constante y placa MITC3 (decisión 0021); cargas uniformes y esfuerzos; secciones laminadas con A y D sin acoplamiento b (decisión 0039); mallado de áreas (decisión 0038); elementos planos y axisimétricos con 2 GDL/nudo (decisiones 0040 y 0041). Núcleo de sólido de 8 nudos sin ensamblar todavía. | `shell4.rs`, `shell3.rs`, `plane.rs`, `axisym.rs`, `solid.rs`, `areas.rs`, V-SHELL-*, V-TRI-*, V-PLANE-001, V-AXI-001/002, V-MECH-009, V-MECH-010 |
| Dinámica | Parcial: masas, fuente de masa, modos y espectro (decisiones 0020 y 0022); carga sísmica por coeficiente de usuario (decisión 0024). Falta: masa faltante, combinación direccional, historia en el tiempo, coeficientes de norma. | `eigen.rs`, `dynamics.rs`, V-MOD-*, V-SPEC-*, V-MASS-* |
| Resto de P07–P16 | No iniciados, salvo lector S2K de P13, con malla de áreas, fuente de masa, modos, espectros y casos no representables rechazados (decisiones 0018, 0021, 0022 y 0034). La numeración exacta depende de la guía, que no está en el repo. | `spec/features.csv` |
| No lineal | Parcial: plan de 8 fases en `docs/plan-no-lineal.md`; fase 1 hecha (P-Delta en barras, F08-005, decisión 0028) y fase 2 parcial (materiales `Bilinear`/`ElasticPerfectlyPlastic`, barra Euler–Bernoulli, Newton con pasos de carga, esquema v10, decisión 0029; ley asimétrica OOFEM `isoasymm1d`, decisión 0032), además de barras solo tracción/compresión (decisión 0031, PyNiteFEA). Casos V-PD-001/002, V-NL-001/002, V-TC-001, V-MAT-001, V-ZERO-001 y comparación con OpenSees en `docs/comparativa-no-lineal.md`. Faltan hormigón/histéresis, control por desplazamiento/arco, rótulas, enlaces no lineales, grandes desplazamientos y pandeo, historia temporal, láminas/sólidos no lineales, etapas y análisis avanzados. No iguala el alcance no lineal de OpenSees. | `linear_static.rs`, `frame3d.rs`, `fibers.rs`, `docs/plan-no-lineal.md` |

## Último resultado de pruebas (ejecutado)

- `cargo fmt --all -- --check`: OK.
- `cargo clippy --workspace --all-targets --locked -- -D warnings`: OK.
- `cargo test --workspace --locked`: 250 pruebas, 0 fallos (el detalle por crate está en el commit de integración). `cargo test -p struktal-math --no-default-features` (solo skyline): 24, 0 fallos.
- `struktal verify --backend {faer,skyline} verification/cases/*/case.json`: 77/77 `pass` con ambos; todos `oracle_pending` para SAP2000.
- `tools/compare_engines.py`: comparación opcional con OpenSeesPy, PyNite, CalculiX y Frame3DD (decisiones 0013, 0035–0037); con triángulos da DIFF en V-TRI-001, explicado en la decisión 0021. Benchmarks de los ejemplos de OpenSees: decisión 0023. Comparación no lineal con OpenSeesPy 3.8: `docs/comparativa-no-lineal.md`; suite completa 68 `match`, 7 `FORM-DIFF`, 2 `DIFF` (V-TRI-001), 7 `ONLY-ST`, 7 `both-stop`, 16 `n/a`. V-PD-001 LIN `match`, PD `FORM-DIFF`; V-PD-002 PD `ONLY-ST`; V-NL-001/002 (lineal y no lineal) `match`; V-TC-001 comparado con PyNiteFEA 3.3.0 (`match` exacto; OpenSees no lo traduce, `n/a`); V-MAT-001 (OOFEM isoasymm1d) `n/a` en OpenSees, verificado con fórmula/bisección; V-ZERO-001 `match`.
- `docs/oracle-coverage.md`: matriz de casos frente a OpenSees (MITC4 y DKGQ), CalculiX y Frame3DD; se regenera con `tools/compare_engines.py` cuando se amplía el banco.
- Benchmarks: docs/benchmarks.md.
- Áreas planas (F03-005b, decisión 0040): `AreaBehavior::Plane`, 2 GDL/nudo, validación y `held_joints` (normal y rotaciones sujetas); resultados `F11 = σ·t`. Caso `V-PLANE-001`.
- Áreas axisimétricas (F03-005c, decisiones 0041 y 0040, esquema v13): `AreaBehavior::Axisymmetric` y `LoadDirection::Centrifugal`; `axisym.rs` con peso `2π r` y `εθ = u/r`; resultados `[σr, σz, τrz, σθ]`; resultantes globales excluyen sus nudos. Casos `V-AXI-001` (Lamé) y `V-AXI-002` (disco).
- Núcleo de sólido (F03-006, T-005): `solid.rs`, hexaedro de 8 nudos con `D` 3D y 2×2×2 Gauss; 6 tests propios; falta ensamblaje, validación y casos `V-SOL-*`.
- Lámina laminada (decisión 0039, F03-004): `area_sections[].layers`, `laminate.rs` con `A`, `B` y `D`; `b ≠ 0` rechazado; `V-SHELL-006`.
- Mallado de áreas (decisión 0038, F03-008): `Area.auto_mesh {m, n}`, nudos compartidos y carga repartida; falta caso formal y contraste SAP2000.
- Campaña de contraste con SAP2000 (2026-11-15): 11 casos estáticos de 3 modelos, 276 valores, 0 diferencias. Constancia en `verification/oracle/2026-11-15-campana-sap2000.md`. Levanta el bloqueo de signos (decisión 0003) en estático lineal; el build exacto **no se define por ahora**.
- `tools/run_sap2000_campaign.py`, `tools/check_contrast_lot.py`, `tools/diff_s2k_import.py`: campaña OAPI, colector de contraste y huella física del S2K comparada con el importador.
- Importador S2K: desde la decisión 0034 un caso de carga que no puede representar es un problema (se rechaza y no se escribe modelo); `--allow-partial` conserva el comportamiento anterior.
- `tools/oracles/opensees_runner.py`: `STRUKTAL_OPENSEES_SHELL=dkgq` cambia la familia de lámina a ShellDKGQ/ShellDKGT (decisión 0036), solo diagnóstico.
- `tools/oracles/frame3dd_runner.py` (decisión 0037) y `tools/oracles/calculix_runner.py` (decisión 0035): segunda opinión de barras y de láminas.

## Decisiones pendientes

1. Backend para matrices indefinidas (pandeo, multiplicadores, materiales con tangente no definida positiva, control por desplazamiento/arco): MUMPS por FFI u otra opción; faer LBLᵀ intranodal descartado. Bloquea las fases 2 y 4 del plan no lineal. Los diafragmas ya no lo necesitan (decisión 0011).
2. Convención de signos de salida compatible con SAP2000: la de `V2/V3/M2/M3` de acciones quedó verificada en estático lineal (2026-11-15); falta la convención de salida de resultados y el resto de casos.
3. Alcance del catálogo de materiales no lineales y de resultados de estado (fase 2 del plan no lineal).
4. Acoplamiento `b ≠ 0` de láminas laminadas, caso formal de mallado de áreas y mapeo de áreas planas/axisimétricas en el importador S2K.

## Siguiente paso concreto

1. **Bucle de tareas (`docs/task-queue.md`):** siguiente tarea 5, rótulas plásticas concentradas y pushover adaptativo portados de PyNiteFEA (`_pushover_step`, `_yield_fraction`, `_check_pushover_stiffness`, `Section.SteelSection`, `Member3D.km`); después tarea 6 (control por desplazamiento/arco y backend indefinido con OOFEM `nlinearstatic.C`), 7 (pandeo lineal, `linearstability.C`), 8, 9, 10, 11, 12, 13, 14 y 15.
2. Completar ensamblaje, validación y casos del sólido de 8 nudos (T-006/T-007 de `docs/task-queue.md`).
3. Contraste con SAP2000 de `ejemplo_lineal` y `ejemplo_combos_lineal`, que ya se importan y resuelven sin modificarlos (decisión 0024): falta modos, fuente de masa y sismo automático. La campaña estática de 11 casos ya está hecha.
4. Probar el importador con un modelo real del usuario, con losas o muros, su malla y un espectro: mallas y espectros completos solo se han probado con archivos escritos a mano (decisiones 0021 y 0022).
5. Lo demás que bloquea modelos locales: cargas proyectadas, temperatura, ejes locales de nudo, I23 real, links.

## Comandos de reproducción

```bash
cargo test --workspace
cargo run -q -p struktal-cli -- verify verification/cases/*/case.json                    # faer
cargo run -q -p struktal-cli -- verify --backend skyline verification/cases/*/case.json
cargo build --release && python3 tools/bench.py /tmp/bench faer
python3 tools/gen_cases.py   # solo si se cambia un caso a propósito; revisar el diff de case.json
```
