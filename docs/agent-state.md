# Estado del agente (para retomar sin el contexto de la conversación)

Actualizado: 2026-12-17. Guía de origen: `GUIA_AGENTE_MOTOR_FEM_RUST_COMPATIBILIDAD_SAP2000.md` v1 (subida por el usuario, no incluida en el repo).

## Repositorio

- Remoto público: https://github.com/marcel1983/struktal. Licencia AGPL-3.0-only desde el 2026-11-13, antes GPL-3.0 (decisión 0026); no se ha incorporado código de otros motores. Esquema de modelo v8 (v1 a v7 se migran). SHA: ver `git log -1`.
- Toolchain: rustc/cargo 1.97.0. Plataformas probadas: Linux x86_64 y Windows 10 x86_64 (MSVC); benchmarks solo en Linux.
- Proyecto anterior del usuario, fuente de lo que se porta: PAS (fuera del repo). Portar con casos analíticos propios, sin archivos de SAP2000 ni afirmar como verificado lo que PAS afirma; ver decisiones 0010 y 0011.

## Entregas

| Paquete | Estado | Evidencia |
|---|---|---|
| P00 | Parcial. Perfil, inventario (123 req.), convenciones, matrices S2K/API, tolerancias, formato de casos y comparador creados. Falta instalación de SAP2000, build exacto, manuales, y congelar inventario. | `spec/`, `verification/`, decisión 0004 |
| P01 | Hecho para el subconjunto: modelo v1 serializable, validación todo-o-nada, rechazo de esquema futuro, CLI (`validate`, `solve`, `capabilities`, `verify`, `compare`), manifiesto y estados por caso. Migración: solo gancho. | `struktal-core`, `struktal-cli`, tests |
| P02 | Parcial. Tripletas→CSC determinista; backends `faer-sparse-ldlt` (por defecto, AMD, supernodal) y `skyline-ldlt` (referencia) tras el mismo contrato; residuo; presupuesto de memoria antes de reservar; espacio nulo verificado con cotas y hueco espectral (F08-007). Falta: backend para indefinidas (MUMPS u otro), ensamblaje simbólico reutilizable. | `struktal-math`, decisiones 0002, 0005 y 0006 |
| P03 | Parcial: subdivisión de barras con procedencia (decisión 0015). Falta: mallado de áreas. | `struktal-analysis/src/mesh.rs`, V-MESH-* |
| P04 | Parcial. Barra 3D Timoshenko/Euler–Bernoulli (As2, As3; decisión 0007), sección general, cargas nodales/uniformes/trapezoidales/puntuales/momentos en vano/peso propio con fuerzas de empotramiento exactas (decisión 0014), suma lineal. Falta: secciones paramétricas (y As automático) y variables, cargas térmicas, envolventes, importación S2K mínima. | `struktal-elements`, `struktal-analysis`, V-LIN-001..005, V-TRAP-*, V-MOM-* |
| P05 | Parcial: liberaciones y fijación parcial (decisión 0008); offsets rígidos vectoriales (decisión 0010); diafragma, body y equal por eliminación exacta (decisión 0011); resortes de nudo y asientos (decisión 0012). Falta: puntos cardinales y zonas rígidas por factor, restricciones locales y weld, ejes locales de nudo, masas. | `release.rs`, `frame3d::offset_transformation`, `struktal-analysis/src/constraints.rs`, V-REL-*, V-OFF-*, V-DIA-*, V-BODY-*, V-EQ-*, V-SPR-*, V-SET-*, V-MECH-006..008 |
| P06 (láminas) | Parcial: lámina de 4 nudos, membrana QM6, placa MITC4 y taladro Hughes-Brezzi (decisión 0019); lámina de 3 nudos con membrana constante y placa MITC3 (decisión 0021); cargas uniformes y esfuerzos. Falta: mallado propio. | `shell4.rs`, `shell3.rs`, `areas.rs`, V-SHELL-*, V-TRI-*, V-MECH-009, V-MECH-010 |
| Dinámica | Parcial: masas, fuente de masa, modos y espectro (decisiones 0020 y 0022); carga sísmica por coeficiente de usuario (decisión 0024). Falta: masa faltante, combinación direccional, historia en el tiempo, coeficientes de norma. | `eigen.rs`, `dynamics.rs`, V-MOD-*, V-SPEC-*, V-MASS-* |
| Resto de P07–P16 | No iniciados, salvo lector S2K de P13, con malla de áreas, fuente de masa, modos y espectros (decisiones 0018, 0021 y 0022). La numeración exacta depende de la guía, que no está en el repo. | `spec/features.csv` |
| No lineal | Parcial: plan de 8 fases en `docs/plan-no-lineal.md`; fase 1 hecha (P-Delta en barras, F08-005, decisión 0028) y fase 2 parcial (materiales `Bilinear`/`ElasticPerfectlyPlastic` en secciones de fibra homogéneas, barra Euler–Bernoulli, Newton con pasos de carga, esquema v10, decisión 0029), con V-PD-001/002 y V-NL-001/002 y comparación con OpenSees en `docs/comparativa-no-lineal.md`. Faltan hormigón/histéresis, control por desplazamiento/arco, rótulas, enlaces no lineales, grandes desplazamientos y pandeo, historia temporal, láminas/sólidos no lineales, etapas y análisis avanzados. No iguala el alcance no lineal de OpenSees. | `linear_static.rs`, `frame3d.rs`, `fibers.rs`, `docs/plan-no-lineal.md` |

## Último resultado de pruebas (ejecutado)

- `cargo fmt --all -- --check`: OK.
- `cargo clippy --workspace --all-targets -- -D warnings`: OK.
- `cargo test --workspace`: 195 pruebas, 0 fallos. `cargo test -p struktal-math --no-default-features` (solo skyline): 24, 0 fallos.
- `struktal verify --backend {faer,skyline} verification/cases/*/case.json`: 73/73 `pass` con ambos; todos `oracle_pending` para SAP2000.
- `tools/compare_engines.py`: comparación opcional con OpenSeesPy y Pynite (decisión 0013); con triángulos da DIFF en V-TRI-001, explicado en la decisión 0021. CI en `.github/workflows/ci.yml`: `add290a` y `65feef9` fallaron solo en el trabajo de referencias, porque `sin` y `cos` redondean distinto entre Linux y Windows. `tools/check_cases.py` lo corrige en dos pasos, el segundo para el hash de `model.json`; CI en verde desde `199b727`. Benchmarks de los ejemplos de OpenSees: decisión 0023. Comparación ampliada con OpenSees (malla, masa, sismo, espectro): decisión 0013. Comparación no lineal con OpenSeesPy 3.8: `docs/comparativa-no-lineal.md`; suite completa 68 `match`, 7 `FORM-DIFF`, 2 `DIFF` (V-TRI-001), 7 `ONLY-ST`, 7 `both-stop`, 16 `n/a`. V-PD-001 LIN `match`, PD `FORM-DIFF`; V-PD-002 PD `ONLY-ST`; V-NL-001/002 (lineal y no lineal) `match`; V-TC-001 comparado con PyNiteFEA 3.3.0 (`match` exacto; OpenSees no lo traduce, `n/a`); V-MAT-001 (OOFEM isoasymm1d) `n/a` en OpenSees, verificado con fórmula/bisección; V-ZERO-001 `match`.
- Benchmarks: docs/benchmarks.md.

## Decisiones pendientes

1. Backend para matrices indefinidas (pandeo, multiplicadores, materiales con tangente no definida positiva, control por desplazamiento/arco): MUMPS por FFI u otra opción; faer LBLᵀ intranodal descartado. Bloquea las fases 2 y 4 del plan no lineal. Los diafragmas ya no lo necesitan (decisión 0011).
2. Convención de signos de salida compatible con SAP2000: requiere oráculo.
3. Alcance del catálogo de materiales no lineales y de resultados de estado (fase 2 del plan no lineal).

## Siguiente paso concreto

Objetivo del usuario: herramienta open source para su propio trabajo, con modelos que suelen tener losas o muros. Orden acordado el 2026-11-05: 1) resto de pórticos, 2) lo que pide un modelo real (secciones paramétricas, cargas, subdivisión, envolventes), 3) S2K, 4) láminas, 5) masas, modos y espectro. El 2026-12-17 se añadió el plan general para alcanzar a OpenSees (`docs/plan-opensees.md`, decisión 0030) y el plan no lineal detallado (`docs/plan-no-lineal.md`), con las fases 1 y 2 parcial hechas.

1. **Bucle de tareas (`docs/task-queue.md`):** siguiente tarea 5, rótulas plásticas concentradas y pushover adaptativo portados de PyNiteFEA (`_pushover_step`, `_yield_fraction`, `_check_pushover_stiffness`, `Section.SteelSection`, `Member3D.km`); después tarea 6 (control por desplazamiento/arco y backend indefinido con OOFEM `nlinearstatic.C`), 7 (pandeo lineal, `linearstability.C`), 8, 9, 10, 11, 12, 13, 14 y 15.
2. Contraste con SAP2000 de `ejemplo_lineal` y `ejemplo_combos_lineal`, que ya se importan y resuelven sin modificarlos (decisión 0024), cuando se revise la licencia: modos, fuente de masa y sismo automático.
3. Probar el importador con un modelo real del usuario, con losas o muros, su malla y un espectro: mallas y espectros completos solo se han probado con archivos escritos a mano (decisiones 0021 y 0022).
4. Lo demás que bloquea modelos locales: cargas proyectadas, temperatura, ejes locales de nudo, I23 real, secciones con I22 o J nulas, links.
5. Contraste con SAP2000: `tools/gen_contrast_lot.py` genera el lote; pendiente de que el usuario revise la licencia y lo ejecute en su otro equipo.

## Comandos de reproducción

```bash
cargo test --workspace
cargo run -q -p struktal-cli -- verify verification/cases/*/case.json                    # faer
cargo run -q -p struktal-cli -- verify --backend skyline verification/cases/*/case.json
cargo build --release && python3 tools/bench.py /tmp/bench faer
python3 tools/gen_cases.py   # solo si se cambia un caso a propósito; revisar el diff de case.json
```
