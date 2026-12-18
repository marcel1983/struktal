# Struktal

Motor de elementos finitos en Rust con el objetivo, **todavía no verificado**, de cubrir el perfil `sap2000` (ver `spec/sap_profile.yaml`).

La versión 0.1.0 es un subconjunto: análisis estático lineal, estático no lineal con P-Delta en barras, barras solo tracción/compresión y materiales uniaxiales bilineal/elastoplástico perfecto en secciones de fibra (fases 1 y 2 parcial del plan no lineal), modos propios y espectro de respuesta de pórticos 3D (Timoshenko, o Euler–Bernoulli si el área de cortante es 0) y láminas de 3 y 4 nudos, con liberaciones, offsets rígidos, restricciones (diafragma, body, equal), resortes de nudo, asientos, carga sísmica por coeficiente y diagnóstico de mecanismos. No es equivalente a SAP2000 ni iguala todavía el alcance no lineal de OpenSees. Cobertura y discrepancias en `docs/compatibility-report.md`; plan para alcanzar a OpenSees en `docs/plan-opensees.md` (con PyNiteFEA y OOFEM como bases, ver `THIRD_PARTY_NOTICES.md`), cola de tareas en `docs/task-queue.md`, plan no lineal detallado en `docs/plan-no-lineal.md` y comparativa con OpenSees en `docs/comparativa-no-lineal.md`; estado para retomar el trabajo en `docs/agent-state.md`.

## Uso

```bash
cargo build --release
./target/release/struktal validate verification/cases/V-LIN-001/model.json
./target/release/struktal solve verification/cases/V-LIN-003/model.json --stations 5 -o results.json
./target/release/struktal solve verification/cases/V-LIN-003/model.json --backend skyline   # backend de referencia
./target/release/struktal solve verification/cases/V-PD-001/model.json   # P-Delta en barras
./target/release/struktal solve verification/cases/V-NL-001/model.json   # material no lineal con fibras
./target/release/struktal import modelo.s2k -o modelo.json
./target/release/struktal capabilities
./target/release/struktal verify verification/cases/*/case.json
```

Códigos de salida: 0 éxito; 1 verificación fallida o caso no completado; 2 entrada inválida; 3 E/S.

## Estructura

| Ruta | Contenido |
|---|---|
| `crates/struktal-core` | Modelo canónico (esquema v11, migra los anteriores), unidades, validación, hash de snapshot |
| `crates/struktal-math` | Tripletas/CSC, contrato de solver; backends `faer-sparse-ldlt` (por defecto) y `skyline-ldlt` (referencia) |
| `crates/struktal-elements` | Barra 3D con cortante, liberaciones, offsets, ejes locales, cargas equivalentes, acciones en estaciones; materiales uniaxiales y sección de fibra |
| `crates/struktal-analysis` | Estática lineal, restricciones por eliminación, combinaciones, resultados, manifiesto, estados por caso |
| `crates/struktal-io-s2k` | Lector S2K estricto: barras, áreas con su malla, fuente de masa, modos, espectros y sismo por coeficiente; rechaza lo que no puede representar |
| `crates/struktal-cli` | Binario `struktal` y comparador de verificación |
| `spec/` | Perfil, inventario de requisitos, convenciones, cobertura S2K/API, capacidades de solver |
| `verification/` | Casos con referencia analítica independiente, tolerancias, oráculos externos |
| `docs/` | Decisiones, informe de compatibilidad, benchmarks, plan para alcanzar a OpenSees, plan no lineal, comparativa con OpenSees, estado del agente |
| `tools/` | Generadores de casos y modelos de rendimiento; comparación opcional con otros motores (decisión 0013) |

## Marcas y afiliación

SAP2000, ETABS, SAFE y CSiBridge son marcas de Computers and Structures, Inc. (CSI). SAP es marca de SAP SE. Struktal es un proyecto independiente: no está afiliado a esas empresas, ni respaldado o patrocinado por ellas. Esos nombres se usan solo para describir formatos de archivo y objetivos de compatibilidad. Ver `NOTICE`.

## Licencia

AGPL-3.0 (ver `LICENSE`) desde el 2026-11-13; las versiones anteriores se publicaron bajo GPL-3.0 (decisión 0026). Quien ofrezca una versión modificada como servicio en red debe ofrecer su código fuente a los usuarios de ese servicio. Las dependencias usadas (faer, serde, sha2, clap) tienen licencias MIT/Apache-2.0, compatibles con AGPL-3.0.
