# Struktal

Motor de elementos finitos en Rust con el objetivo, **todavía no verificado**, de cubrir el perfil `sap2000` (ver `spec/sap_profile.yaml`).

La versión 0.1.0 es un subconjunto: análisis estático lineal, estático no lineal con P-Delta en barras, P-Delta con fibras y grandes desplazamientos corotacionales, pandeo lineal de barras, control por desplazamiento y longitud de arco CALM con backend indefinido/no simétrico, barras solo tracción/compresión, materiales uniaxiales bilineal (con ablandamiento lineal opcional)/elastoplástico perfecto/ley asimétrica/hormigón con histéresis/daño Mazars en secciones de fibra, enlaces lineales y no lineales (gap, hook, bilineal), cables tensos y tendones, historia temporal modal y directa lineal y no lineal con Newmark/HHT, Rayleigh/modal uniforme, aceleración de base y movimientos prescritos de apoyo, y pushover adaptativo con rótulas plásticas concentradas (fases 1, 2 parcial, 3 parcial, 4 parcial y 5 parcial del plan no lineal), modos propios y espectro de respuesta de pórticos 3D (Timoshenko, o Euler–Bernoulli si el área de cortante es 0), láminas de 3 y 4 nudos con secciones laminadas, mallado de áreas, áreas planas y axisimétricas con 2 GDL por nudo, y núcleo de sólido de 8 nudos aún sin ensamblar, con liberaciones, offsets rígidos, restricciones (diafragma, body, equal), resortes de nudo, asientos, carga sísmica por coeficiente y diagnóstico de mecanismos. No es equivalente a SAP2000 ni iguala todavía el alcance no lineal de OpenSees. Cobertura y discrepancias en `docs/compatibility-report.md`; plan para alcanzar a OpenSees en `docs/plan-opensees.md` (con PyNiteFEA y OOFEM como bases, ver `THIRD_PARTY_NOTICES.md`), cola de tareas en `docs/task-queue.md`, plan no lineal detallado en `docs/plan-no-lineal.md` y comparativa con OpenSees en `docs/comparativa-no-lineal.md`; estado para retomar el trabajo en `docs/agent-state.md`.

## Uso

```bash
cargo build --release
./target/release/struktal validate verification/cases/V-LIN-001/model.json
./target/release/struktal solve verification/cases/V-LIN-003/model.json --stations 5 -o results.json
./target/release/struktal solve verification/cases/V-LIN-003/model.json --backend skyline   # backend de referencia
./target/release/struktal solve verification/cases/V-PD-001/model.json   # P-Delta en barras
./target/release/struktal solve verification/cases/V-NL-001/model.json   # material no lineal con fibras
./target/release/struktal solve verification/cases/V-CTRL-001/model.json # control por desplazamiento (meseta plástica)
./target/release/struktal solve verification/cases/V-CTRL-002/model.json # longitud de arco (punto límite por ablandamiento)
./target/release/struktal solve verification/cases/V-BUCK-002/model.json # pandeo lineal (pórtico)
./target/release/struktal solve verification/cases/V-CORO-003/model.json # grandes desplazamientos corotacionales con fibras
./target/release/struktal solve verification/cases/V-CONC-001/model.json # hormigón con ablandamiento e histéresis
./target/release/struktal solve verification/cases/V-MAZ-001/model.json  # daño escalar de Mazars
./target/release/struktal solve verification/cases/V-LINK-001/model.json # enlaces lineales y no lineales
./target/release/struktal solve verification/cases/V-CABLE-001/model.json # cable tenso con flecha parabólica
./target/release/struktal solve verification/cases/V-TENDON-001/model.json # tendón de pretensado
./target/release/struktal solve verification/cases/V-TH-001/model.json    # historia temporal modal de un oscilador
./target/release/struktal solve verification/cases/V-TH-006/model.json    # historia temporal no lineal con fibra elastoplástica
./target/release/struktal solve verification/cases/V-PUSH-001/model.json  # pushover con rótula plástica
./target/release/struktal import modelo.s2k -o modelo.json
./target/release/struktal import modelo.s2k --allow-partial -o modelo.json   # deja fuera los casos que no puede representar
./target/release/struktal capabilities
./target/release/struktal verify verification/cases/*/case.json
python tools/diff_s2k_import.py "verification/s2k/*.s2k"   # el importador dice lo mismo que el fichero
python tools/run_sap2000_campaign.py CARPETA_CON_LOTE      # resuelve el lote en SAP2000 (equipo con licencia)
python tools/check_contrast_lot.py CARPETA_CON_LOTE        # compara y dice si el signo coincide
```

Códigos de salida: 0 éxito; 1 verificación fallida o caso no completado; 2 entrada inválida; 3 E/S.

El importador es estricto (decisión 0034): si el fichero declara un caso de carga que no puede representar, falla con el motivo, su tabla y su línea, y no escribe modelo. Con `--allow-partial` importa el resto y lista en la salida de errores los casos que dejó fuera.

## Estructura

| Ruta | Contenido |
|---|---|
| `crates/struktal-core` | Modelo canónico (esquema v21, migra los anteriores), unidades, validación, hash de snapshot |
| `crates/struktal-math` | Tripletas/CSC, contrato de solver; backends `faer-sparse-ldlt` (por defecto: LDLT SPD y LU disperso indefinido/no simétrico) y `skyline-ldlt` (referencia: LDLT de perfil y LU denso para clases no SPD) |
| `crates/struktal-elements` | Barra 3D con cortante, liberaciones, offsets, ejes locales, cargas equivalentes, acciones en estaciones y formulación corotacional consistente; materiales uniaxiales y sección de fibra; láminas, áreas planas/axisimétricas y sólido de 8 nudos |
| `crates/struktal-analysis` | Estática lineal y no lineal, modos, espectro, historia temporal (modal/directa, Newmark/HHT, base y multi-apoyo), restricciones por eliminación, combinaciones, resultados, manifiesto y estados por caso |
| `crates/struktal-io-s2k` | Lector S2K estricto: barras, áreas con su malla, fuente de masa, modos, espectros y sismo por coeficiente; rechaza lo que no puede representar, y con `--allow-partial` deja fuera los casos declarando cuáles |
| `crates/struktal-cli` | Binario `struktal` y comparador de verificación |
| `spec/` | Perfil, inventario de requisitos, convenciones, cobertura S2K/API, capacidades de solver |
| `verification/` | Casos con referencia analítica independiente, tolerancias, oráculos externos |
| `docs/` | Decisiones, informe de compatibilidad, benchmarks, plan para alcanzar a OpenSees, plan no lineal, comparativa con OpenSees, estado del agente |
| `tools/` | Generadores de casos y modelos de rendimiento; comparación opcional con otros motores (decisión 0013) y el colector de la campaña de contraste con SAP2000 (decisión 0034) |

## Marcas y afiliación

SAP2000, ETABS, SAFE y CSiBridge son marcas de Computers and Structures, Inc. (CSI). SAP es marca de SAP SE. Struktal es un proyecto independiente: no está afiliado a esas empresas, ni respaldado o patrocinado por ellas. Esos nombres se usan solo para describir formatos de archivo y objetivos de compatibilidad. Ver `NOTICE`.

## Licencia

AGPL-3.0 (ver `LICENSE`) desde el 2026-11-13; las versiones anteriores se publicaron bajo GPL-3.0 (decisión 0026). Quien ofrezca una versión modificada como servicio en red debe ofrecer su código fuente a los usuarios de ese servicio. Las dependencias usadas (faer, serde, sha2, clap) tienen licencias MIT/Apache-2.0, compatibles con AGPL-3.0.
