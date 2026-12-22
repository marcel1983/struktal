# Plan para alcanzar a OpenSees

Fecha: 2026-12-21. Estado: plan vigente (decisión 0030); integra la hoja de ruta por familia de las ramas de áreas planas/axisimétricas y de archivos reales. Detalle de la parte no lineal ya ejecutada en `docs/plan-no-lineal.md` (incluida la historia temporal de la decisión 0051); comparativa actual en `docs/comparativa-no-lineal.md`.

## Objetivo y definición de alcance

Alcanzar **paridad funcional** con OpenSees en el análisis estructural que cubre el perfil SAP2000: estática lineal y no lineal, materiales y secciones no lineales, elementos de barra, lámina y sólido, enlaces, dinámica e historia temporal, construcción por etapas y análisis avanzados. No se busca copiar la API, el código ni la arquitectura interna de OpenSees.

**Fuera de alcance de la paridad** (capacidades de investigación de OpenSees que no forman parte del perfil estructural objetivo): fiabilidad, optimización, sensibilidad, análisis de dominio/paralelismo, intérprete Tcl y scripting genérico. Si en el futuro se necesitan, tendrán su propio plan.

**Restricciones permanentes**

- Licencia: OpenSees usa la licencia Regents de la Universidad de California, no compatible con AGPL-3.0. No se incorpora código de OpenSees. OpenSeesPy 3.8 es solo oráculo externo opcional en `tools/compare_engines.py` (decisión 0013).
- Regla de entrega (CONTRIBUTING): cada capacidad se cierra completa (modelo, validación, cálculo, prueba independiente, documentación y comprobaciones locales) antes de pasar a la siguiente; sin rigideces artificiales ni regularizaciones ocultas; sin inflar cobertura.

**Criterio de éxito global:** cada capacidad de la matriz de paridad tiene al menos un caso de verificación independiente (fórmula cerrada, método distinto o valor publicado), un ejemplo equivalente en OpenSeesPy (comparado o documentado como `FORM-DIFF`/`n/a` con causa), documentación y estado en `spec/features.csv`; todos los casos pasan con `faer` y `skyline`; el rendimiento en modelos de referencia es comparable (mismo orden de magnitud en tiempo y memoria).

## Estado de partida (2026-12-17)

| Área | Estado |
|---|---|
| Estática lineal de barras | Implementada: Timoshenko/EB, liberaciones, offsets, cargas de vano, restricciones, resortes, asientos, combinaciones y envolventes |
| Láminas lineales | Implementadas Q4 (QM6+MITC4) y T3 (membrana constante+MITC3), cargas uniformes; secciones laminadas, mallado de áreas, áreas planas/axisimétricas y núcleo de sólido de 8 nudos |
| Dinámica, espectro e historia | Implementados modos propios, CQC/SRSS, sismo automático por coeficiente e historia temporal modal/directa lineal y no lineal con Newmark/HHT, base y multi-apoyo (decisión 0051, F11-001..004 parcialmente; faltan `Generalized-alpha`, condiciones iniciales, historia geométrica no lineal, ζ por modo y persistencia por bloques) |
| Lector S2K | Estricto, barras y áreas con malla, masa, modos, espectros y sismo por coeficiente |
| No lineal | Fase 1 completa: P-Delta en barras (F08-005), P-Delta con fibras y grandes desplazamientos corotacionales (F12-004, decisión 0048), núcleo de solver no lineal con backend indefinido/no simétrico y control por desplazamiento/longitud de arco CALM (F08-004, decisión 0046) y pandeo lineal de barras (F08-006, decisión 0047). Fase 2 parcial: materiales `Bilinear` (con endurecimiento o ablandamiento lineal), `ElasticPerfectlyPlastic`, ley asimétrica OOFEM, hormigón con histéresis `Concrete` y daño `Mazars`, secciones de fibra homogéneas, barra Euler–Bernoulli y Newton con pasos de carga/control (F12-001/F12-002 parciales); barras T/C de PyNiteFEA (F04-009) y pushover adaptativo con rótulas plásticas concentradas (F12-002/F12-005 parciales, decisión 0045) |
| Verificación | 103 casos, 103/103 `pass` con ambos backends; 315 pruebas |
| Comparación OpenSeesPy 3.8 | 68 `match` en la suite no lineal previa, V-CTRL-001/002 `match` con control por desplazamiento y arco, V-CONC-001 `match` con `Concrete02`, V-LINK-001/003 `match` con `zeroLength`, V-TENDON-001/002 `match` y V-TH-001..004/V-TH-006 `match` con `Transient`/`Newmark`/`HHT`/`uniformExcitation`/`Steel01`; Mazars, la ley asimétrica, Gap/Hook, cables y V-TH-005 multi-apoyo son `n/a`; se ampliará con los casos de áreas planas/axisimétricas y láminas de la rama integrada |
| Bases de terceros | PyNiteFEA 3.3.0 (MIT): barras solo tracción/compresión portadas y verificadas (V-TC-001, `match` exacto) y rótulas/pushover (V-PUSH-001). OOFEM (LGPL-2.1-or-later): ley `AsymmetricElastic` portada (V-MAT-001), forma de `MazarsMaterial` en `Mazars` (V-MAZ-001, decisión 0049) y algoritmos de control no lineal `nlinearstatic.C`/`nrsolver.C`/`calmls.C` tomados como base (V-CTRL-001/002, decisión 0046); resto de módulos en la cola de tareas. Oráculos opcionales: CalculiX y Frame3DD (decisiones 0035–0037) |
| Archivos reales | Contraste local con edificios EDF/EDF2/EDF3/EDF4, ejemplo 2-012a y láminas alabeadas (decisiones 0042–0044); archivos fuera del repo |

**Brecha principal frente a OpenSees:** catálogo de materiales y secciones; búsqueda de línea/variantes de Newton y criterios de convergencia finos; elementos y enlaces no lineales (sin amortiguadores viscosos); P-Delta en láminas, imperfecciones y post-pandeo; historia temporal con geometría no lineal, `Generalized-alpha`, condiciones iniciales y persistencia por bloques; láminas y sólidos no lineales; etapas y dependencia temporal; análisis avanzados y E/S no lineal. El backend indefinido/no simétrico, el control por desplazamiento/arco (decisión 0046), el pandeo lineal (0047), los grandes desplazamientos/P-Delta con fibras (0048), los enlaces/cables/tendones (0050) y la historia temporal Newmark/HHT/base/multi-apoyo (0051) ya están cubiertos.

## Estrategia

1. **Paridad por capacidad verificada:** cada fase amplía la matriz de paridad con un caso de verificación propio y un ejemplo equivalente en OpenSees. OpenSees es segunda opinión, nunca la referencia que sustituye a la solución cerrada.
2. **Arnés de comparación continuo:** `tools/compare_engines.py` se amplía con cada elemento/material/ley; las diferencias de formulación o discretización se marcan `FORM-DIFF` y se explican en decisiones. La matriz de `docs/comparativa-no-lineal.md` crece con cada fase.
3. **Núcleo de solver primero:** el backend indefinido/no simétrico y el control por desplazamiento/arco están implementados (decisión 0046); son la base para cerrar ablandamiento, colapso plástico, pandeo y arco-length en las fases 2, 4 y 5.
4. **Estado de prueba y retorno reutilizable:** materiales, secciones y elementos guardan estado confirmado; un paso fallido no contamina el siguiente.
5. **Esquema versionado y migraciones:** cada fase sube la versión del modelo y de resultados con migración o rechazo explícito, como hasta ahora.
6. **Rendimiento desde el principio:** reutilizar ensamblaje simbólico y factorizaciones; medir con `docs/benchmarks.md` y comparar con OpenSees en modelos equivalentes.

## Fases y entregables

La columna «Tamaño» es orientativa: S pequeño, M medio, L grande, XL muy grande. La columna «Depende» indica el camino crítico.

| Fase | Objetivo y entregables | Casos y comparación OpenSees | Tamaño | Depende | Estado |
|---|---|---|---|---|---|
| **F0. Arnés de paridad y brechas lineales** | Automatizar la matriz de paridad en `tools/compare_engines.py`; cerrar brechas lineales de modelos locales: cargas proyectadas (F06-009), temperatura (F06-008), ejes locales de nudo (F04-008), I23 real, secciones con I22 o J nulas, links lineales (F04-007), secciones paramétricas restantes | Casos nuevos por brecha; comparación con OpenSees donde aplique (`beamColumn` con ejes girados, `zeroLength` elástico, cargas térmicas) | M | — | Parcial: arnés P-Delta/fibras hecho; brechas lineales pendientes |
| **F1. Núcleo de solver no lineal** | Backend para matrices indefinidas/no simétricas (decisión MUMPS/faer LU/Bunch-Kaufman); control por desplazamiento y longitud de arco; búsqueda de línea; variantes de Newton; criterios de convergencia por fuerza/desplazamiento/energía; estado confirmado/revertido general | Colapso elastoplástico perfecto con control de desplazamiento; arco-length en snap-through; tangente indefinida; comparación con `DisplacementControl`/`ArcLength` de OpenSees | L | — | Parcial (2026-12-20): faer LU disperso y skyline de referencia para indefinidas/no simétricas; control de carga, desplazamiento y arco CALM en `NonlinearStatic` (materiales/fibras, `geometric: None`); V-CTRL-001/002 coinciden con OpenSees. Faltan búsqueda de línea, variantes de Newton, criterios de energía, control en P-Delta/pushover concentrado y estado revert general |
| **F2. Materiales uniaxiales y secciones** | Completar leyes: `Steel01`/`Steel02` (endurecimiento cinemático e isotrópico), `Concrete01`/`Concrete02`, `Hysteretic`, `ElasticPPGap`, `Viscous`/`ViscousDamper`, multilineal; secciones de fibra con varios materiales y parches (rectángulo, círculo, polígono); elemento `forceBeamColumn` además del `dispBeamColumn`; torsión/cortante no lineales; rótulas plásticas concentradas (F12-002) | Casos de barra y viga cíclicos, sección P-M-M, hormigón armado básico, rótula plástica; comparación con `uniaxialMaterial` + `section Fiber` + `forceBeamColumn` de OpenSees | XL | F1 | Parcial (2026-12-21): `Bilinear` (con ablandamiento lineal), `ElasticPerfectlyPlastic`, `AsymmetricElastic`, `Concrete` (envolvente e histéresis, V-CONC-001 `match` con `Concrete02`), `Mazars` (daño, V-MAZ-001), fibras homogéneas, `dispBeamColumn`, control por desplazamiento/arco (V-CTRL-001/002) y rótulas plásticas concentradas P-M-M en pushover monotónico (decisión 0045, V-PUSH-001); faltan `Steel02`, `Hysteretic` genérico, `ElasticPPGap`, secciones mixtas, `forceBeamColumn` y ciclos estructurales |
| **F3. Enlaces y elementos especiales** | `zeroLength`/`twoNodeLink` con componentes acopladas o independientes; gap, hook, fricción, aisladores elastoméricos, amortiguadores viscosos; barras de cable y tendón con pretensado (F05-001/F05-002); elementos truss/cable. **Portado de PyNiteFEA:** barras solo tracción/compresión (F04-009, V-TC-001) | Apertura/cierre de gap, hook, ciclo de fricción, aislador y amortiguador; comparación con `zeroLength`/`twoNodeLink` de OpenSees; T/C comparado con PyNiteFEA | L | F1, F2 | Parcial (2026-12-21): enlaces `Elastic`, `Gap`, `Hook`, `Bilinear`, cables tensos con sag/tensión y tendones equivalentes (decisión 0050, V-LINK-001/002/003, V-CABLE-001, V-TENDON-001/002), además de barras T/C (decisión 0031); faltan amortiguadores viscosos, fricción dependiente de velocidad, orientación local de enlaces y S2K |
| **F4. Geometría no lineal y estabilidad** | Transformación corotacional 3D (grandes desplazamientos, F12-004); P-Delta combinado con materiales no lineales; P-Delta en láminas; pandeo lineal (F08-006) con autovalores de `K_e` y rigidez geométrica; imperfecciones iniciales | Gran giro de viga-columna; carga crítica de Euler en columna y placa; columna con P-Delta y fibra; comparación con `geomTransf Corotational`/`PDelta` de OpenSees | L | F1, F2 | Parcial (2026-12-20): pandeo lineal de barras (decisión 0047, V-BUCK-001/002), corotacional 3D y P-Delta con fibras (decisión 0048, V-CORO-001/002/003); faltan P-Delta en láminas e imperfecciones iniciales |
| **F5. Dinámica e historia temporal** | Integración directa lineal y no lineal (`Newmark`, `HHT`, `GeneralizedAlpha`); excitación de base uniforme y multi-apoyo (F11-001..004); amortiguamiento de Rayleigh/modal; condiciones iniciales; registros de salida; PSD, estado estacionario y FNA (F14-001..003) | Oscilador lineal contra solución cerrada; oscilador elastoplástico contra OpenSees; pórtico con excitación de base; espectro y combinación direccional | XL | F1, F2 | **Parcial** (2026-12-21): Newmark/HHT modal y directo lineal/no lineal, Rayleigh/modal uniforme, base y multi-apoyo (F11-001..004 verificados, decisión 0051, V-TH-001..006); faltan `Generalized-alpha`, condiciones iniciales, historia con geometría no lineal, amortiguadores viscosos, persistencia por bloques, PSD/FNA y estado estacionario |
| **F6. Láminas y sólidos no lineales** | Láminas por capas con materiales uniaxiales, membrana/placa no lineales, cortante y taladro coherentes; sólidos de 8 nudos con leyes no lineales básicas (F03-004..007, F12-001) | Placa por capas en flexión, muro con cortante no lineal, patch tests de sólido; comparación con `LayeredShell`/sólidos de OpenSees | XL | F2 | Planificado |
| **F7. Construcción por etapas y tiempo** | Etapas de construcción con activación/desactivación de elementos y cargas (F13-001); fluencia y retracción (F13-002); pérdidas de pretensado (F13-003); tendones como elementos | Viga construida por etapas, columna con fluencia, pérdida de pretensado; referencias analíticas y comparación con OpenSees cuando exista equivalente | L | F2, F6 | Planificado |
| **F8. Análisis avanzados, E/S y rendimiento** | Pushover con control de desplazamiento/arco en rótulas concentradas (el control general en `NonlinearStatic` ya está hecho, decisión 0046; el adaptativo con rótulas es de la decisión 0045); fuerza objetivo, análisis en frecuencia y PSD (F14-004/005); cargas móviles y líneas de influencia (F15-001..003); ampliar lector S2K a materiales no lineales, rótulas, enlaces y casos no lineales; API/CLI y rendimiento (reutilización simbólica, benchmarks frente a OpenSees) | Casos de pushover, carga móvil, PSD/FNA; comparación con OpenSees y benchmarks de tiempo/memoria | L | F1, F2, F5 | Planificado (control general de F12-005 ya disponible en `NonlinearStatic`, decisión 0046) |

## Bases de terceros: PyNiteFEA y OOFEM

Solo se toma lo necesario para igualar a OpenSees, con atribución y licencia en `THIRD_PARTY_NOTICES.md` (decisión 0031).

| Fuente | Licencia | Qué se toma / se tomará | Estado |
|---|---|---|---|
| **PyNiteFEA 3.3.0** | MIT | **Hecho:** conjunto activo de barras solo tracción / solo compresión (`Analysis._first_order`, `_check_TC_convergence`, `_PDelta` y `Member3D` inactivo), con V-TC-001 y coincidencia exacta con PyNite; rótulas plásticas concentradas y pushover adaptativo (`Analysis._pushover_step`, `_yield_fraction`, `_check_pushover_stiffness`; `Section.SteelSection.Phi/G`; `Member3D.km`, `_hinge_gradients`) con V-PUSH-001, `match` exacto del factor de colapso y del estado final | T/C y pushover hechos |
| **OOFEM** | LGPL-2.1-or-later | **Hecho:** ley uniaxial `AsymmetricElastic` portada de `src/sm/Materials/1D/isoasymm1d.C` (V-MAT-001, decisión 0032), ley de daño `Mazars` reducida de `src/sm/Materials/ConcreteMaterials/mazarsmodel.C` (V-MAZ-001, decisión 0049), `ConcreteMaterials/concrete2.C` y `concretefcm.C` como referencia conceptual de la envolvente de hormigón (V-CONC-001, decisión 0049), algoritmos de control no lineal/arco de `src/core/nlinearstatic.C`, `nrsolver.C` y `calmls.C` como base de `NonlinearControl` (V-CTRL-001/002, decisión 0046), planteamiento de pandeo lineal de `linearstability.C`/`linearstability.h` (V-BUCK-001/002, decisión 0047) y estudio conceptual de `Beams/libeam3dnl.C` para la formulación corotacional propia (V-CORO-001/002/003, decisión 0048). Planteamiento de dinámica no lineal (`nlineardynamic.C`, `diidynamic.C`) tomado como referencia conceptual para `LoadCase::TimeHistory` (decisión 0051), con implementación propia en `crates/struktal-core/src/model.rs`, `validate.rs` y `crates/struktal-analysis/src/linear_static.rs`; OpenSees `Transient`/`Newmark`/`HHT`/`uniformExcitation` usado como oráculo externo sin incorporar código. **Siguiente:** transporte transitorio (`src/tm/EngineeringModels/`), materiales (`misesmat.C`, `rankinemat.C`), elementos (`Shells/mitc4.C`, `shell7base.C`) | Parcial: leyes uniaxiales, algoritmos de control, pandeo y corotacional cubiertos; resto planificado |

No se portan módulos de OOFEM de transporte, multiphysics, paralelización MPI ni otros que no hagan falta para la paridad estructural con OpenSees.

## Secuencia recomendada y camino crítico

1. **F0 en paralelo** con F1: cerrar el arnés de paridad y las brechas lineales que bloquean modelos locales (cargas proyectadas, temperatura, ejes locales de nudo, I23, I22/J nulas, links lineales).
2. **F1 (hecho en 0046):** backend indefinido/no simétrico (faer LU disperso y skyline de referencia) y control por desplazamiento/longitud de arco CALM en `NonlinearStatic`. Quedan búsqueda de línea, variantes de Newton y control en P-Delta/pushover concentrado; F2, F4 y F5 ya tienen la base de solver.
3. **F2:** completar materiales y secciones (leyes de hormigón/acero, secciones mixtas, `forceBeamColumn`, rótulas). Es el prerrequisito de F3, F4, F5 y F6.
4. **F3 y F4 en paralelo** tras F2: enlaces/cables/tendones y grandes desplazamientos/pandeo.
5. **F5 (parcial, decisión 0051):** historia temporal modal/directa lineal y no lineal con Newmark/HHT, base y multi-apoyo; faltan `Generalized-alpha`, condiciones iniciales, historia geométrica no lineal y persistencia. Después F6 (láminas/sólidos no lineales) y F7 (etapas/tiempo).
6. **F8 de forma continua:** cada fase añade su comparación OpenSees, sus casos y sus benchmarks; al final se completa S2K/API/rendimiento.

**Estimación orientativa de esfuerzo (un desarrollador, sin contar imprevistos):** F0 2–3 semanas; F1 3–5; F2 5–8; F3 3–4; F4 3–4; F5 5–7; F6 6–10; F7 3–5; F8 4–6. Total aproximado: 34–52 semanas para paridad funcional amplia; la ruta mínima para modelos locales con losas/muros y no linealidad básica (F0+F1+F2+F3+F4) ronda 12–20 semanas. Son estimaciones de planificación, no compromisos de fecha.

## Definición de hecho por capacidad

Una capacidad se considera terminada solo si cumple todo:

1. Modelo y validación con errores tipados, migración de esquema y hash de snapshot.
2. Cálculo completo con estado de prueba/confirmación y sin regularizaciones ocultas.
3. Al menos un caso en `verification/cases/` con referencia independiente generada en `tools/gen_cases.py`; tolerancias justificadas antes de evaluar.
4. Ejemplo equivalente en OpenSeesPy comparado en `tools/compare_engines.py`, o `n/a`/`FORM-DIFF` documentado con causa.
5. `spec/features.csv`, `docs/compatibility-report.md`, `docs/agent-state.md`, decisión y, si aplica, `spec/units-and-conventions.md` actualizados sin inflar estados.
6. `cargo fmt --all -- --check`, `cargo clippy --workspace --all-targets --locked -- -D warnings`, `cargo test --workspace --locked` y `struktal verify` con `faer` y `skyline` en verde.

## Riesgos y decisiones pendientes

1. **Backend indefinido/no simétrico (resuelto en 0046):** faer LU disperso con pivoteo parcial por filas y skyline con LU denso de referencia cubren F08-004, F1 y F12-005. Quedan como mejoras opcionales MUMPS por FFI (inercia/rendimiento), búsqueda de línea y variantes de Newton; cuidado con licencias y empaquetado si se añade MUMPS.
2. **Alcance del catálogo de materiales y elementos:** OpenSees tiene decenas de leyes y elementos de investigación; se priorizarán las que usan modelos estructurales reales y el perfil SAP2000, sin prometer equivalencia con leyes no implementadas.
3. **Coste de verificación:** cada ley/elemento necesita caso independiente y comparación; no se aceptarán coincidencias con OpenSees como sustituto de la solución cerrada.
4. **Rendimiento:** el ensamblaje simbólico reutilizable y la reutilización de factorizaciones son necesarios antes de F5/F6/F8 en modelos grandes.
5. **Oráculo SAP2000:** sigue pendiente la revisión de licencia; todo lo nuevo queda `oracle_pending` frente a SAP2000.
6. **Compatibilidad y API:** el esquema JSON crecerá; cada cambio de versión debe mantener migración o rechazo explícito. La API Python/OAPI y la escritura S2K quedan para F8 salvo que un modelo real las exija antes.

## Próximos pasos inmediatos

1. ~~Decidir el backend indefinido/no simétrico y el control por desplazamiento/arco~~ (hecho, decisión 0046): `faer` LU disperso, `skyline` de referencia y `NonlinearControl` con V-CTRL-001/002 comparados con OpenSees.
2. Completar F1 y F2: búsqueda de línea/variantes de Newton/criterios de energía, `Steel02` (endurecimiento isotrópico), `Hysteretic` genérico, secciones de fibra con varios materiales y parches, `forceBeamColumn` y rótulas plásticas; en F4 quedan P-Delta en láminas e imperfecciones iniciales (el corotacional y P-Delta con fibras están hechos, tarea 8; el pandeo lineal, tarea 7; hormigón con histéresis y Mazars, tarea 9).
3. Completar F3 (enlaces lineales hechos; faltan amortiguadores viscosos, fricción dependiente de velocidad, orientación local y S2K de enlaces/cables/tendones) tras F2.
4. En paralelo, cerrar F0 con las brechas lineales de modelos locales y mantener actualizada la matriz de paridad.

---

## Detalle por familia (integrado desde la rama de áreas)

Estado: vivo; se marca al cerrar cada tarea. Esta sección es la hoja de ruta detallada por requisito; la cola activa está en `docs/task-queue.md`.

Esta es la lista de lo que queda del motor, fase a fase. Cada tarea se cierra
cuando tiene las cinco cosas:

1. **Modelo**: campos de esquema (con versión nueva si el campo no existía) y
   validación que rechaza lo que no puede representar.
2. **Cálculo**: la formulación, con su referencia (guía, texto o decisión).
3. **Test unitario propio**: el núcleo y el elemento, no sólo el caso.
4. **Caso en `verification/cases/`**: referencia independiente (analítica,
   numérica propia o valores publicados), nunca salida del motor.
5. **Documentación**: `docs/compatibility-report.md`, `docs/agent-state.md` y ADR
   si la tarea toma una decisión.

Nada se marca hecho por estar escrito: sólo por estar medido. Un caso que no
pasa no entra al banco (`docs/decisions/0038-mallado-de-areas.md`).

## Orden de trabajo

El orden sigue las dependencias, no el número de la familia:

1. **F03, elementos** (P06/P08): sin elementos no hay nada que resolver. Ahora
   van planos y axisimétricos, luego sólidos de 8 nudos y, al final, las leyes
   no lineales de sólidos (que necesitan F12).
2. **F04–F06, lo que se apoya en el modelo**: restricciones, cables y cargas.
   Desbloquean casos que hoy no se pueden plantear.
3. **F07–F11, análisis**: amortiguamiento (ζ por modo y amortiguamiento por elemento pendientes), P-Delta, pandeo y Ritz hechos; historia en el tiempo parcial (decisión 0051) y sismo pendiente de combinación direccional/norma.
4. **F12–F13, no linealidad**: materiales, rótulas, P-Delta en láminas,
   pushover, etapas y fluencia.
5. **F14–F16, otras respuestas y combinaciones**: estado estacionario, PSD,
   móviles, envolventes.
6. **F17–F18, resultados y diseño**: tablas, section cuts, diseño.
7. **F19–F20, intercambio y GUI**: exportación, puentes, API y aplicación.
8. **F01–F02, huecos de modelo**: coordenadas, grupos, unidades, modificadores,
   secciones y materiales.

Las familias F01 y F02 se cierran al final porque casi todo su contenido son
convenios que sólo se pueden fijar con el contraste (SAP2000 no se define por
ahora, decisión del mantenedor del 2026-11-16).

## F03 — Elementos

| Req. | Alcance | Criterio de aceptación | Estado |
|---|---|---|---|
| F03-001/002 | Lámina delgada y gruesa | Ya cubiertas por MITC4/MIT3. Falta una formulación delgada propia sólo si el contraste la exige. | partial |
| F03-004 | Lámina por capas | Hecha con `A` y `D`; falta `b ≠ 0` y una placa laminada con malla. | partial |
| F03-005 | Planos y axisimétricos | Tensión plana y axisimétrica en el ensamblaje con 2 GDL/nudo; faltan triángulos axisimétricos, carga de borde y S2K (decisiones 0040 y 0041). | partial |
| F03-006 | Sólidos de 8 nudos | Núcleo de 8 nudos con D 3D y Gauss 2×2×2 (T-005); falta ensamblaje, validación y casos. | partial |
| F03-007 | Leyes no lineales de sólidos | Depende de F12-001. | specified |
| F03-008 | Mallado de áreas | Falta un caso formal (el *patch test* da 0,633 por la capa límite de taladro). | partial |

### F03-005a — Núcleo de tensión plana

- Elementos: CST de 3 nudos y cuadrilátero de 4 nudos (bilineal). Matriz `D` de
  tensión plana; espesor como factor.
- Criterio: *patch test* exacto en cuadrilátero distorsionado, 3 modos de cuerpo
  rígido, y energía positiva.
- ADR: si el plano entra con 2 GDL/nudo o se lleva a los 6 del ensamblaje.

### F03-005b — Plano en el ensamblaje

- 2 GDL/nudo, malla de áreas, cargas de presión y peso propio, resultantes.
- Criterio: caso con estado de tensión plana conocido (placa perforada no; una
  franja a tracción con contracción de Poisson, y un disco con carga diametral).

### F03-005c — Axisimétrico de 4 nudos

- Peso `2πr` en la integración; εθ = u/r.
- Criterio: cilindro de pared gruesa bajo presión interna contra Lamé; disco
  girando; el mismo mallado con un material y con otro.

### F03-006 — Sólidos de 8 nudos

- Hexaedro de 8 nudos con 3 GDL/nudo; `D` isótropa 3D (núcleo en `solid.rs`).
- Criterio: *patch test* 3D, modos rígidos (6), cantilever a tracción y cortante,
  y Lamé en 3D (el barril).
- Riesgo: el ensamblaje y los resultados están pensados para 6 GDL/nudo; hay que
  extenderlos o envolver el sólido.

### F03-007 — Leyes no lineales de sólidos

- Depende de F12-001 (materiales uniaxiales) y de F03-006.
- Criterio: un bloque a compresión con ley bilineal contra la solución de un
  resorte equivalente; descarga y reverting.

### Huecos que quedan abiertos

- F03-004: `b ≠ 0` y placa laminada con malla.
- F03-008: caso formal; la capa límite de taladro del triángulo con borde
  empotrado (0,633 del campo) es del elemento, no del mallado.
- Triángulo rígido en flexión en su plano (decisión 0021): si el contraste lo
  pide, revisar la formulación.

## F04 — Restricciones, offsets y links

| Req. | Alcance | Estado |
|---|---|---|
| F04-004 | Puntos cardinales y factor de zona rígida | partial (sólo offsets vectoriales) |
| F04-005 | Restricciones locales y weld | partial (body, diafragma y equal hechos) |
| F04-007 | Links lineales | specified |
| F04-008 | Ejes locales de nudo | specified |

Criterio común: cada restricción se elimina del sistema y se recupera la
reacción; los casos comprueban reacción y equilibrio, no sólo que resuelva.

## F05 — Cables y tendones

| Req. | Alcance | Estado |
|---|---|---|
| F05-001 | Cable con flecha/tensión inicial | specified |
| F05-002 | Tendones de pretensado y sus cargas | specified |

Criterio: cable con su catenaria aproximada (o parábola, declarando la
aproximación) y tendón con las cargas equivalentes en los apoyos.

## F06 — Cargas

| Req. | Alcance | Estado |
|---|---|---|
| F06-008 | Temperatura y deformación impuesta | specified |
| F06-009 | Cargas proyectadas | specified |
| F06-010 | Generadores sísmicos y de viento por norma | partial (sólo coeficiente) |
| F06-011 | Transferencia de cargas de área a barras | partial (uniforme sobre áreas) |
| F06-012 | Oleaje y otras del perfil | specified |

Criterio: cada carga se comprueba por equilibrio (resultante y momento) y, si
hay norma, con un valor publicado.

## F07 — Amortiguamiento

| Req. | Alcance | Estado |
|---|---|---|
| F07-003 | Modal, Rayleigh y de elementos | specified |

## F08 — Análisis lineal

| Req. | Alcance | Estado |
|---|---|---|
| F08-004 | Sistemas indefinidos / Lagrange | verified_independent (faer LU disperso y skyline de referencia; V-CTRL-001/002; decisión 0046) |
| F08-005 | P-Delta | verified_independent (barras; decisión 0028; fibras admitidas en decisión 0048) |
| F08-006 | Pandeo lineal | verified_independent (LoadCase::Buckling, V-BUCK-001/002; decisión 0047; sin oráculo externo) |

Criterio de pandeo: factor de carga contra la fórmula de Euler y contra un caso
con ala; el P-Delta contra el segundo orden de una columna.

## F09 — Vectores Ritz

| Req. | Alcance | Estado |
|---|---|---|
| F09-002 | Vectores Ritz dependientes de carga | specified |

## F10 — Sismo

| Req. | Alcance | Estado |
|---|---|---|
| F10-001 | Espectro con CQC/SRSS/GMC | partial (CQC y SRSS) |
| F10-002 | Combinación direccional y escala de aceleración | specified |
| F10-003 | Masa faltante y signos | specified |

## F11 — Historia en el tiempo

| Req. | Alcance | Estado |
|---|---|---|
| F11-001 | Historia modal lineal | verified_independent (decisión 0051; V-TH-001/003, ζ uniforme, sin ζ por modo ni apoyos prescritos en modal) |
| F11-002 | Integración directa lineal | verified_independent (decisión 0051; Newmark/HHT y Rayleigh, V-TH-002/003; sin Generalized-alpha) |
| F11-003 | Integración directa no lineal | verified_independent (decisión 0051; Newton con fibras/enlaces, V-TH-006 y prueba de enlace bilineal; sin geometría no lineal ni apoyos prescritos) |
| F11-004 | Aceleración de base y multi-apoyo | verified_independent (decisión 0051; V-TH-004/005; base relativa directa/modal y apoyos prescritos solo directos lineales; OpenSees n/a en multi-apoyo) |

Criterio: un oscilador de 1 GDL con solución cerrada (sin amortiguar,
amortiguado y con excitación senoidal), y un edificio de 2 GDL con la solución
modal.

## F12 — No lineal

| Req. | Alcance | Estado |
|---|---|---|
| F12-001 | Materiales uniaxiales con commit/revert | partial (bilineal con endurecimiento/ablandamiento lineal, elastoplástico perfecto y asimétrico; control por desplazamiento/arco; decisiones 0029/0032/0046) |
| F12-002 | Rótulas plásticas e interacción P-M-M | partial (fibras con interacción P-M-M y P-Delta/corotacional, V-CORO-002/003; rótulas concentradas con `SteelSection.Phi/G` y `km` en pushover monotónico, V-PUSH-001; sin ciclos/histéresis) |
| F12-003 | Links no lineales (gap, hook, fricción, aisladores, amortiguadores) | specified |
| F12-004 | Grandes desplazamientos | verified_independent (corotacional 3D y P-Delta con fibras; V-CORO-001/002/003, decisión 0048) |
| F12-005 | Pushover con control de carga/desplazamiento | partial (control de carga adaptativo con rótulas concentradas, V-PUSH-001; control por desplazamiento/arco en `NonlinearStatic`, V-CTRL-001/002, decisión 0046; sin control en el pushover concentrado ni P-Delta) |

Criterio: cada ley contra su resorte equivalente (un GDL), y el pushover contra
una curva capacidad conocida.

## F13 — Etapas y tiempo

| Req. | Alcance | Estado |
|---|---|---|
| F13-001 | Construcción por etapas | specified |
| F13-002 | Fluencia, retracción y envejecimiento | specified |
| F13-003 | Pérdidas de pretensado | specified |

## F14 — Estado estacionario

| Req. | Alcance | Estado |
|---|---|---|
| F14-001 | Respuesta en estado estacionario | specified |
| F14-002 | PSD | specified |
| F14-003 | FNA | specified |
| F14-004 | Fuerza objetivo | specified |
| F14-005 | Casos hiperestáticos | specified |

## F15 — Cargas móviles

| Req. | Alcance | Estado |
|---|---|---|
| F15-001 | Carriles, vehículos y clases | specified |
| F15-002 | Líneas de influencia y búsqueda de extremos | specified |
| F15-003 | Cargas móviles dinámicas | specified |

## F16 — Combinaciones

| Req. | Alcance | Estado |
|---|---|---|
| F16-003 | SRSS y suma absoluta | specified |
| F16-004 | Rango y combinaciones con casos no lineales | specified |
| F16-005 | Combinaciones normativas automáticas | specified |

## F17 — Diseño

| Req. | Alcance | Estado |
|---|---|---|
| F17-001..007 | Acero, hormigón de barras, aluminio, conformado en frío, losas, selección automática, longitudes de pandeo | specified |

Criterio: cada norma se contrasta con un ejemplo publicado de la propia norma; sin
ejemplo publicado no se marca hecho.

## F18 — Resultados

| Req. | Alcance | Estado |
|---|---|---|
| F18-003 | Acciones P, V2, V3, T, M2, M3 | partial (signos sin confirmar) |
| F18-007 | Tablas con nombres y formato | specified |
| F18-008 | Section cuts | specified |
| F18-009 | Tensiones y resultantes en láminas y sólidos | partial |
| F18-010 | Persistencia por bloques | specified |

## F19 — Intercambio

| Req. | Alcance | Estado |
|---|---|---|
| F19-003 | Exportación S2K y round-trip en SAP2000 | specified |
| F19-004 | Puente OAPI en proceso Windows separado | specified |
| F19-005 | API Python (PyO3) | specified |
| F19-006 | Capa compatible con scripts OAPI | specified |
| F19-007 | IFC | specified |
| F19-008 | DXF | specified |
| F19-009 | Lectura directa de `.sdb` | blocked |

## F20 — Aplicación

| Req. | Alcance | Estado |
|---|---|---|
| F20-002 | Edición gráfica/tabular con deshacer | specified |
| F20-003 | Proceso de cálculo aislado con cancelación | specified |
| F20-004 | Visor de resultados e informes | specified |
| F20-005 | Instalador en PC limpia | specified |

## F01–F02 — Huecos de modelo

| Req. | Alcance | Estado |
|---|---|---|
| F01-004 | Sistemas de coordenadas adicionales y rejillas | specified |
| F01-005 | Grupos y selecciones | specified |
| F01-011 | Unidades de masa, tiempo y temperatura | specified |
| F01-014 | Barras solo carga (load_only), sin rigidez ni masa | verified_independent (decisión 0042) |
| F02-002 | Secciones paramétricas (T, canal, ángulo, tablas) | partial |
| F02-004 | Modificadores de rigidez, masa y peso | specified |
| F02-005 | Secciones variables (no prismáticas) | specified |
| F02-006 | Secciones definidas por el usuario | specified |
| F02-007/008 | Ejes locales por defecto y ángulo | partial |
| F02-009 | Ejes locales avanzados | specified |
| F02-010 | Biblioteca de materiales | specified |

## Preguntas abiertas y bloqueos

- **Build exacto de SAP2000**: no se define por ahora (decisión del mantenedor,
  2026-11-16). Todo lo que dependa del contraste se queda en `oracle_pending`.
- ~~**F08-004**: el backend no resuelve sistemas indefinidos~~ (resuelto en 0046: LU disperso en faer y LU denso de referencia en skyline).
- **F19-009**: no hay ruta independiente documentada para leer `.sdb`.
- **Capa límite de taladro**: triángulo con borde empotrado, 0,633 del campo en
  el *patch test* (`docs/decisions/0038-mallado-de-areas.md`).
- **Triángulo rígido en flexión en su plano** (decisión 0021): pide mallas
  finas en muros.
- **Láminas con `b ≠ 0`**: sin acoplamiento flexión–tracción (decisión 0039).
- **Signos**: convención propia verificada en estático lineal (11 casos, 276
  valores, 0 diferencias); resta el resto de familias (F18-003, F10-001).
- **Caso formal de F03-008**: pendiente.

## Definición de hecho

Una tarea está hecha cuando:

- [ ] el modelo la acepta y valida lo que no puede representar;
- [ ] el cálculo está testeado con un test propio que no depende del caso;
- [ ] hay un caso en `verification/cases/` con referencia independiente y pasa
      con los dos backends;
- [ ] `spec/features.csv` dice `verified` (o `partial` con la limitación
      escrita);
- [ ] `docs/agent-state.md`, `docs/compatibility-report.md` y la decisión (si
      la hay) están al día;
- [ ] `cargo fmt --check`, `clippy -D warnings` y el banco completo pasan.
