# Plan para igualar el alcance no lineal de OpenSees

Fecha: 2026-12-21. Estado: en ejecución. Parte no lineal del plan general `docs/plan-opensees.md` (decisión 0030). Fase 1 (P-Delta en barras) implementada y verificada; fase 2 parcial (materiales uniaxiales bilineal/elastoplástico perfecto con endurecimiento o ablandamiento lineal, ley asimétrica, hormigón con histéresis y daño Mazars, secciones de fibra homogéneas, barra no lineal, Newton con pasos de carga y control por desplazamiento/longitud de arco CALM con backend indefinido/no simétrico); fase 3 parcial con enlaces lineales/no lineales, cables tensos y tendones; fase 4 parcial con pandeo lineal, corotacional 3D y P-Delta con fibras; fase 5 parcial con historia temporal lineal y no lineal, aceleración de base y multi-apoyo (decisiones 0051; faltan Generalized-alpha, condiciones iniciales, historia con no linealidad geométrica, amortiguadores viscosos y persistencia por bloques); el resto de fases está planificado. Decisiones relacionadas: 0013 (motores externos), 0027 (arquitectura), 0028 (P-Delta), 0029 (materiales y fibras), 0046 (control y backend indefinido), 0047 (pandeo), 0048 (corotacional y P-Delta con fibras), 0049 (hormigón y daño Mazars), 0050 (enlaces, cables y tendones) y 0051 (historia temporal).

## Objetivo y límites

Cubrir con Struktal las capacidades de análisis no lineal de OpenSees que sirven al perfil SAP2000: estática no lineal con materiales y geometría no lineal, enlaces no lineales, historia temporal, láminas y sólidos no lineales, construcción por etapas y análisis avanzados. No se busca copiar la API de OpenSees ni su arquitectura interna.

- **Licencia:** OpenSees usa la licencia Regents de la Universidad de California (no comercial sin licencia aparte), no compatible con AGPL-3.0. No se incorpora código de OpenSees. OpenSeesPy 3.8 se usa solo como segunda opinión externa opcional en `tools/compare_engines.py` (decisión 0013).
- **Fuera de alcance inicial:** fiabilidad, optimización, sensibilidad, paralelismo o descomposición de dominio, scripting Tcl. Son capacidades de investigación de OpenSees que no forman parte del perfil SAP2000.
- **Regla de entrega (CONTRIBUTING):** cada fase se cierra solo con modelo y validación, cálculo, prueba independiente, comparación externa cuando aporte, documentación y todas las comprobaciones locales. Un requisito aproximado o sin contraste queda `partial` u `oracle_pending`; no se infla cobertura.

## Alcance no lineal de OpenSees y brecha actual

| Capacidad | En OpenSees | Requisitos Struktal | Fase | Estado 2026-12-21 |
|---|---|---|---|---|
| P-Delta en barras | `geomTransf PDelta` | F08-005 | 1 | **Implementado y verificado** (barras; sin láminas); admite secciones de fibra y pasos de carga desde la decisión 0048 |
| Estática no lineal con Newton, control de carga/desplazamiento/arco | `algorithm Newton`/`ModifiedNewton`, `integrator LoadControl`/`DisplacementControl`/`ArcLength`, `test` | F12-001, F12-005 | 2, 8 | Parcial: control de carga, desplazamiento directo y longitud de arco cilíndrica CALM (OOFEM) en el camino de materiales/fibras con `geometric: None`; backend indefinido/no simétrico (decisión 0046). Sin búsqueda de línea, variantes de Newton, criterios de energía ni control en P-Delta/Pushover concentrado |
| Materiales uniaxiales | `Elastic`, `ElasticPP`, `Steel01/02`, `Concrete01/02`, `Hysteretic`, `ElasticPPGap`, etc. | F12-001 | 2 | Parcial: `Bilinear` (cinemático, `hardening` en `(-1,1)`: negativo = ablandamiento lineal), `ElasticPerfectlyPlastic`, `AsymmetricElastic`, `Concrete` (envolvente e histéresis) y `Mazars` (daño, reducción de OOFEM) con commit/revert; sin `Steel02`, `Hysteretic` genérico ni `ElasticPPGap` |
| Secciones de fibra y plasticidad distribuida | `section Fiber` + `forceBeamColumn`/`dispBeamColumn` | F12-002 | 2 | Parcial: fibras homogéneas (un material) en barras Euler–Bernoulli en desplazamientos con 5 puntos de Gauss; soportan hormigón y daño Mazars; sin secciones mixtas; rótulas concentradas aparte |
| Rótulas plásticas concentradas y pushover adaptativo | `beamWithHinges`, rótulas, `Section.SteelSection.Phi/G`, `Member3D.km`, `Analysis._pushover_step` | F12-002, F12-005 | 3 | **Hecho parcial** (decisión 0045, PyNiteFEA): `sections[].plastic` (fy, z22, z33), `LoadCase::Pushover` por control de carga con pasos adaptativos, V-PUSH-001 y comparación PyNite `match`; el control por desplazamiento/arco se ofrece en `NonlinearStatic` (decisión 0046) y no en este `Pushover`; sin P-Delta en pushover |
| Enlaces lineales y no lineales (gap, hook, bilineal), cables y tendones | `zeroLength`/`twoNodeLink` con materiales uniaxiales; cables con sag; tendones | F04-007, F12-003, F05-001/002 | 3 | **Parcial** (decisión 0050): `links[]` con `Elastic`, `Gap`, `Hook`, `Bilinear`; `cables[]` tensos con tensión/flecha parabólica; `tendons[]` con cargas equivalentes; sin amortiguadores viscosos ni fricción dependiente de velocidad (fase 5) |
| Grandes desplazamientos | `geomTransf Corotational` | F12-004 | 4 | **Implementado y verificado** (decisión 0048): `NonlinearStatic` con `geometric: Corotational`, tríada media nodal y tangente consistente por números duales; V-CORO-001/002/003; incluye P-Delta con fibras |
| Pandeo lineal | `linearstability.C` de OOFEM como base | F08-006 | 4 | **Implementado y verificado** (decisión 0047): `LoadCase::Buckling` en barras elásticas, autovalores positivos de `K φ = λ G φ` por iteración de subespacio; V-BUCK-001/002; sin post-pandeo ni imperfecciones |
| Historia temporal lineal y no lineal, base y multi-apoyo | `integrator Newmark`/`HHT`/`GeneralizedAlpha`, análisis `Transient`, `uniformExcitation`/`multiSupportPattern` | F11-001..004 | 5 | **Parcial verificada**: modal lineal, directa lineal y no lineal, Newmark/HHT, Rayleigh/modal uniforme, aceleración de base y multi-apoyo (decisión 0051, V-TH-001..006; OpenSees match salvo multi-apoyo n/a); faltan Generalized-alpha, condiciones iniciales, historia con P-Delta/corotacional, amortiguadores viscosos y persistencia por bloques |
| Láminas y sólidos no lineales, secciones por capas | `ShellMITC4`/`ASDShell` con materiales no lineales o `LayeredShell`, sólidos | F03-004..006, F12-001 | 6 | No implementado: las láminas actuales son lineales |
| Construcción por etapas, fluencia, retracción, pérdidas de pretensado | activar/desactivar elementos, materiales dependientes del tiempo | F13-001..003 | 7 | No implementado |
| Estado estacionario, PSD, FNA, fuerza objetivo | análisis en frecuencia y no lineales rápidos | F14-001..005 | 8 | No implementado |
| Cargas móviles y líneas de influencia | `MovingLoad` y herramientas asociadas | F15-001..003 | 8 | No implementado |

**Evaluación honesta:** de los requisitos no lineales del inventario (familias F08-005/006, F11, F12, F13, F14, F15 y partes de F03/F04), hoy F08-005, F08-006, F12-004 y F11-001..004 están verificados y F12-001/F12-002/F12-005 están parciales (leyes básicas de acero, hormigón con histéresis y daño Mazars, fibras en barras con control de carga/desplazamiento/arco y P-Delta/corotacional, e historia temporal con Newmark/HHT, base y multi-apoyo, y pushover adaptativo con rótulas plásticas concentradas). **No se iguala todavía el alcance no lineal de OpenSees.** Las fases 2 (resto), 5 (resto), 6, 7 y 8 son el camino pendiente.

## Arquitectura propuesta

### Esquema del modelo

- **v9:** `LoadCase::NonlinearStatic { name, loads, geometric, max_iterations, tolerance }`, con `geometric: None | PDelta` (decisión 0028).
- **v10 (decisión 0029):** `materials[].nonlinear` (`Bilinear`, `ElasticPerfectlyPlastic`), `sections[].fibers` (fibras `{ area, y, z }`), `NonlinearStatic.steps` y resultados v3 con `NonlinearResult.steps`. Los archivos anteriores a v10 con estos campos se rechazan; un caso v9 sin `steps` migra con 1 paso.
- **v16 (decisión 0046):** `NonlinearStatic.control` (`Load`, `Displacement { joint, component, target }`, `ArcLength { psi, step_length, initial_step_length?, min_step_length, required_iterations, max_restarts }`), `Bilinear.hardening` en `(-1,1)` y resultados v5 con `NonlinearResult.control`, `load_factor`, `controlled_displacement` y `final_step_length`. Los archivos anteriores a v16 con `control` se rechazan; los demás migran con `control: Load`.
- **v17 (decisión 0047):** `LoadCase::Buckling { loads, modes, tolerance }` y resultados v6 con `CaseResult.buckling` (`modes[].load_factor/residual/shape`); migración con rechazo en versiones anteriores.
- **v18 (decisión 0048):** `geometric: "Corotational"` en `NonlinearStatic`, P-Delta con fibras y pasos de carga, y resultados v7 con `NonlinearResult.geometric = "corotational"`; migración con rechazo de `Corotational` en versiones anteriores.
- **v19 (decisión 0049):** `materials[].nonlinear.kind: "Concrete"` y `"Mazars"`, con estado de fibra ampliado (`compression_max`, `tension_max`, `damage`) y sin nuevos campos de resultado; migración con rechazo de ambas leyes en versiones anteriores.
- **v20 (decisión 0050):** `links[]`, `cables[]` y `tendons[]`, y resultados v8 con `CaseResult.links` y `CaseResult.cables`; migración con rechazo de esas colecciones en versiones anteriores.
- **v21 (actual, decisión 0051):** `time_functions[]` (funciones lineales a trozos en SI) y `LoadCase::TimeHistory` (modal/directo, Newmark/HHT, Rayleigh/modal, base y multi-apoyo), con resultados v9 (`CaseResult.history`, `TimeHistoryResult`, `HistoryJoint`); los archivos anteriores sin esos campos migran y los que los lleven se rechazan con `NewerField`.
- **Pendiente de fase 2/4:** `Steel02`, `Hysteretic` genérico, `ElasticPPGap`, secciones de fibra con varios materiales, búsqueda de línea/variantes de Newton, P-Delta en láminas e imperfecciones iniciales.
- **Fase 3:** entidad `Link` entre dos nudos con seis componentes (hecha para `Elastic`, `Gap`, `Hook` y `Bilinear`), cables tensos y tendones; faltan amortiguadores viscosos, fricción avanzada y enlaces en láminas.
- **Fase 4:** transformación corotacional por barra o caso y pandeo lineal como tipo de caso (hechos, decisiones 0047 y 0048); queda la rigidez geométrica en láminas.
- **Fase 5:** casos `TimeHistory` (modal lineal, integración directa lineal y no lineal), funciones de excitación, amortiguamiento de Rayleigh/modal y registros de salida (hechos en la decisión 0051 para Newmark/HHT, base y multi-apoyo); faltan `Generalized-alpha`, condiciones iniciales distintas de cero, historia con geometría no lineal, amortiguadores viscosos y persistencia por bloques.
- **Fase 6:** secciones de área por capas con materiales uniaxiales y, si el perfil lo pide, sólidos.
- **Fase 7:** etapas de construcción con activación/desactivación y materiales dependientes del tiempo.
- **Fase 8:** casos de estado estacionario/PSD/FNA/fuerza objetivo, cargas móviles y control por desplazamiento/arco para pushover.

Cada cambio de esquema sube la versión y añade la migración o el rechazo explícito en `model_from_json`, como hasta ahora.

### Motor de solución

- **Estado y retorno:** cada material, sección y elemento guarda estado de prueba y confirma o revierte al cerrar la iteración (`commit`/`revert`), para que un paso fallido no deje estado parcial.
- **Solución incremental-iterativa:** pasos de carga con Newton-Raphson (y variantes), criterios de convergencia por norma de desplazamiento, fuerza o energía, con número máximo de iteraciones y mensaje explícito al no converger.
- **Matriz tangente:** con endurecimiento positivo la tangente de fibra es simétrica y definida positiva y LDLT sirve; con ablandamiento, colapso perfectamente plástico o sistemas aumentados de control la matriz puede ser indefinida o no simétrica. **Decidido (0046):** `faer` usa LU disperso con pivoteo parcial por filas, equilibrado de filas y COLAMD para `SymmetricIndefinite`/`GeneralUnsymmetric`, y `skyline` un LU denso de referencia; ambos con presupuesto de memoria antes de factorizar y sin regularizaciones ocultas. MUMPS queda como mejora opcional de inercia/rendimiento.
- **Rendimiento:** reutilizar ensamblaje simbólico y factorizaciones cuando la tangente no cambie; hoy P-Delta reensambla y factoriza en cada iteración.
- **Resultados:** `CaseResult.nonlinear` guarda geometría, iteraciones, cambio relativo y convergencia; `CaseResult.buckling` guarda los factores críticos y formas modales. El esquema de resultados está versionado (v9 actual).

### Verificación

- Cada fase necesita **referencias independientes** en `verification/cases/` (fórmulas cerradas, métodos distintos o valores publicados), generadas en `tools/gen_cases.py`.
- OpenSeesPy se usa como segunda opinión en `tools/compare_engines.py`, nunca como referencia que sustituya a la solución cerrada. Las diferencias de formulación o de discretización se marcan `FORM-DIFF` y se explican.
- Las tolerancias de malla o de formulación se fijan antes de evaluar y se documentan; no se amplían para que pase un caso.
- El contraste con SAP2000 sigue `oracle_pending` mientras no se revise la licencia.

## Fases

| Fase | Contenido | Requisitos | Tamaño | Depende de | Estado |
|---|---|---|---|---|---|
| 0 | Plan, decisiones 0027/0028 y esquema v9 con `NonlinearStatic` | F08-005 | S | — | **Hecho** (2026-12-17) |
| 1 | P-Delta en barras: rigidez geométrica consistente de Hermite, iteración hasta converger, comprobación de equilibrio en geometría deformada, límite físico por pérdida de definición positiva, V-PD-001/002 y comparación con OpenSees | F08-005 | M | 0 | **Hecho** (2026-12-17) |
| 2 | Materiales uniaxiales (`Bilinear` con endurecimiento o ablandamiento lineal, `ElasticPerfectlyPlastic`, `AsymmetricElastic`, `Concrete` con histéresis y `Mazars`), secciones de fibra homogéneas, barra no lineal Euler–Bernoulli en desplazamientos, Newton con control de carga/desplazamiento/arco y V-NL-001/002, V-MAT-001, V-CTRL-001/002, V-CONC-001, V-MAZ-001; P-Delta con fibras y corotacional (decisión 0048). Faltan `Steel02`, `Hysteretic` genérico, secciones mixtas, búsqueda de línea/variantes de Newton, liberaciones en fibras no lineales y S2K | F12-001, F12-002 | XL | 0 | **Parcial** (2026-12-21) |
| 3 | Enlaces no lineales (gap, hook, fricción, aisladores, amortiguadores viscosos), cables y tendones; rótulas plásticas concentradas | F04-007, F12-003, F05-001/002, F12-002 | L | 2 | **Parcial** (2026-12-21): rótulas concentradas (decisión 0045), enlaces Elastic/Gap/Hook/Bilinear, cables tensos y tendones (decisión 0050, V-LINK-001/002/003, V-CABLE-001, V-TENDON-001/002); faltan amortiguadores viscosos, control en pushover concentrado, fricción avanzada y ciclos estructurales |
| 4 | Grandes desplazamientos (corotacional), P-Delta con fibras y en láminas; casos de viga-columna con gran giro | F12-004 | L | 2 | **Parcial** (2026-12-20): pandeo lineal de barras (decisión 0047, V-BUCK-001/002), corotacional 3D y P-Delta con fibras (decisión 0048, V-CORO-001/002/003) hechos; falta P-Delta en láminas e imperfecciones iniciales |
| 5 | Historia temporal: modal lineal, integración directa lineal y no lineal, Newmark/HHT/Generalized-alpha, excitación de base y multi-apoyo, amortiguamiento; casos de oscilador y pórtico | F11-001..004 | XL | 2 | **Parcial** (2026-12-21): Newmark/HHT, modal lineal, directa lineal y no lineal, Rayleigh/modal uniforme, base y multi-apoyo, V-TH-001..006 (decisión 0051); faltan Generalized-alpha, condiciones iniciales, historia geométrica no lineal, amortiguadores viscosos, ζ por modo y persistencia por bloques |
| 6 | Láminas y sólidos no lineales: secciones por capas con materiales uniaxiales, membrana/placa no lineales, sólidos si el perfil lo pide | F03-004..006, F12-001 | XL | 2 | Planificado |
| 7 | Construcción por etapas, fluencia, retracción y pérdidas de pretensado | F13-001..003 | L | 2, 6 | Planificado |
| 8 | Pushover con control de desplazamiento/arco en rótulas concentradas (el control general en `NonlinearStatic` está hecho, decisión 0046), estado estacionario, PSD, FNA, fuerza objetivo y cargas móviles | F12-005, F14-001..005, F15-001..003 | XL | 2, 5 | Planificado |

Tamaño relativo: S pequeño, M medio, L grande, XL muy grande. Las fases 2 y 5 son las de mayor impacto para acercarse al alcance no lineal de OpenSees; la 2 es prerrequisito de casi todas las demás.

## Decisiones pendientes y riesgos

1. **Solver indefinido/no simétrico (resuelto en 0046), pandeo lineal (resuelto en 0047) e historia temporal (parcial en 0051):** faer LU disperso y skyline denso de referencia cubren tangentes no definidas positivas y control; `LoadCase::Buckling` cubre la estabilidad lineal de barras; `LoadCase::TimeHistory` cubre Newmark/HHT, modal lineal, directa lineal/no lineal y base/multi-apoyo. Quedan como mejoras MUMPS por FFI (inercia exacta/rendimiento), búsqueda de línea/variantes de Newton, condiciones iniciales, `Generalized-alpha`, historia con P-Delta/corotacional y persistencia de historias largas; revisar licencias y empaquetado si se añade MUMPS.
2. **Catálogo de materiales:** OpenSees tiene decenas de leyes; el perfil SAP2000 necesita un subconjunto (elástico, elastoplástico, bilineal, hormigón, histéresis básica). Se decidirá por demanda de modelos reales, sin afirmar equivalencia con leyes no implementadas.
3. **Coste de P-Delta:** hoy reensambla y factoriza en cada iteración; en modelos grandes hará falta ensamblaje simbólico reutilizable y control de memoria.
4. **Láminas no lineales:** la formulación actual (QM6 + MITC4/3 y taladro Hughes-Brezzi) es lineal; la versión no lineal por capas es un desarrollo propio y necesitará verificación frente a referencias.
5. **Oracle SAP2000:** sigue pendiente la revisión de licencia; todo lo nuevo queda `oracle_pending` frente a SAP2000.
6. **Alcance de resultados:** los estados de material y la historia de pasos pueden hacer crecer mucho el JSON; se diseñará salida seleccionable.

## Estado de verificación de la fase 1

- `V-PD-001`: columna en voladizo con compresión axial y carga lateral en punta contra la solución exacta de viga-columna; caso lineal y caso P-Delta en el mismo modelo. Pasa con ambos backends.
- `V-PD-002`: carga por encima de la carga crítica de Euler: el caso P-Delta termina en `partial / physical_limit` con mensaje de pérdida de definición positiva; el caso lineal sigue resolviéndose.
- Pruebas unitarias: rigidez geométrica simétrica, nula sin axil, igual a `N ∫ v'² dx` por integración de Gauss independiente, tracción rigidiza y compresión ablanda; validación del esquema v9; no convergencia y rechazo con láminas.
- Comparación externa: `tools/compare_engines.py` con OpenSeesPy 3.8.0.0 en V-PD-001/002; ver `docs/comparativa-no-lineal.md`.

## Estado de verificación de la fase 2 (parcial)

- `V-NL-001`: barra axial con material `Bilinear` a 400 kN; solución cerrada `u = 0.1525 m` y caso lineal `u = 0.004 m`; pasa con ambos backends.
- `V-NL-002`: voladizo con sección de fibra (20×4 fibras) y momento constante; suma independiente de fibras en `tools/gen_cases.py`; `UZ = 0.04 m`, `RY = -0.04 rad`; pasa con ambos backends.
- Pruebas unitarias de `fibers`: las fibras elásticas reproducen exactamente la rigidez y fuerzas de extremo de `frame3d`; leyes bilineal y elastoplástica con carga, descarga y recarga.
- Comparación con OpenSeesPy 3.8: V-NL-001 y V-NL-002 coinciden en sus casos lineal y no lineal (`match`; peor error 4,2e-9 y 1,1e-6 de la tolerancia), con `Steel01` + `section Fiber` + `dispBeamColumn` y 5 puntos de Legendre.
- Límites de esta fase: sin liberaciones en barras con fibras en el camino no lineal, sin asientos impuestos en ese camino, sin secciones de fibra con varios materiales ni S2K. Control de carga/desplazamiento/arco disponible en `geometric: None` (decisión 0046); P-Delta con fibras y corotacional usan control de carga y pasos de Newton (decisión 0048); el `Pushover` concentrado sigue solo con control de carga adaptativo. Hormigón con histéresis y daño Mazars añadidos en la decisión 0049.

## Estado de verificación del control (decisión 0046)

- `V-CTRL-001`: barra de fibra elastoplástica perfecta con un GDL axial libre y control por desplazamiento hasta `0.02 m` en 8 pasos; comprueba la meseta `λ = 0.5`, reacción `−250 kN`, estación `P = 250 kN` y trabajo externo `4687.5 J`. Pasa con `faer` y `skyline` y coincide con OpenSeesPy (`match`, peor 1,2e-10 de la tolerancia).
- `V-CTRL-002`: barra de ablandamiento lineal (`Bilinear`, `b = -0.05`) con un paso CALM (`psi = 1e-8`, `ΔL = 0.02 m`); comprueba la raíz post-pico de la intersección con la esfera (`u = 0.019933604 m`, `λ = 0.325663958`), reacción y `P`. Pasa con ambos backends y coincide con OpenSeesPy `ArcLength` (`match`, peor 1,7e-7 de la tolerancia).
- Pruebas unitarias: LU indefinido/no simétrico en `faer` y `skyline`, sistemas aumentados, pivoteo, singularidad, presupuesto de memoria, ablandamiento en `fibers`, validación/migración/unidades del esquema v16 y control en `linear_static` con ambos backends (meseta, ablandamiento, tangente singular y límite físico en control de carga).
- Límites: control solo con `geometric: None` en el camino de materiales/fibras; sin búsqueda de línea, variantes de Newton, HPC ni inercia LU; sin control en P-Delta ni en `Pushover` concentrado; sin S2K. El snap-through verificado es un punto límite material por ablandamiento; los grandes desplazamientos geométricos se abordan en la decisión 0048.

## Estado de verificación del pandeo lineal (decisión 0047)

- `V-BUCK-001`: columna fija en la base y libre en punta, carga axial de referencia `P_ref = 1 MN` y malla de 64 tramos; dos primeros factores críticos en los planos débil y fuerte contra `π² E I/(4 L²)/P_ref` (errores ~7,3e-10 y ~4,8e-10), más acortamiento, reacción y axil de referencia. Pasa con ambos backends.
- `V-BUCK-002`: pórtico de dos columnas empotradas con viga y carga vertical igual en ambos nudos superiores; factor crítico contra la primera pérdida de definición positiva del determinante continuo de viga-columna con funciones de estabilidad (`λ = 8.247882873`, error ~2,5e-9). Pasa con ambos backends.
- Pruebas unitarias: `eigen::tests` (problema generalizado 2×2 en ambos backends; ausencia de rigidez geométrica o solo tracción → `NoBuckling`), `validate::tests` (esquema v17, parámetros y rechazos, migración) y `linear_static::tests` (Euler en dos planos con ambos backends y tracción/axil nulo). Oráculos externos `n/a` documentados; `oracle_pending` frente a SAP2000.
- Límites: solo barras con rigidez elástica lineal, sin áreas/liberaciones/T-C/asientos; sin imperfecciones, post-pandeo ni plasticidad; sin S2K ni contraste SAP2000.

## Estado de verificación de grandes desplazamientos y P-Delta con fibras (decisión 0048)

- `V-CORO-001`: voladizo elástico de 5 m con momento puro en punta que produce un giro de 1 rad (16 tramos corotacionales). Contra el arco circular continuo `UX = L sin θ/θ − L`, `UZ = L(1−cos θ)/θ`, `RY = −θ` y `MY = M`; error de malla ~0,09 % en UX y ~0,02 % en UZ con `mesh-convergence-v1`, residual ~1,8e-12 y equilibrio ~2e-14. Pasa con ambos backends; OpenSees `Corotational` + `elasticBeamColumn` da `match`.
- `V-CORO-002`: columna P-Delta con sección de fibra (`A = 0.01 m²`, `I33 = I22 = 4e-6 m⁴`, cuatro fibras, material `Bilinear` con `fy = 1 GPa`, 32 tramos, 4 pasos), compresión `P = 20 kN` y carga lateral `H = 100 N`; contra las funciones exactas de estabilidad de viga-columna, con errores relativos ~7e-10 en UX, UZ, RY y MY base. Pasa con ambos backends; OpenSees P-Delta con fibra da `FORM-DIFF` por el orden de convergencia O(h²)/O(h⁴).
- `V-CORO-003`: voladizo de 8 tramos corotacionales planos con 80 fibras `Bilinear` (`fy = 250 MPa`, `E = 200 GPa`, `b = 0.01`) y momento puro `M = 1 293 300 N·m` obtenido de la suma independiente de fibras para `κ = 0.2 1/m`; comprueba `RY = −1 rad`, el arco continuo con error de malla ~0,35 % en UX (tolerancia `mesh-convergence-v1`), la reacción `MY = M` y el equilibrio. Pasa con ambos backends; OpenSees con Corotacional y fibras no converge al entrar en fluencia.
- Pruebas unitarias: `corotational.rs` (movimiento rígido, tangente simétrica y consistente contra diferencias finitas, coincidencia con el marco lineal en desplazamientos pequeños, tangente de fibra plastificada, límite lineal a escala pequeña), `validate.rs` (esquema v18, migración, rechazos de áreas/asientos/cargas de vano/peso propio/liberaciones/offsets/load_only/T-C/control), `linear_static.rs` (comparación con lineal a carga pequeña, gran giro elástico, P-Delta con fibras contra viga-columna exacta y fibra elastoplástica corotacional contra la suma de fibras, ambos backends).
- Límites: corotacional solo en barras 3D con cargas nodales y resortes; sin áreas/láminas/sólidos, liberaciones, offsets, `load_only`, T/C, desplazamientos impuestos, cargas de vano, peso propio ni control por desplazamiento/arco; P-Delta con fibras sin áreas/liberaciones/T-C/control; sin P-Delta en láminas ni en el `Pushover` concentrado; sin imperfecciones/post-pandeo ni S2K no lineal; `oracle_pending` SAP2000.


## Estado de verificación de hormigón, histéresis y daño (decisión 0049)

- `V-CONC-001`: barra de fibra con `Concrete` (`E = 30 GPa`, `f_c = 30 MPa`, `eps_c0 = 0.002`, `f_cu = 5 MPa`, `eps_cu = 0.01`, `lambda = 0.1`, `f_t = 3 MPa`, `E_ts = 30 GPa`, `A = 0.01 m²`, `L = 2 m`) bajo control por desplazamiento: compresión en ablandamiento a `eps = -0.006` (`sigma = -17.5 MPa`, `N = -175 kN` con `steps = 6`) y tracción en ablandamiento a `eps = 0.00015` (`sigma = 1.5 MPa`, `N = 15 kN` con `steps = 4`). Pasa con ambos backends; OpenSees `Concrete02` da `match` en los dos casos (23 valores, peor 3,3e-10 y 4,8e-10 de la tolerancia).
- `V-MAZ-001`: barra de fibra con `Mazars` (`e0 = 1e-4`, `At = Ac = 0.8`, `Bt = 2000`, `Bc = 1000`, `nu = 0.2`, `E = 30 GPa`) bajo control por desplazamiento: tracción a `eps = 4e-4` (`damage = 0.5109506911`, `sigma = 5.8685917 MPa`) y compresión a `eps = -0.001` (`kappa = sqrt(2) nu |eps|`, `damage = 0.2629700018`, `sigma = -22.1109 MPa`). Referencias de la fórmula en `tools/gen_cases.py`; pasa con ambos backends; OpenSees `n/a` (sin traducción de Mazars).
- Pruebas unitarias: `fibers.rs` (envolventes, tangentes, histéresis de descarga/recarga con deformación residual y zona abierta, secante de tracción, daño Mazars en ambos signos, irreversibilidad y tangente por diferencias finitas), `validate.rs` (esquema v19, parámetros, módulo inicial, unidades kN/mm, beta por defecto, migración v18 y rechazo de ambas leyes en versiones anteriores), `linear_static.rs` (barras de hormigón y Mazars con control por desplazamiento en ambos signos, ambos backends y subdivisión de pasos).
- Límites: secciones de fibra homogéneas; sin ciclos en casos estructurales ni S2K no lineal; `Concrete` no reproduce ramas cíclicas externas y `Mazars` no usa la desactivación de compresión de la rama 1D de OOFEM; `oracle_pending` SAP2000.



## Estado de verificación de historia temporal (decisión 0051)

- **`V-TH-001`** (F11-001): oscilador de 1 GDL (resorte a tierra y masa añadida) con carga escalón; método modal sin amortiguamiento y `dt = 0.01 s`; comprueba `u`, `v` y `a` en tres instantes contra `u = F/k (1 - cos ωt)`, `v = F/k ω sin ωt`, `a = F/m cos ωt` y el desplazamiento final. Pasa con `faer` y `skyline`; OpenSees coincide (`match`, 12 valores).
- **`V-TH-002`** (F11-002): integración directa con Newmark sin amortiguar, Newmark con Rayleigh de rigidez (`ζ = 0.05`) y HHT (`α = -0.02`) amortiguado, contra las formas cerradas en dos instantes. Pasa con ambos backends; OpenSees coincide en los tres casos (`match`, 12 valores cada uno; `-doRayleigh` en `zeroLength` para el amortiguamiento de rigidez).
- **`V-TH-003`** (F11-001/002): dos osciladores acoplados por enlace elástico (modos de 2 y 4 Hz), casos modal y directo contra superposición modal cerrada en dos nudos y dos instantes. Pasa con ambos backends; OpenSees coincide (`match`, 24 valores por caso).
- **`V-TH-004`** (F11-004): aceleración de base uniforme `a_g = 3 m/s²`, casos directo y modal contra `u = -a_g/ω² (1 - cos ωt)`, `v = -a_g/ω sin ωt`, `a = -a_g cos ωt` relativos. Pasa con ambos backends; OpenSees coincide (`match`, 12 valores por caso).
- **`V-TH-005`** (F11-004): dos apoyos con desplazamientos opuestos `±0.01 m` y un nudo libre con masa unido por dos enlaces elásticos (`k1 = 2e5`, `k2 = 1e5 N/m`); la referencia es el oscilador forzado por `k1 p_A + k2 p_C`. Comprueba el nudo libre en dos instantes, los apoyos prescritos y el desplazamiento final. Pasa con ambos backends; OpenSees no traduce el patrón multi-apoyo (`n/a`).
- **`V-TH-006`** (F11-003): barra de fibra `Bilinear` perfectamente plástica (`fy = 250 MPa`, `A = 0.001 m²`, `L = 2 m`, masa `1000 kg`) bajo carga escalón `1.5 Fy`; referencia elástica hasta `uy = Fy/k` y aceleración constante `(F - Fy)/m` después. Comprueba tres instantes, el desplazamiento final y la reacción `-Fy`; pasa con ambos backends y OpenSees `Steel01` + `dispBeamColumn` coincide (`match`, 23 valores).
- Unitarias: `validate.rs` (funciones temporales, esquema v21, migración/rechazos, unidades SI de `time_functions`, restricciones de método, apoyos, enlaces no lineales y parámetros), `linear_static.rs` (oscilador 1 GDL modal/directo, Newmark amortiguado y HHT, 2 GDL acoplado, base/multi-apoyo, rampa lineal, amortiguamiento modal uniforme, fibra y enlace bilineal no lineales, sin masa; ambos backends).
- Límites: sin `Generalized-alpha`, condiciones iniciales, historia con P-Delta/corotacional, apoyos prescritos en modal o con no linealidad, amortiguadores viscosos, fricción dependiente de velocidad, persistencia por bloques (T-051), S2K ni contraste SAP2000 (`oracle_pending`). OpenSees marca `n/a` en el caso multi-apoyo.

## Estado de verificación de enlaces, cables y tendones (decisión 0050)

- `V-LINK-001`: enlace de dos nudos con componentes `UX` y `RX` `Elastic` (`k = 2e5 N/m`, `kr = 1e5 N·m/rad`) bajo `1000 N` y `400 N·m`: `u = 0.005 m`, `θ = 0.004 rad`, reacciones `−1000 N`, `−400 N·m`, trabajo `3.3 J`. Pasa con ambos backends; OpenSees `zeroLength` + `Elastic` da `match` (22 valores, peor 2,2e-10 de la tolerancia).
- `V-LINK-002`: `Gap` (`kg = 2e6`, `gg = 0.001`) y `Hook` (`kh = 3e6`, `gh = 0.002`) en paralelo con una barra axial `kf = 1e6`, casos de tracción `5000 N` (hook activo, `u = 0.00275 m`) y compresión `−8000 N` (gap activo, `u = −0.003333 m`). Pasa con ambos backends; OpenSees no traduce Gap/Hook (`n/a`).
- `V-LINK-003`: `Bilinear` (`kb = 2e6`, `Fy = 4000 N`, `b = 0.1`) en paralelo con una barra `kf = 1e6` a `10 kN`: `u = 0.005333 m`, fuerza de enlace `4666.67 N`, barra `5333.33 N`. Pasa con ambos backends; OpenSees `zeroLength` + `Steel01` da `match` (23 valores).
- `V-CABLE-001`: cable horizontal `L = 10 m`, `sag = 0.25 m`, `w = 1 N/m`, `H = 50 N`, peso total `10 N`; reacciones de anclaje `±50 N` horizontales y `+5 N` verticales; tracción `50 N`. Pasa con ambos backends; OpenSees `n/a` (no traduce la rigidez transversal de un cable tenso).
- `V-TENDON-001` y `V-TENDON-002`: tendón recto (`T = 2500 N`) y quebrado con desviador (`T = 1000 N`); reacciones opuestas a las cargas equivalentes de anclaje y desviador. Pasan con ambos backends; OpenSees `match` (24 y 36 valores).
- Unitarias: `link.rs` (gap/hook y bilineal con ciclo histerético y tangente), `cable.rs` (patch test, modos rígidos, rigidez transversal `T0/L`, parábola), `validate.rs` (esquema v20, unidades, rechazos y migración) y `linear_static.rs` (todos los backends, tracción/compresión y pretensión axial/transversal).
- Límites: enlaces solo en ejes globales; no lineales solo con `geometric: None`; sin amortiguadores viscosos/fricción dependiente de velocidad (requieren historia temporal); cable tenso linealizado sin holgura/gran geometría; tendón solo con cargas equivalentes; sin S2K; `oracle_pending` SAP2000.
