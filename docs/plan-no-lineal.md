# Plan para igualar el alcance no lineal de OpenSees

Fecha: 2026-12-17. Estado: en ejecución. Fase 1 (P-Delta en barras) implementada y verificada; el resto de fases está planificado. Decisiones relacionadas: 0013 (motores externos como segunda opinión), 0027 (arquitectura del plan) y 0028 (P-Delta).

## Objetivo y límites

Cubrir con Struktal las capacidades de análisis no lineal de OpenSees que sirven al perfil SAP2000: estática no lineal con materiales y geometría no lineal, enlaces no lineales, historia temporal, láminas y sólidos no lineales, construcción por etapas y análisis avanzados. No se busca copiar la API de OpenSees ni su arquitectura interna.

- **Licencia:** OpenSees usa la licencia Regents de la Universidad de California (no comercial sin licencia aparte), no compatible con AGPL-3.0. No se incorpora código de OpenSees. OpenSeesPy 3.8 se usa solo como segunda opinión externa opcional en `tools/compare_engines.py` (decisión 0013).
- **Fuera de alcance inicial:** fiabilidad, optimización, sensibilidad, paralelismo o descomposición de dominio, scripting Tcl. Son capacidades de investigación de OpenSees que no forman parte del perfil SAP2000.
- **Regla de entrega (CONTRIBUTING):** cada fase se cierra solo con modelo y validación, cálculo, prueba independiente, comparación externa cuando aporte, documentación y todas las comprobaciones locales. Un requisito aproximado o sin contraste queda `partial` u `oracle_pending`; no se infla cobertura.

## Alcance no lineal de OpenSees y brecha actual

| Capacidad | En OpenSees | Requisitos Struktal | Fase | Estado 2026-12-17 |
|---|---|---|---|---|
| P-Delta en barras | `geomTransf PDelta` | F08-005 | 1 | **Implementado y verificado** (barras; sin láminas) |
| Estática no lineal con Newton, control de carga/desplazamiento/arco | `algorithm Newton`/`ModifiedNewton`, `integrator LoadControl`/`DisplacementControl`/`ArcLength`, `test` | F12-001, F12-005 | 2, 8 | No implementado: P-Delta usa iteración de punto fijo con carga completa |
| Materiales uniaxiales | `Elastic`, `ElasticPP`, `Steel01/02`, `Concrete01/02`, `Hysteretic`, `ElasticPPGap`, etc. | F12-001 | 2 | No implementado |
| Secciones de fibra y plasticidad distribuida | `section Fiber` + `forceBeamColumn`/`dispBeamColumn` | F12-002 | 2 | No implementado |
| Rótulas plásticas concentradas | `beamWithHinges`, rótulas | F12-002 | 3 | No implementado |
| Enlaces no lineales (gap, hook, fricción, aisladores, amortiguadores) | `zeroLength`/`twoNodeLink` con materiales uniaxiales, `viscous`, `ViscousDamper`, etc. | F04-007, F12-003 | 3 | No implementado |
| Grandes desplazamientos | `geomTransf Corotational` | F12-004 | 4 | No implementado (solo P-Delta) |
| Pandeo lineal | montado a mano con rigidez geométrica y autovalores | F08-006 | 4 | No implementado; requiere solver indefinido |
| Historia temporal lineal y no lineal, base y multi-apoyo | `integrator Newmark`/`HHT`/`GeneralizedAlpha`, análisis `Transient`, `uniformExcitation`/`multiSupportPattern` | F11-001..004 | 5 | No implementado |
| Láminas y sólidos no lineales, secciones por capas | `ShellMITC4`/`ASDShell` con materiales no lineales o `LayeredShell`, sólidos | F03-004..006, F12-001 | 6 | No implementado: las láminas actuales son lineales |
| Construcción por etapas, fluencia, retracción, pérdidas de pretensado | activar/desactivar elementos, materiales dependientes del tiempo | F13-001..003 | 7 | No implementado |
| Estado estacionario, PSD, FNA, fuerza objetivo | análisis en frecuencia y no lineales rápidos | F14-001..005 | 8 | No implementado |
| Cargas móviles y líneas de influencia | `MovingLoad` y herramientas asociadas | F15-001..003 | 8 | No implementado |

**Evaluación honesta:** de los requisitos no lineales del inventario (familias F08-005/006, F11, F12, F13, F14, F15 y partes de F03/F04), hoy solo F08-005 está implementado y verificado. **No se iguala todavía el alcance no lineal de OpenSees.** La fase 1 es la base geométrica; las fases 2 a 8 son el resto del camino.

## Arquitectura propuesta

### Esquema del modelo

- **v9 (actual):** `LoadCase::NonlinearStatic { name, loads, geometric, max_iterations, tolerance }`, con `geometric: None | PDelta`. `None` resuelve como estático lineal y queda reservado para la futura no linealidad de material. Los archivos anteriores a v9 con este tipo se rechazan; los demás migran sin cambios.
- **Fase 2:** materiales uniaxiales con leyes y parámetros (`Elastic`, `ElasticPP`, `Bilinear`/`Steel01`, `Concrete`...), secciones de fibra (`FiberSection` con fibras o parches y material), y campos de control en el caso no lineal: pasos de carga, algoritmo, criterio de convergencia y control (carga o desplazamiento).
- **Fase 3:** entidad `Link` entre dos nudos con seis componentes, rigidez o material uniaxial por componente, y rótulas plásticas en barras.
- **Fase 4:** transformación corotacional por barra o caso, pandeo lineal como tipo de caso, y rigidez geométrica en láminas.
- **Fase 5:** casos `TimeHistory` (modal lineal, integración directa lineal y no lineal), funciones de excitación, amortiguamiento de Rayleigh/modal, condiciones iniciales y registros de salida.
- **Fase 6:** secciones de área por capas con materiales uniaxiales y, si el perfil lo pide, sólidos.
- **Fase 7:** etapas de construcción con activación/desactivación y materiales dependientes del tiempo.
- **Fase 8:** casos de estado estacionario/PSD/FNA/fuerza objetivo, cargas móviles y control por desplazamiento/arco para pushover.

Cada cambio de esquema sube la versión y añade la migración o el rechazo explícito en `model_from_json`, como hasta ahora.

### Motor de solución

- **Estado y retorno:** cada material, sección y elemento guarda estado de prueba y confirma o revierte al cerrar la iteración (`commit`/`revert`), para que un paso fallido no deje estado parcial.
- **Solución incremental-iterativa:** pasos de carga con Newton-Raphson (y variantes), criterios de convergencia por norma de desplazamiento, fuerza o energía, con número máximo de iteraciones y mensaje explícito al no converger.
- **Matriz tangente:** los materiales con ablandamiento, plasticidad no asociada o pandeo pueden dar tangentes indefinidas o no simétricas; el control por desplazamiento o arco necesita sistemas aumentados. Los backends actuales (`faer-sparse-ldlt` y `skyline-ldlt`) solo admiten matrices simétricas definidas positivas. **Decisión pendiente:** backend para matrices indefinidas/no simétricas (MUMPS u otro) antes de las fases 2 y 4; sin regularizaciones ocultas.
- **Rendimiento:** reutilizar ensamblaje simbólico y factorizaciones cuando la tangente no cambie; hoy P-Delta reensambla y factoriza en cada iteración.
- **Resultados:** `CaseResult.nonlinear` guarda geometría, iteraciones, cambio relativo y convergencia. En fases siguientes se añadirán pasos, iteraciones por paso, estado de materiales y registros; el esquema de resultados está versionado (v2 actual).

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
| 2 | Materiales uniaxiales (elástico, elastoplástico perfecto, bilineal con endurecimiento; después hormigón), secciones de fibra, barra no lineal por integración numérica, Newton con pasos de carga y control de desplazamiento; casos de barra elastoplástica, viga con rótula y sección P-M | F12-001, F12-002 | XL | 0, solver indefinido | Planificado |
| 3 | Enlaces no lineales (gap, hook, fricción, aisladores, amortiguadores viscosos) y rótulas plásticas concentradas; casos de apertura/cierre y ciclo histéresis | F04-007, F12-003, F12-002 | L | 2 | Planificado |
| 4 | Grandes desplazamientos (corotacional), pandeo lineal y P-Delta en láminas; casos de viga-columna con gran giro y carga crítica de Euler | F12-004, F08-006 | L | 2, solver indefinido | Planificado |
| 5 | Historia temporal: modal lineal, integración directa lineal y no lineal, Newmark/HHT/Generalized-alpha, excitación de base y multi-apoyo, amortiguamiento; casos de oscilador y pórtico | F11-001..004 | XL | 2 | Planificado |
| 6 | Láminas y sólidos no lineales: secciones por capas con materiales uniaxiales, membrana/placa no lineales, sólidos si el perfil lo pide | F03-004..006, F12-001 | XL | 2 | Planificado |
| 7 | Construcción por etapas, fluencia, retracción y pérdidas de pretensado | F13-001..003 | L | 2, 6 | Planificado |
| 8 | Pushover con control de desplazamiento/arco, estado estacionario, PSD, FNA, fuerza objetivo y cargas móviles | F12-005, F14-001..005, F15-001..003 | XL | 2, 5 | Planificado |

Tamaño relativo: S pequeño, M medio, L grande, XL muy grande. Las fases 2 y 5 son las de mayor impacto para acercarse al alcance no lineal de OpenSees; la 2 es prerrequisito de casi todas las demás.

## Decisiones pendientes y riesgos

1. **Solver indefinido/no simétrico:** bloquea materiales con tangente no definida positiva, pandeo y control por desplazamiento/arco. Opciones: MUMPS por FFI u otro backend; hay que revisar licencias y empaquetado en Windows/Linux.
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
