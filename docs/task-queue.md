# Cola de tareas del plan OpenSees

Estado de la integración (2026-12-21): esquema v21; 103/103 casos de verificación con ambos backends y 315 pruebas. Tareas 5, 6, 7, 8, 9, 10 y 11 completadas (decisiones 0045–0051); siguiente: tarea 12.

Bucle de trabajo: tomar la primera tarea `pendiente`, implementarla completa (modelo/validación, cálculo, prueba independiente, comparación externa si aplica, documentación y comprobaciones locales), pasarla a `hecho` en este archivo y en `docs/agent-state.md`, actualizar el PR y repetir con la siguiente. No se abre un PR nuevo apilado sobre otro: se sigue en la rama/PR activos hasta que se integren.

| # | Tarea | Fase | Fuente / base | Estado |
|---|---|---|---|---|
| 1 | P-Delta en barras (F08-005) | F1 | Propia, decisiones 0028 | Hecho |
| 2 | Materiales bilineal / elastoplástico perfecto y secciones de fibra (F12-001, F12-002 parcial) | F2 | Propia, decisión 0029 | Hecho |
| 3 | Barras solo tracción / solo compresión (F04-009) | F3 | PyNiteFEA 3.3.0 MIT, decisión 0031 | Hecho |
| 4 | Ley uniaxial asimétrica elástica (F12-001 parcial) | F2 | OOFEM `isoasymm1d.C` LGPL-2.1-or-later, decisión 0032 | Hecho |
| 4b | Secciones con I33/I22/J nulos (pórticos 2D) y guarda de cargas de vano sin rigidez | F0/F2 | Propia, decisión 0033 | Hecho |
| 4c | Mallado de áreas, láminas laminadas, áreas planas/axisimétricas y núcleo de sólido (T-001..T-005 de la cola por familias) | F0/F6 | Decisiones 0038–0041 y 0035–0037 | Hecho |
| 4d | Barras solo carga, sismo automático con W de nudos libres y excentricidad por diafragmas; contraste con 4 archivos reales | F0 | Decisiones 0042–0044 | Hecho |
| 5 | Rótulas plásticas concentradas y pushover adaptativo | F2/F3 | PyNiteFEA `Analysis._pushover_step`, `Section.SteelSection`, `Member3D.km` | Hecho (decisión 0045) |
| 6 | Control por desplazamiento y longitud de arco; backend indefinido/no simétrico | F1 | OOFEM `nlinearstatic.C`/`nrsolver`/`calmls` | Hecho (decisión 0046) |
| 7 | Pandeo lineal (F08-006) | F4 | OOFEM `linearstability.C` | Hecho (decisión 0047) |
| 8 | Grandes desplazamientos corotacionales y P-Delta con fibras (F12-004) | F4 | OOFEM `libeam3dnl.C`; OpenSees Corotational | Hecho (decisión 0048) |
| 9 | Materiales de hormigón, histéresis y daño (F12-001) | F2 | OOFEM `ConcreteMaterials/`, `mazarsmodel.C` | Hecho (decisión 0049) |
| 10 | Enlaces no lineales, cables y tendones (F04-007, F12-003, F05-001/002) | F3 | OpenSees `zeroLength`/`twoNodeLink`; OOFEM | Hecho (decisión 0050; parcial en amortiguadores viscosos) |
| 11 | Historia temporal lineal y no lineal (F11-001..004) | F5 | OOFEM `nlineardynamic.C`, `diidynamic.C`; OpenSees `Transient`/`Newmark`/`HHT` como oráculo | Hecho (decisión 0051; V-TH-001..006; multi-apoyo `n/a` en OpenSees) |
| 12 | Láminas por capas y sólidos no lineales (F03-004..007) | F6 | OOFEM `Shells/mitc4.C`, `shell7base.C` | Pendiente |
| 13 | Construcción por etapas, fluencia, retracción y pretensado (F13-001..003) | F7 | OOFEM | Pendiente |
| 14 | Brechas lineales: cargas proyectadas, temperatura, ejes locales de nudo, I23, links lineales (I22/J nulas ya hechas, decisión 0033) | F0 | Propia | Pendiente |
| 15 | Análisis avanzados: PSD/FNA/fuerza objetivo, cargas móviles, S2K no lineal, rendimiento (F14, F15, F19) | F8 | OOFEM `tm/EngineeringModels/` | Pendiente |

---

# Cola por familias (F03–F20 y F01–F02)

Fecha de la integración: 2026-12-19; base: 2026-11-17. Una línea por tarea, con id estable (`T-nnn`), requisito al
que sirve y criterio de cierre. Se marca `[x]` cuando la tarea cumple la puerta
de calidad del plan (`docs/plan-opensees.md`): modelo, cálculo, test
propio, caso independiente y documentación.

Las tareas ya empezadas llevan su estado en la línea. Las cantidades de arriba
son de `spec/features.csv` y se actualizan al cerrar cada tarea. Esta lista
y la tabla activa de arriba forman una única cola: la tabla activa ordena el
trabajo del plan OpenSees y esta sección conserva el detalle por requisito.

| Familia | Requisitos sin verificar | Tareas |
|---|---|---|
| F03 elementos | 5 | T-001 … T-012 |
| F04 restricciones y links | 4 | T-013 … T-018 |
| F05 cables y tendones | 2 | T-019 … T-022 |
| F06 cargas | 5 | T-023 … T-030 |
| F07 amortiguamiento y masa | 2 | T-031 … T-034 |
| F08 análisis lineal | 3 | T-035 … T-038 |
| F09 Ritz | 1 | T-039 … T-040 |
| F10 sismo | 3 | T-041 … T-045 |
| F11 historia | 0 | T-046 … T-053 (T-051 pendiente) |
| F12 no lineal | 5 | T-054 … T-062 |
| F13 etapas | 3 | T-063 … T-066 |
| F14 estado estacionario | 5 | T-067 … T-072 |
| F15 móviles | 3 | T-073 … T-076 |
| F16 combinaciones | 3 | T-077 … T-080 |
| F17 diseño | 7 | T-081 … T-089 |
| F18 resultados | 4 | T-090 … T-095 |
| F19 intercambio | 7 | T-096 … T-103 |
| F20 aplicación | 4 | T-104 … T-107 |
| F01–F02 modelo | 11 | T-108 … T-118 |
| Transversal | — | T-119 … T-124 |

## F03 — Elementos

- [x] **T-001** F03-005b — Elemento plano en el ensamblaje: 2 GDL/nudo, `AreaBehavior::Plane` y `Axisymmetric`; ADR sobre los 4 GDL que quedan libres. *Criterio*: el modelo resuelve un caso plano y el resto de GDL no aparece en el sistema. *Depende de*: —
- [x] **T-002** F03-005c — Núcleo axisimétrico de 4 nudos: peso `2πr`, `εθ = u/r`, 2 GDL/nudo. *Criterio*: *patch test* con `u = c r` y energía positiva. *Cumplido*: 7 tests en `axisym.rs` (commit `e9e1fe1`). *Depende de*: —
- [x] **T-003** F03-005c — Axisimétrico en el ensamblaje y cargas (presión por nudos, peso propio, velocidad angular) y filtrado de las resultantes globales (ADR 0041, esquema v14). *Criterio*: validación, sujeción y análisis medidos en tests propios; las comparaciones con tolerancia (Lamé, disco) las abre T-004. *Cumplido*: 8 tests nuevos (2 validación de esquema, 1 sujeción, 3 análisis, más los del núcleo) y los 67 casos siguen pasando en faer y skyline. *Depende de*: T-001, T-002
- [x] **T-004** F03-005 — Casos de verificación de planos y axisimétricos (franja a tracción, Lamé, disco). *Criterio*: `verification/cases/` con referencia independiente y dos backends. *Cumplido*: `V-PLANE-001` (franja 2 × 1 a tracción, 16 comprobaciones, solución exacta), `V-AXI-001` (cilindro de pared gruesa contra Lamé, 15) y `V-AXI-002` (disco sólido girando con los extremos sujetos, 18), los tres con su cerrado en `tools/gen_cases.py`; 77/77 casos con `faer` y `skyline` tras la integración y `check_cases.py` sin diferencias. `mesh-convergence-v1` gana `Pa` en `atol`, que las tensiones axisimétricas no tenían. *Depende de*: T-003
- [x] **T-005** F03-006 — Núcleo de sólido de 8 nudos: `D` 3D isótropa, 2×2×2 Gauss. *Criterio*: *patch test* 3D y 6 modos rígidos. *Cumplido*: 6 tests en `solid.rs` (commit `48f0b90`): campo lineal completo (con cortantes) a cuatro puntos de un hexaedro distorsionado, simetría y energía positiva, los 6 modos rígidos sin fuerza, volúmenes nodales de una caja y de un elemento afín, y el orden invertido con su jacobiano negativo. Los ítems de la puerta que faltan (aceptación en el modelo, caso en `verification/cases/`, `features.csv`) los abre T-006 y T-007. *Depende de*: —
- [ ] **T-006** F03-006 — Sólido en el ensamblaje: 3 GDL/nudo, malla de áreas con volumen, caras y cargas. *Criterio*: un bloque resuelve y las reacciones cierran. *Depende de*: T-005
- [ ] **T-007** F03-006 — Casos: tracción, cortante y Lamé en 3D. *Criterio*: `V-SOL-*` con dos backends. *Depende de*: T-006
- [ ] **T-008** F03-007 — Leyes no lineales de sólidos (bilineal, perfectamente plástica) con commit/revert. *Criterio*: bloque a compresión contra el resorte equivalente. *Depende de*: T-006, T-054
- [ ] **T-009** F03-004 — Acoplamiento `b ≠ 0` en láminas: membrana y placa acopladas. *Criterio*: ADR y caso con una pila asimétrica. *Depende de*: —
- [ ] **T-010** F03-004 — Placa laminada bajo carga con malla: caso de convergencia con `D` de capas. *Criterio*: caso con tolerancia de malla declarada. *Depende de*: —
- [ ] **T-011** F03-001/002 — Decidir si hace falta una formulación delgada (Kirchhoff) propia o basta MITC4/MITC3. *Criterio*: ADR con la comparación medida. *Depende de*: T-120
- [ ] **T-012** F03-001 — Triángulo: rigidez en flexión en su plano y mallas finas en muros. *Criterio*: diagnóstico medido y ADR (o nueva formulación). *Depende de*: —

## F04 — Restricciones, offsets y links

- [ ] **T-013** F04-004 — Puntos cardinales y zonas rígidas por factor. *Criterio*: reacción y desplazamiento de una viga con zona rígida contra la teoría. *Depende de*: —
- [ ] **T-014** F04-005 — Restricciones locales (por excentricidad y dirección). *Criterio*: caso con apoyo inclinado. *Depende de*: —
- [ ] **T-015** F04-005 — Weld (soldadura rígida entre nudos). *Criterio*: dos barras con weld y su equivalente. *Depende de*: —
- [x] **T-016** F04-007 — Links lineales (rigidez axial, de cortante y rotacional). *Criterio*: dos nudos con link y su resorte equivalente. *Cumplido*: `links[]` con componentes globales `Elastic` (V-LINK-001, OpenSees `zeroLength` match), `Gap`, `Hook` y `Bilinear` (decisión 0050). *Depende de*: —
- [ ] **T-017** F04-008 — Ejes locales de nudo. *Criterio*: cargas y resultados en los ejes del nudo. *Depende de*: —
- [ ] **T-018** F04 — Casos de verificación de todo lo anterior. *Criterio*: `verification/cases/` con dos backends. *Depende de*: T-013 … T-017

## F05 — Cables y tendones

- [x] **T-019** F05-001 — Núcleo y elemento de cable (geometría por tensión/flecha). *Criterio*: *patch test* y modos rígidos. *Cumplido*: `cable.rs` con rigidez axial `EA/L`, transversal `T0/L` y `T0` de `initial_tension` o sag parabólica; pruebas de patch test, traslación rígida y rigidez transversal (decisión 0050). *Depende de*: —
- [x] **T-020** F05-001 — Cargas equivalentes del cable y caso (catenaria o parábola, declarando la aproximación). *Criterio*: reacción en los apoyos. *Cumplido*: peso propio repartido en anclajes y V-CABLE-001 con reacciones `±H`, `+wL/2` y tracción `H` (decisión 0050). *Depende de*: T-019
- [x] **T-021** F05-002 — Tendones: geometría, anclajes y cargas equivalentes. *Criterio*: par de fuerzas en los anclajes. *Cumplido*: `tendons[]` con cargas equivalentes de anclajes y desviadores; V-TENDON-001/002 con reacciones opuestas y equilibrio (decisión 0050). *Depende de*: —
- [x] **T-022** F05 — Casos de cable y tendón. *Criterio*: `verification/cases/` con dos backends. *Cumplido*: V-CABLE-001, V-TENDON-001 y V-TENDON-002 pasan con `faer` y `skyline`; OpenSees `match` en tendones y `n/a` en cable (decisión 0050). *Depende de*: T-020, T-021

## F06 — Cargas

- [ ] **T-023** F06-008 — Temperatura uniforme y gradiente en barras, con `α`. *Criterio*: deformación y fuerza axial libre/impedida. *Depende de*: —
- [ ] **T-024** F06-008 — Deformación impuesta (curvatura y axial). *Criterio*: momento y fuerza equivalentes. *Depende de*: T-023
- [ ] **T-025** F06-009 — Cargas proyectadas sobre el área (presión sobre una superficie inclinada). *Criterio*: resultante y momento contra la proyección. *Depende de*: —
- [ ] **T-026** F06-011 — Transferencia de cargas de área a barras (tracción y flexión locales). *Criterio*: reacciones de una losa sobre sus vigas. *Depende de*: —
- [ ] **T-027** F06-010 — Generador sísmico por norma (peso, altura, cortante basal, distribución). *Criterio*: caso con pesos y alturas conocidos. *Depende de*: T-041
- [ ] **T-028** F06-010 — Generador de viento por norma (presión, altura, gustos). *Criterio*: caso con presión publicada. *Depende de*: —
- [ ] **T-029** F06-012 — Oleaje y otras cargas del perfil (Morison). *Criterio*: fuerza sobre un cilindro contra la fórmula. *Depende de*: —
- [ ] **T-030** F06 — Casos de carga (temperatura, proyectadas, transferencia, oleaje). *Criterio*: `verification/cases/` con dos backends. *Depende de*: T-023 … T-029

## F07 — Amortiguamiento y masa

- [ ] **T-031** F07-003 — Amortiguamiento modal (Zeta por modo). *Criterio*: caso con dos modos y amortiguamientos distintos. *Depende de*: —
- [ ] **T-032** F07-003 — Rayleigh (`α`, `β`) a partir de dos modos. *Criterio*: los dos modos elegidos quedan con el Zeta pedido. *Depende de*: —
- [ ] **T-033** F07-003 — Amortiguamiento por elemento (material y sección). *Criterio*: caso con amortiguamiento propio. *Depende de*: —
- [ ] **T-034** F07-002 — Masa consistente en barras (hoy sólo concentrada). *Criterio*: masa total y centro de masas exactos. *Depende de*: —

## F08 — Análisis lineal

- [x] **T-035** F08-005 — P-Delta (segundo orden por geometría). *Criterio*: columna con carga axial contra la teoría. *Cumplido*: rigidez geométrica de Hermite, V-PD-001/002 y decisión 0028. *Depende de*: —
- [x] **T-036** F08-006 — Pandeo lineal (autovalores de carga). *Criterio*: pilar de Euler y marco con su factor. *Cumplido*: `LoadCase::Buckling` (esquema v17, resultados v6) con `K φ = λ G φ` resuelto por iteración de subespacio en `struktal-math::eigen`; V-BUCK-001 (Euler en dos planos) y V-BUCK-002 (pórtico contra funciones de estabilidad continuas), ambos backends (decisión 0047). *Depende de*: T-035
- [x] **T-037** F08 — Casos de P-Delta y pandeo. *Criterio*: `verification/cases/` con dos backends. *Cumplido*: V-PD-001/002 y V-BUCK-001/002, todos `pass` con `faer` y `skyline`. *Depende de*: T-036
- [x] **T-038** F08-004 — Sistemas indefinidos y multiplicadores de Lagrange. *Criterio*: backend que resuelva indefinidos. *Cumplido*: `faer` LU disperso con pivoteo parcial por filas y equilibrado para indefinidas/no simétricas y `skyline` con LU denso de referencia; V-CTRL-001/002 usan sistemas aumentados no simétricos y 6 pruebas de backend (decisión 0046). *Depende de*: —

## F09 — Vectores Ritz

- [ ] **T-039** F09-002 — Vectores Ritz dependientes de carga. *Criterio*: los vectores reproducen la respuesta estática. *Depende de*: —
- [ ] **T-040** F09 — Caso de Ritz. *Criterio*: `verification/cases/` con dos backends. *Depende de*: T-039

## F10 — Sismo

- [ ] **T-041** F10-002 — Combinación direccional (X, Y y diagonal) y escala de aceleración. *Criterio*: caso con las tres direcciones. *Depende de*: —
- [ ] **T-042** F10-003 — Masa faltante y corrección de signos. *Criterio*: caso con masa no representada. *Depende de*: —
- [ ] **T-043** F10-001 — Métodos de combinación modal que faltan (GMC y otros). *Criterio*: caso con dos modos y correlación conocida. *Depende de*: —
- [ ] **T-044** F10 — Casos de sismo (direccional, escala, masa faltante). *Criterio*: `verification/cases/` con dos backends. *Depende de*: T-041, T-042
- [ ] **T-045** F10 — Contraste de signos y de la combinación espectral con SAP2000. *Criterio*: campaña con valores sin diferencias. *Depende de*: T-120

## F11 — Historia en el tiempo

- [x] **T-046** F11-001 — Historia modal lineal. *Criterio*: oscilador de 1 GDL contra la solución cerrada. *Cumplido*: `TimeHistory` modal con modos normalizados en masa y ζ uniforme, Newmark/HHT, `time_functions` lineales a trozos; `V-TH-001` (1 GDL) y `V-TH-003` (2 GDL acoplado) contra solución cerrada, ambos backends; OpenSees `match` en V-TH-001/003 (decisión 0051). *Depende de*: —
- [x] **T-047** F11-002 — Integración directa lineal (Newmark y HHT). *Criterio*: oscilador sin amortiguar y amortiguado. *Cumplido*: `TimeHistory` directo con Newmark/HHT y Rayleigh por masa o rigidez; `V-TH-002` (sin amortiguar, Newmark amortiguado ζ=0.05 y HHT α=-0.02) contra formas cerradas, ambos backends; OpenSees `match` en los tres casos (decisión 0051). *Depende de*: T-046
- [x] **T-048** F11 — Casos de historia lineal (1 y 2 GDL). *Criterio*: `verification/cases/` con dos backends. *Cumplido*: `V-TH-001`..`V-TH-005` cubren 1 y 2 GDL, modal/directo, base y multi-apoyo; todos pasan con `faer` y `skyline` (decisión 0051). *Depende de*: T-047
- [x] **T-049** F11-004 — Aceleración de base y excitación multi-apoyo. *Criterio*: caso con dos apoyos y su diferencia. *Cumplido*: `ground_acceleration` relativo `-M r a_g` y `support_motions` absolutos con acoplamiento `K_fp` y amortiguamiento de rigidez; `V-TH-004` (base directa/modal) y `V-TH-005` (dos apoyos opuestos con dos enlaces) contra soluciones cerradas, ambos backends (decisión 0051). *Depende de*: T-047
- [x] **T-050** F11-003 — Integración directa no lineal. *Criterio*: caso con material no lineal. *Cumplido*: Newton directo con materiales de fibra y enlaces `Gap`/`Hook`/`Bilinear` y estado confirmado solo al aceptar el paso; `V-TH-006` (barra de fibra `Bilinear` perfectamente plástica bajo escalón) contra la solución por tramos, ambos backends; OpenSees `match`; prueba unitaria con enlace bilineal (decisión 0051). *Depende de*: T-054
- [ ] **T-051** F11 — Persistencia de resultados de historia. *Criterio*: leer un caso largo por bloques. *Depende de*: T-092. *Pendiente*: `CaseResult.history` emite las muestras completas en el JSON; no hay lectura/escritura por bloques (seguirá con F18-010/T-092).
- [x] **T-052** F11 — Casos de aceleración de base y multi-apoyo. *Criterio*: `verification/cases/`. *Cumplido*: `V-TH-004` y `V-TH-005` (decisión 0051); OpenSees `match` en V-TH-004 y `n/a` en multi-apoyo. *Depende de*: T-049
- [x] **T-053** F11 — Casos de historia no lineal. *Criterio*: `verification/cases/`. *Cumplido*: `V-TH-006` (decisión 0051); OpenSees `match`. *Depende de*: T-050

## F12 — No lineal

- [ ] **T-054** F12-001 — Materiales uniaxiales (acero y hormigón) con commit/revert. *Criterio*: tracción, compresión y descarga contra el resorte equivalente. *Parcial*: Bilinear (con ablandamiento lineal para hardening negativo), ElasticPerfectlyPlastic, AsymmetricElastic (V-NL-001/002, V-MAT-001, V-CTRL-001/002, decisiones 0029, 0032 y 0046), Concrete (envolvente de hormigón e histéresis de descarga/recarga, V-CONC-001) y Mazars (daño escalar reducido de OOFEM, V-MAZ-001, decisión 0049); faltan Steel02, Hysteretic genérico y ElasticPPGap. *Depende de*: —
- [x] **T-055** F12-002 — Rótulas plásticas (momento y axial). *Criterio*: viga con rótula contra el mecanismo plástico. *Cumplido*: rótulas concentradas en extremos con `sections[].plastic` y `LoadCase::Pushover` adaptativo (PyNiteFEA, decisión 0045), V-PUSH-001 contra la superficie P-M; 5 pruebas de plasticidad, 2 de análisis y 4 de validación. *Depende de*: T-054
- [ ] **T-056** F12-002 — Interacción P-M-M. *Criterio*: sección con su superficie de interacción. *Parcial*: plasticidad distribuida con fibra (V-NL-002) y superficie concentrada `SteelSection.Phi/G` P-M-M (V-PUSH-001, decisión 0045); las leyes de fibra admiten hormigón histéretico y daño Mazars desde la decisión 0049, pero faltan ciclos de rótulas concentradas y superficies personalizadas. *Depende de*: T-055
- [x] **T-057** F12-003 — Links no lineales: gap y hook. *Criterio*: ciclo de carga con apertura y cierre. *Cumplido*: leyes `Gap`/`Hook` en `links[]` con V-LINK-002 (apertura/cierre en compresión y tracción) y pruebas unitarias de ciclo reversible; `Bilinear` añade histéresis con energía disipada (decisión 0050). *Depende de*: —
- [ ] **T-058** F12-003 — Fricción, aisladores y amortiguadores no lineales. *Criterio*: ciclo con histeresis conocida. *Parcial*: fricción/aislador bilineal con `Bilinear` (V-LINK-003, ciclo unitario con energía disipada); faltan amortiguadores viscosos y fricción dependiente de velocidad, que requieren historia temporal (decisión 0050). *Depende de*: T-057
- [x] **T-059** F12-004 — Grandes desplazamientos (corotacional) y P-Delta con fibras. *Criterio*: columna con su pandeo aproximado. *Cumplido*: `geometric: Corotational` (esquema v18, resultados v7) con tríada media nodal, tangente consistente por números duales y pasos con recorte adaptativo; P-Delta con secciones de fibra; V-CORO-001 (gran giro contra arco circular), V-CORO-002 (P-Delta con fibras contra funciones de estabilidad) y V-CORO-003 (fibra elastoplástica corotacional contra suma de fibras), ambos backends y decisión 0048. *Depende de*: T-035
- [ ] **T-060** F12-005 — Pushover con control de carga y de desplazamiento. *Criterio*: curva capacidad de un marco. *Parcial*: control de carga adaptativo con rótulas concentradas hecho (decisión 0045, V-PUSH-001); control por desplazamiento y longitud de arco hecho en `NonlinearStatic` con materiales/fibras (decisión 0046, V-CTRL-001/002), pero el `Pushover` concentrado sigue solo por control de carga; P-Delta en el pushover concentrado sigue pendiente. *Depende de*: T-055
- [ ] **T-061** F12 — Casos de no linealidad (material, rótula, links). *Criterio*: `verification/cases/`. *Parcial*: V-NL, V-MAT, V-CONC, V-MAZ, V-CTRL, V-PUSH y V-LINK-001/002/003; faltan casos de amortiguadores viscosos y ciclos estructurales (decisión 0050). *Depende de*: T-054 … T-058
- [ ] **T-062** F12 — Casos de grandes desplazamientos y pushover. *Criterio*: `verification/cases/`. *Parcial*: V-CORO-001/002/003 cubren corotacional y P-Delta con fibras (decisión 0048) y V-PUSH-001 el pushover concentrado; falta el control por desplazamiento/arco en `Pushover` concentrado. *Depende de*: T-059, T-060

## F13 — Etapas y tiempo

- [ ] **T-063** F13-001 — Construcción por etapas (activación de elementos y cargas). *Criterio*: pórtico por etapas contra el análisis lineal equivalente. *Depende de*: —
- [ ] **T-064** F13-002 — Fluencia, retracción y envejecimiento. *Criterio*: una viga con las tres deformaciones. *Depende de*: T-063
- [ ] **T-065** F13-003 — Pérdidas de pretensado (instantáneas y diferidas). *Criterio*: fuerza en el tendón tras las pérdidas. *Depende de*: T-021
- [ ] **T-066** F13 — Casos de etapas y tiempo. *Criterio*: `verification/cases/`. *Depende de*: T-064, T-065

## F14 — Estado estacionario

- [ ] **T-067** F14-001 — Respuesta en estado estacionario (sinusoidal). *Criterio*: oscilador de 1 GDL con la amplitud cerrada. *Depende de*: —
- [ ] **T-068** F14-002 — PSD (densidad espectral de respuesta). *Criterio*: caso con espectro de entrada conocido. *Depende de*: T-067
- [ ] **T-069** F14-003 — FNA (análisis no lineal rápido, FNA). *Criterio*: caso con un link no lineal. *Depende de*: T-058, T-067
- [ ] **T-070** F14-004 — Fuerza objetivo (target force). *Criterio*: fuerza hallada por iteración. *Depende de*: T-067
- [ ] **T-071** F14-005 — Casos hiperestáticos. *Criterio*: caso con redundancia conocida. *Depende de*: T-067
- [ ] **T-072** F14 — Casos de estado estacionario. *Criterio*: `verification/cases/`. *Depende de*: T-068 … T-071

## F15 — Cargas móviles

- [ ] **T-073** F15-001 — Carriles, vehículos y clases. *Criterio*: caso con un camión de peso conocido. *Depende de*: —
- [ ] **T-074** F15-002 — Líneas de influencia (Müller-Breslau). *Criterio*: ordenada y momento de una viga continua. *Depende de*: —
- [ ] **T-075** F15-002 — Búsqueda de extremos sobre la línea. *Criterio*: posición del máximo contra la ordenada. *Depende de*: T-074
- [ ] **T-076** F15 — Casos de móviles. *Criterio*: `verification/cases/`. *Depende de*: T-073 … T-075

## F16 — Combinaciones

- [ ] **T-077** F16-003 — SRSS y suma absoluta. *Criterio*: caso con dos modos. *Depende de*: —
- [ ] **T-078** F16-004 — Rango de resultados y combinaciones con casos no lineales. *Criterio*: caso con una combinación no lineal. *Depende de*: T-077
- [ ] **T-079** F16-005 — Combinaciones normativas automáticas. *Criterio*: caso con los coeficientes de la norma. *Depende de*: T-078
- [ ] **T-080** F16 — Casos de combinaciones. *Criterio*: `verification/cases/`. *Depende de*: T-077 … T-079

## F17 — Diseño

- [ ] **T-081** F17 — Inventario de normas y ediciones (qué se soporta y con qué criterio). *Criterio*: tabla en `docs/`. *Depende de*: —
- [ ] **T-082** F17-001 — Diseño de acero (capacidad y ratios). *Criterio*: ejemplo publicado de la norma. *Depende de*: T-081
- [ ] **T-083** F17-002 — Diseño de hormigón de barras. *Criterio*: ejemplo publicado. *Depende de*: T-081
- [ ] **T-084** F17-003 — Diseño de aluminio. *Criterio*: ejemplo publicado. *Depende de*: T-081
- [ ] **T-085** F17-004 — Conformado en frío. *Criterio*: ejemplo publicado. *Depende de*: T-081
- [ ] **T-086** F17-005 — Diseño de áreas y láminas de hormigón. *Criterio*: ejemplo publicado. *Depende de*: T-081
- [ ] **T-087** F17-006 — Selección automática de secciones con reanálisis. *Criterio*: caso que converge a la sección esperada. *Depende de*: T-082
- [ ] **T-088** F17-007 — Longitudes de pandeo y arriostramientos de diseño. *Criterio*: caso con longitud efectiva conocida. *Depende de*: T-036
- [ ] **T-089** F17 — Casos de diseño. *Criterio*: `verification/cases/` con ejemplos publicados. *Depende de*: T-082 … T-088

## F18 — Resultados

- [ ] **T-090** F18-007 — Tablas de resultados con nombres y formato. *Criterio*: tabla comparable con la salida de referencia. *Depende de*: —
- [ ] **T-091** F18-008 — Section cuts. *Criterio*: cortante y momento de un corte contra la suma de piezas. *Depende de*: —
- [ ] **T-092** F18-010 — Persistencia por bloques de historias largas. *Criterio*: leer y escribir un caso de muchos pasos. *Depende de*: —
- [ ] **T-093** F18-009 — Tensiones y resultantes en láminas y sólidos. *Criterio*: tensiones en un punto de una lámina y de un sólido. *Depende de*: T-005
- [ ] **T-094** F18-003 — Signos de P, V2, V3, T, M2, M3 frente a SAP2000. *Criterio*: campaña sin diferencias. *Depende de*: T-120
- [ ] **T-095** F18 — Casos de resultados (section cuts, tensiones, tablas). *Criterio*: `verification/cases/`. *Depende de*: T-090 … T-093

## F19 — Intercambio

- [ ] **T-096** F19-003 — Exportación S2K desde el modelo. *Criterio*: el archivo se reimporta y da el mismo modelo. *Depende de*: —
- [ ] **T-097** F19-003 — Round-trip ejecutado en SAP2000. *Criterio*: campaña con el build definido. *Depende de*: T-096, T-120
- [ ] **T-098** F19-004 — Puente OAPI en proceso Windows separado. *Criterio*: una llamada de ida y vuelta. *Depende de*: —
- [ ] **T-099** F19-005 — API Python (PyO3). *Criterio*: un caso resuelto desde Python. *Depende de*: —
- [ ] **T-100** F19-006 — Capa compatible con scripts OAPI existentes. *Criterio*: un script de ejemplo sin cambios. *Depende de*: T-098
- [ ] **T-101** F19-007 — IFC. *Criterio*: un modelo de ida y vuelta. *Depende de*: —
- [ ] **T-102** F19-008 — DXF. *Criterio*: un modelo de ida y vuelta. *Depende de*: —
- [ ] **T-103** F19-009 — Lectura directa de `.sdb`. *Criterio*: documentación de la ruta independiente. *Depende de*: bloqueado

## F20 — Aplicación

- [ ] **T-104** F20-002 — Edición gráfica y tabular con deshacer. *Criterio*: una operación que se deshace y rehace. *Depende de*: —
- [ ] **T-105** F20-003 — Proceso de cálculo aislado con cancelación. *Criterio*: un cálculo largo que se cancela sin dejar el proceso colgado. *Depende de*: —
- [ ] **T-106** F20-004 — Visor de resultados e informes. *Criterio*: informe con las tablas de T-090. *Depende de*: T-090
- [ ] **T-107** F20-005 — Instalador en PC limpia. *Criterio*: instalar y ejecutar un caso. *Depende de*: —

## F01–F02 — Modelo

- [ ] **T-108** F01-004 — Sistemas de coordenadas adicionales y rejillas. *Criterio*: caso con un sistema auxiliar. *Depende de*: —
- [ ] **T-109** F01-005 — Grupos y selecciones. *Criterio*: resultados por grupo. *Depende de*: —
- [ ] **T-110** F01-011 — Unidades de masa, tiempo y temperatura. *Criterio*: un modelo en otras unidades da el mismo resultado. *Depende de*: —
- [ ] **T-111** F02-004 — Modificadores de rigidez, masa y peso. *Criterio*: viga con y sin modificadores. *Depende de*: —
- [ ] **T-112** F02-005 — Secciones variables (no prismáticas). *Criterio*: viga cónica contra la teoría. *Depende de*: —
- [ ] **T-113** F02-006 — Secciones definidas por el usuario. *Criterio*: sección general con sus propiedades. *Depende de*: —
- [ ] **T-114** F02-009 — Ejes locales avanzados (vector de referencia y plano). *Criterio*: barra con eje local explícito. *Depende de*: —
- [ ] **T-115** F02-002 — Secciones que faltan (T, canal, ángulo, tablas). *Criterio*: propiedades de la sección contra el cálculo. *Depende de*: T-113
- [ ] **T-116** F02-010 — Biblioteca de materiales y propiedades dependientes de materiales. *Criterio*: un material de la biblioteca en un caso. *Depende de*: —
- [ ] **T-117** F02-007/008 — Ejes locales por defecto y ángulo frente a SAP2000. *Criterio*: campaña sin diferencias. *Depende de*: T-120
- [ ] **T-118** F02 — Casos de todo lo anterior. *Criterio*: `verification/cases/` con dos backends. *Depende de*: T-108 … T-117

## Transversal

- [ ] **T-119** F03-008 — Caso formal del mallado de áreas: un *patch test* que no dependa de la capa límite de taladro. *Criterio*: caso en el banco. *Depende de*: T-010
- [ ] **T-120** — Build exacto de SAP2000 (Help → About) y constancia. *Criterio*: decisión del mantenedor y `verification/oracle/`. *Depende de*: bloqueado por decisión
- [ ] **T-121** — Actualizar `docs/oracle-coverage.md` cada vez que un caso deja de ser `oracle_pending`. *Criterio*: matriz con la casilla pasada. *Depende de*: cada tarea
- [ ] **T-122** — Revisar `docs/compatibility-report.md` al cerrar cada familia. *Criterio*: la familia pasa de "parcial" a lo que toque. *Depende de*: cada tarea
- [ ] **T-123** — Mantener el banco: `gen_cases.py` determinista, `struktal verify` con dos backends y CI verde. *Criterio*: 0 diferencias y 0 fallos. *Depende de*: cada tarea
- [ ] **T-124** — Publicar cada cierre como commit en la rama y PR, con parche en `patches-struktal/`. *Criterio*: PR con CI verde. *Depende de*: cada tarea
