# 0051 — Historia temporal lineal y no lineal (F11-001..004)

Fecha: 2026-12-21. Estado: aceptada.

## Origen

Tarea 11 de `docs/task-queue.md`: historia temporal modal lineal, integración directa lineal con Newmark/HHT, integración directa no lineal con materiales y enlaces no lineales, aceleración de base uniforme y excitación multi-apoyo con funciones temporales. Se tomaron como referencia conceptual OOFEM `nlineardynamic.C`/`diidynamic.C` (planteamiento de integración y gestión del estado) y las órdenes `Transient`, `Newmark`, `HHT` y `uniformExcitation` de OpenSees (usadas además como segunda opinión externa en `tools/compare_engines.py`). No se copió código de ninguno de los dos proyectos: la formulación, el modelo, la validación, el cálculo y los resultados se implementan desde cero en `crates/struktal-core/src/model.rs`, `crates/struktal-core/src/validate.rs`, `crates/struktal-analysis/src/linear_static.rs` y `crates/struktal-analysis/src/results.rs`.

## Modelo (esquema v21)

- **Funciones temporales `time_functions[]`**: `{ name, points: [[t, value], …] }`, con puntos finitos, `t >= 0` estrictamente crecientes y al menos uno. `value` es interpolación lineal a trozos, constante fuera del intervalo de puntos; `slope` es la pendiente del segmento que contiene `t` (0 fuera del intervalo y en el último punto). Los valores están en SI y no dependen de las unidades de fuerza/longitud del modelo: multiplicadores de carga adimensionales, aceleraciones de base en `m/s²`, desplazamientos o giros impuestos en `m` o `rad`. `dt` está en segundos.
- **`LoadCase::TimeHistory`**:
  `{ type: "TimeHistory", name, dt, steps, method?, integrator?, damping?, modal_damping?, modes?, loads?, load_function?, ground_acceleration?, support_motions?, max_iterations?, tolerance? }`.
  - `dt > 0` y `steps >= 1`: se registran muestras en `t = 0, dt, …, steps · dt`.
  - `method`: `"direct"` (por defecto) o `"modal"`.
  - `integrator`: `{"kind":"Newmark","gamma":0.5,"beta":0.25}` (por defecto, aceleración media) o `{"kind":"Hht","alpha":…}` con `alpha` en `[-1/3, 0]` y coeficientes estándar `gamma = 0.5 - alpha`, `beta = (1 - alpha)^2/4`.
  - `damping`: Rayleigh `C = damping.mass · M + damping.stiffness · K` para `method: "direct"` (coeficientes `>= 0`); en el camino no lineal la `K` es la rigidez elástica inicial ensamblada.
  - `modal_damping` (por defecto 0.05, en `[0,1)`): cociente de amortiguamiento uniforme por modo para `method: "modal"`. `modes` (por defecto 1) es el número de modos solicitados. Con método modal no se admite `damping` de Rayleigh distinto de cero.
  - `loads`: patrones de carga de referencia `{pattern, scale}` multiplicados por `load_function` (constante 1 si se omite).
  - `ground_acceleration`: `{axis: "X"|"Y"|"Z", function}`; aceleración uniforme del suelo en `m/s²`, tratada en coordenadas relativas `-M r a_g(t)`.
  - `support_motions`: `[{joint, component, function}]`; desplazamientos o giros impuestos en componentes libres de apoyos restringidos, con función temporal en `m` o `rad`. Un componente no puede repetirse; no se combinan con `ground_acceleration`; solo con método directo y modelo lineal.
  - `max_iterations` (por defecto 50) y `tolerance` (por defecto 1e-10): Newton del camino no lineal.
- **Validación:** nombre único de función temporal; referencias existentes a funciones y patrones; al menos una excitación (`loads`, `ground_acceleration` o `support_motions`); no se admite `joint_displacements` en modelos con casos temporales (se usan `support_motions`); el método modal exige un modelo lineal (sin materiales ni enlaces no lineales), `modes >= 1` y amortiguamiento de Rayleigh nulo; los apoyos con movimiento prescrito deben estar restringidos; sin apoyos prescritos en método modal ni con modelo no lineal; las barras solo tracción/compresión siguen exigiendo solo `NonlinearStatic`. Los enlaces no lineales (`Gap`, `Hook`, `Bilinear`) pueden usarse en `TimeHistory` directo o en `NonlinearStatic` con `geometric: "None"`, no en modal. Los enlaces y cables se admiten en `TimeHistory` además de los casos estáticos lineales/modales ya soportados.
- **Resultados (`results_schema_version = 9`):** `CaseResult.history: Option<TimeHistoryResult>` en casos temporales, con `dt`, `steps`, `method`, `integrator` y `joints[]` (`joint`, `displacement`, `velocity`, `acceleration`: un vector `[6]` global por muestra, `steps + 1` muestras). `joints`, `frames`, `areas`, `links` y `cables` del caso reportan el estado final en `t = steps · dt` con las cargas finales. `checks` no se rellena en historia temporal (la comprobación de equilibrio estático no aplica; las pruebas unitarias y los casos verifican la respuesta contra soluciones cerradas). `verify` admite `history_displacement`, `history_velocity` y `history_acceleration` con entidad = nudo, componente global y `step` obligatorio (índice entero 0-based).
- **Migración:** los archivos v1–v20 sin `time_functions` ni casos `TimeHistory` migran sin cambios. Un archivo anterior a v21 que contenga `time_functions` no vacío o un caso `TimeHistory` se rechaza con `NewerField` nombrando el campo.

## Cálculo

### Funciones temporales y excitaciones

- Cada evaluación `f(t)` de una función es lineal a trozos y queda constante fuera de sus puntos. `load_function` multiplica todos los patrones de `loads` del caso; las excitaciones de base y los movimientos de apoyo no se escalan con `load_function`.
- La carga externa reducida es la del ensamblaje lineal de referencia (cargas nodales, de vano, de área, peso propio, tendones, enlaces lineales y cables) proyectada con `DofMap`, más `-M r a_g(t)` en aceleración de base y los términos de apoyo prescrito `-K_fp p(t)` y `-a1 K_fp ṗ(t)` (este último con amortiguamiento de rigidez de Rayleigh), incluyendo el acoplamiento de enlaces y cables al apoyo. En el camino lineal se resta además la fuerza interna inicial de los cables `f0`; en el camino no lineal la incluye el vector interno evaluado.
- Las condiciones iniciales son desplazamiento y velocidad nulos. La aceleración inicial sale de `M a(0) = f(0) - f_int(0)`: con masa concentrada diagonal se divide por cada GDL con masa (los GDL sin masa parten de aceleración cero); con matriz de masa acoplada se factoriza si es posible y, si no, el caso termina en error explícito.

### Integración directa lineal

- Se ensambla `C = a_m M + a_k K` y se factoriza una sola vez la matriz efectiva constante
  `A = c0 M + (1+α) γ/(β dt) C + (1+α) K`, con `c0 = 1/(β dt²)`, `c1 = 1/(β dt)`, `c2 = 1/(2β) - 1`.
- En cada paso, con aceleración y velocidad de Newmark y el esquema HHT general (`α = 0` es Newmark):
  `M a_{n+1} + (1+α) C v_{n+1} - α C v_n + (1+α) K u_{n+1} - α K u_n = (1+α) f_{n+1} - α f_n`.
  Se resuelve `u_{n+1}`, se recuperan `a_{n+1} = c0 u_{n+1} + a_const` y `v_{n+1} = v_base + γ/(β dt) u_{n+1}`, y se avanza. No se usa amortiguamiento numérico oculto: HHT lleva el `α` pedido y Newmark promedio de aceleración no amortigua.
- La matriz efectiva se factoriza con el backend elegido y presupuesto de memoria; singularidad o pérdida de definición positiva se reportan como error/mecanismo.

### Historia modal lineal

- Se resuelven los autovalores/autovectores de `K φ = λ M φ` con iteración de subespacio y los mismos criterios de residuo y modo perdido que el caso `Modal`. Los modos están normalizados en masa (`φᵀ M φ = 1`).
- Cada modo obedece `q̈ + 2 ζ ω q̇ + ω² q = φᵀ f(t)`, con `ζ = modal_damping` uniforme y término de Rayleigh nulo. El integrador Newmark/HHT se aplica escalarmente a cada modo; la respuesta se reconstruye con `u = Σ φ_i q_i`, `v = Σ φ_i q̇_i`, `a = Σ φ_i q̈_i`. El amortiguamiento modal es uniforme por modo (el ζ por modo es la tarea T-031 pendiente).

### Integración directa no lineal

- El camino no lineal es el de materiales con sección de fibra y/o enlaces `Gap`, `Hook` o `Bilinear`, con `geometric` implícitamente `None` (sin P-Delta ni corotacional en historia temporal). Newton resuelve en cada paso el residuo HHT completo
  `R(u) = M a + (1+α) C v - α C v_n + (1+α) f_int(u) - α f_int,n - ((1+α) f_{n+1} - α f_n) = 0`
  con tangente `J = c0 M + (1+α) γ/(β dt) C + (1+α) K_t`; si `J` no es definida positiva se factoriza como simétrica indefinida. Los estados de fibra y de enlace se confirman solo al aceptar el paso; un intento fallido no los modifica. Se aplica `max_iterations` y `tolerance` con residuo relativo L2 y sin recorte adaptativo ni búsqueda de línea.
- Los apoyos prescritos no se admiten con material o enlace no lineal. La aceleración de base sí se admite: entra como `-M r a_g(t)` en el lado derecho.

### Aceleración de base y multi-apoyo

- **Base uniforme:** se resuelve en coordenadas relativas al suelo, `M ü + C u̇ + f_int(u) = f_ext - M r a_g(t)`, con `r` la traslación rígida unitaria en el eje pedido proyectada por las restricciones. La historia reporta desplazamiento, velocidad y aceleración relativos (los apoyos quedan a cero).
- **Multi-apoyo:** se resuelve en coordenadas absolutas de los GDL libres con los GDL de apoyo prescritos `p(t)` y `ṗ(t)` (pendiente de la función lineal a trozos; aceleración nula entre nudos). Además de `-K_fp p` del ensamblaje de barras/áreas, se acoplan explícitamente los enlaces lineales y los cables tensos en los apoyos. La historia de un apoyo prescrito reporta `p(t)`, `ṗ(t)` y aceleración cero; la de los GDL libres es absoluta. El estado final usa las cargas y los apoyos en `t_final`.

## Verificación

- **Unitarias:** `validate.rs` (`TimeFunction`, esquema v21, migración/rechazos, referencias, unidades, restricciones de método/apoyos/enlaces, duplicados y errores de parámetros); `linear_static.rs` (oscilador de 1 GDL modal y directo contra la forma cerrada con ambos backends, Newmark amortiguado con Rayleigh y HHT, oscilador de 2 GDL acoplado modal/directo contra superposición modal, aceleración de base y multi-apoyo con enlaces, rampa lineal de carga, amortiguamiento modal uniforme, barra de fibra elastoplástica y enlace bilineal no lineales contra la solución por tramos, y error sin masa).
- **Casos nuevos (6):**
  - `V-TH-001` (F11-001): oscilador de 1 GDL con resorte a tierra y masa añadida, carga escalón, método modal sin amortiguamiento; comprueba desplazamiento, velocidad y aceleración en instantes con valores no nulos y el desplazamiento final. Pasa con `faer` y `skyline`; OpenSees `Newmark`/`Transient` coincide (`match`, 12 valores).
  - `V-TH-002` (F11-002): integración directa del mismo oscilador con Newmark sin amortiguar, Newmark con amortiguamiento de Rayleigh de rigidez (`ζ = 0.05`) y HHT `α = -0.02` amortiguado, contra las formas cerradas en dos instantes. Pasa con ambos backends y OpenSees coincide en los tres casos (`match`, 12 valores cada uno); la matriz de amortiguamiento de OpenSees se activa con `-doRayleigh` en `zeroLength`.
  - `V-TH-003` (F11-001/002): dos osciladores acoplados por un enlace elástico con dos modos (2 y 4 Hz), casos modal y directo contra la superposición modal cerrada en los dos nudos y dos instantes. Pasa con ambos backends y OpenSees coincide en ambos casos (`match`, 24 valores cada uno).
  - `V-TH-004` (F11-004, F11-001/002): aceleración de base uniforme constante sobre el oscilador de 1 GDL, casos directo y modal contra la respuesta relativa cerrada `u = -a_g/ω² (1 - cos ωt)`. Pasa con ambos backends y OpenSees coincide (`match`, 12 valores cada uno).
  - `V-TH-005` (F11-004): dos apoyos con desplazamientos prescritos opuestos (`±0.01 m`) conectados por dos enlaces elásticos a un nudo libre con masa; la diferencia de apoyos excita el oscilador. Comprueba el nudo libre en dos instantes, el estado prescrito de ambos apoyos y el desplazamiento final. Pasa con ambos backends; OpenSees no traduce el patrón multi-apoyo en este arnés (`n/a`).
  - `V-TH-006` (F11-003): barra de fibra con material `Bilinear` perfectamente plástico (`fy = 250 MPa`, `A = 0.001 m²`, `L = 2 m`) y masa de punta bajo carga escalón `1.5 Fy`; la referencia es la solución cerrada elástica hasta `uy`, seguida de aceleración constante `(F - Fy)/m`. Comprueba tres instantes, el desplazamiento final y la reacción `-Fy`. Pasa con ambos backends y OpenSees `Steel01` + `dispBeamColumn` coincide (`match`, 23 valores).
- Tolerancia nueva `time-history-v1`: `rtol = 5e-3`, con `atol` para `m`, `m/s`, `m/s²`, `N`, `N·m`, `J`, `s` y adimensional; el 0,5 % acota el error de discretización del integrador en el `dt` indicado y está fijado antes de evaluar, no es una tolerancia de compatibilidad comercial.
- El arnés `tools/oracles/opensees_runner.py` traduce casos temporales lineales/no lineales con funciones constantes y masas concentradas; `tools/compare_engines.py` da `match` en 9 casos de carga de V-TH-001..004 y V-TH-006 y `n/a` en V-TH-005 (apoyos prescritos). El oráculo externo es segunda opinión: la referencia de cada caso sigue siendo la solución cerrada.

## Límites

- Sin `Generalized-alpha`, condiciones iniciales distintas de cero, búsqueda de línea, variantes de Newton ni recorte adaptativo en historia no lineal; `max_iterations`/`tolerance` fijan el Newton completo.
- La historia temporal no admite geometría no lineal (`PDelta`/`Corotational`), barras solo tracción/compresión ni áreas/láminas/sólidos no lineales (las áreas actuales son lineales); los enlaces no lineales solo con `geometric: None`.
- El método modal usa un ζ uniforme y exige un modelo lineal; no admite movimientos prescritos de apoyo. La historia multi-apoyo es solo directa lineal; no hay entradas de aceleración de apoyo (solo desplazamientos/giros lineales a trozos con `ṗ` en tramos y aceleración nula entre nudos).
- Sin amortiguadores viscosos ni fricción dependiente de velocidad (T-058), sin persistencia por bloques de historias largas (T-051), sin S2K de casos temporales, sin `oracle_pending` SAP2000 resuelto.
