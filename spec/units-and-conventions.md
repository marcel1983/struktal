# Unidades y convenciones (perfil v1)

Estado: convenciones de struktal definidas y verificadas analíticamente. La correspondencia con SAP2000 está marcada como `oracle_pending` mientras no haya instalación de referencia.

## Unidades

- Internas: N, m, s, rad. Toda conversión ocurre una sola vez en `Model::to_si` (crate `struktal-core`), usando exponentes de fuerza y longitud (`Dim`).
- Entrada (esquema v1): fuerza `N, kN, MN, kgf, tonf, lbf, kip`; longitud `m, cm, mm, ft, in`. kgf/tonf usan g₀ = 9,80665 m/s².
- La unidad original se registra en el manifiesto (`input_units`); los resultados se emiten siempre en SI (`result_units`).
- Pendiente: masa, tiempo y temperatura (absoluta, incremento y gradiente por separado) — F01-011.

## Ejes globales y grados de libertad

- Ejes globales dextrógiros X, Y, Z; Z vertical hacia arriba. Gravedad = −Z.
- Orden por nudo: `UX, UY, UZ, RX, RY, RZ`; reacciones `FX, FY, FZ, MX, MY, MZ`. Giros positivos por la regla de la mano derecha.

## Ejes locales de barra

- Eje 1: de I a J.
- Barra no vertical: el plano 1-2 contiene Z global y el eje 2 tiene componente Z positiva.
- Barra vertical (sen del ángulo con Z < 1e-3): eje 2 = +X global.
- Eje 3 = 1 × 2. `angle_deg` gira 2 y 3 alrededor de 1 (mano derecha).
- Fuente: ayuda SAP2000 de ejes locales [S06]. **Umbral de verticalidad y signo del ángulo: oracle_pending.**
- Propiedades: I33 es la inercia respecto al eje 3 (flexión en el plano 1-2), I22 respecto al eje 2. As2 es el área de cortante para V2 (plano 1-2, junto con I33) y As3 para V3 (plano 1-3, junto con I22); 0 desprecia la deformación por cortante en ese plano (decisión 0007, equivalencia con SAP2000 oracle_pending).
- Los giros nodales son giros de la sección; con deformación por cortante no coinciden con la pendiente de la elástica.

## Fuerzas de extremo y acciones de sección

- `end_forces_local`: fuerzas que los nudos ejercen sobre el elemento, en ejes locales, `[I: F1 F2 F3 M1 M2 M3, J: …]`.
- Acciones de estación `[P, V2, V3, T, M2, M3]` (decisión 0003): componentes del vector fuerza/momento sobre la cara de corte positiva (normal +1), ejercidas por la parte más allá de x. P > 0 es tracción. Una carga puntual situada exactamente en x se excluye (valor inmediatamente antes).
- Consecuencia ejemplo: en una viga horizontal según +X (2 = +Z, 3 = −Y), un momento positivo M3 produce tracción en la fibra inferior (flexión positiva).
- **El mapeo a las convenciones de signo de SAP2000 para V2, V3, M2, M3 está pendiente de oráculo.** No se debe aplicar un cambio de signo sin un caso de referencia ejecutado.

## Liberaciones de extremo

- Componentes en ejes locales y en el orden [P, V2, V3, T, M2, M3] = DOF [u1, u2, u3, r1, r2, r3] de cada extremo.
- Resortes de fijación parcial: fuerza/longitud (P, V2, V3) y fuerza·longitud/rad (T, M2, M3); 0 = liberación total.
- `end_forces_local` y las acciones en estaciones se refieren a los extremos del elemento (después del resorte): en una componente liberada sin resorte valen 0. Las reacciones y el equilibrio de nudos usan la rigidez y las cargas condensadas.

## Offsets de extremo

- `offsets.i/j`: vectores en ejes globales del nudo al extremo del elemento. Longitud, ejes locales, cargas de vano y estaciones se refieren al tramo flexible entre extremos. Las zonas de offset son rígidas y sin peso (decisión 0010, oracle_pending).

## Diafragmas

- `axis` es la normal del plano. Con normal n y r desde la referencia: u = u_ref + θ n × r en el plano, y mismo giro alrededor de n. La traslación normal y los otros dos giros siguen libres en cada nudo (decisión 0011).

## Otras restricciones

- Body: u = u_ref + θ × r, mismo giro. Equal: componentes globales elegidas iguales, sin brazo (decisión 0011).

## Resortes y desplazamientos impuestos

- `springs`: en ejes globales; fuerza/longitud para traslaciones y fuerza·longitud/rad para giros. La reacción de un nudo incluye la fuerza del resorte, k (u_g − u), con el mismo signo que una reacción de apoyo: fuerza sobre el nudo.
- `joint_displacements`: longitud y radianes, escalados por el patrón. Solo sobre componentes con apoyo o con resorte (decisión 0012).

## Cargas en barras

- Uniforme: por unidad de longitud real del miembro, en toda la longitud. La opción proyectada es F06-009.
- Trapezoidal y momento repartido: por unidad de longitud real, lineales entre `rel_start` y `rel_end` de la longitud flexible (decisión 0014). Unidades: fuerza/longitud y fuerza·longitud/longitud.
- Momento concentrado: alrededor de `direction`, regla de la mano derecha. Como las cargas puntuales, uno situado exactamente en una estación no cuenta en ella.
- Las cargas en ejes globales se proyectan a ejes locales con la matriz de ejes de la barra.
- Cargas nodales equivalentes = −(reacciones de empotramiento exactas), con o sin deformación por cortante; los desplazamientos nodales son exactos para cargas uniformes y puntuales. En un plano con rigidez a flexión nula (`i22` o `i33` = 0) las reacciones de empotramiento de ese plano son nulas.
- Una sección general admite `i33`, `i22` o `j` nulos (p. ej. pórtico 2D con `i22 = j = 0`); si los grados correspondientes no están restringidos o ligados, el diagnóstico de mecanismos lo informa.

## Análisis no lineal: P-Delta (decisión 0028)

- Caso `NonlinearStatic` con `geometric: "PDelta"` (o `"None"`), `max_iterations` (por defecto 50) y `tolerance` (por defecto 1e-10). Esquema v9; los archivos anteriores con este tipo se rechazan.
- Solo barras: un caso P-Delta con áreas se rechaza. No entra en combinaciones todavía.
- Rigidez geométrica consistente de Hermite con el axil medio de cada barra (tracción positiva); se rearma y factoriza en cada iteración hasta que el cambio relativo L2 de los desplazamientos libres es `<= tolerance` (un paso por defecto). Con secciones de fibra (`geometric: "PDelta"`, decisión 0048) se admiten `steps` pasos iguales de carga con Newton; el axil de cada barra de fibra sale de sus fuerzas de extremo y se añade la misma rigidez geométrica a la tangente y a las fuerzas de extremo (también en las barras elásticas del modelo). Los casos P-Delta con fibras no admiten áreas, liberaciones, barras T/C ni control distinto de `Load`.
- Si la rigidez deja de ser definida positiva (pandeo o inestabilidad), el caso termina en `partial / physical_limit`; si no converge en `max_iterations`, en `error / numerical_non_convergence`. No se regulariza.
- Las acciones de estación y las fuerzas de extremo usan la rigidez total; el equilibrio se comprueba corrigiendo la resultante aplicada con la diferencia entre fuerzas internas totales y elásticas (en P-Delta con fibras, con la parte geométrica `K_g(N) u` de cada barra de fibra).
- Sin grandes desplazamientos en este camino (para eso está `Corotational`, decisión 0048), sin P-Delta en láminas y sin control por desplazamiento/arco en este camino (decisión 0046): ver `docs/plan-no-lineal.md`.

## Barras solo tracción / solo compresión (decisión 0031)

- `frames[].tension_only` y `frames[].compression_only`: excluyentes; solo en modelos con casos `NonlinearStatic` (`geometric: None` o `PDelta`). No se admiten con liberación del axil P ni con secciones de fibra.
- El cálculo itera el conjunto activo: una barra activa con axil del signo prohibido se desactiva; una inactiva se reactiva si su axil elástico de prueba desde los desplazamientos locales tiene el signo permitido. Tolerancia relativa 1e-9 de la mayor carga nodal. Una barra inactiva no aporta rigidez ni fuerzas. `max_iterations` limita las iteraciones del conjunto activo (y de P-Delta si se combinan).

## Materiales no lineales y secciones de fibra (decisión 0029)

- `materials[].nonlinear`: `Bilinear { yield_stress, hardening }` (endurecimiento cinemático lineal, `hardening = Et/E` en `(-1, 1)`; negativo es ablandamiento lineal, decisión 0046), `ElasticPerfectlyPlastic { yield_stress }`, `AsymmetricElastic` (decisión 0032), `Concrete` y `Mazars` (decisión 0049). Sin ley, el material es elástico. Las tensiones usan las unidades de tensión del modelo; `hardening` y las deformaciones son adimensionales.
- `sections[].fibers`: fibras `{ area, y, z }` con `y` en el eje local 2 y `z` en el eje local 3. La validación deriva `area = Σ A`, `i33 = Σ A y²`, `i22 = Σ A z²` y exige centro de gravedad en el origen. No se admite con `shape`; `j` es explícito y `as2 = as3 = 0` (elemento de fibra Euler–Bernoulli).
- Un caso `NonlinearStatic` con `geometric: "None"` y secciones de fibra usa Newton-Raphson con `steps` pasos iguales de carga (`λ = k/steps`), `max_iterations` por paso y convergencia por residuo relativo L2 `<= tolerance`. El estado plástico se confirma por fibra y punto de integración (5 puntos de Gauss–Legendre) al converger cada paso. `steps > 1` también se admite con `geometric: "PDelta"` y fibras (pasos de Newton con rigidez geométrica) y con `geometric: "Corotational"` (pasos de carga con recorte adaptativo; decisión 0048).
- El caso lineal con secciones de fibra usa las propiedades elásticas derivadas; el cálculo no lineal usa `materials[].nonlinear` en cada fibra. En el borde de fluencia la tangente devuelta es la plástica de la rama activa; en el interior elástico es `E` (decisión 0048).
- Limitaciones: sin `Steel02`, `Hysteretic` genérico, `ElasticPPGap` ni secciones mixtas; `control` distinto de `Load` solo con `geometric: None`; sin liberaciones en barras con fibras en el camino no lineal; sin asientos impuestos en ese camino; sin S2K de materiales no lineales.

## Hormigón, histéresis y daño de Mazars (decisión 0049)

- `materials[].nonlinear.kind: "Concrete"` (esquema v19): `compressive_strength` (`f_c > 0`), `peak_strain` (`eps_c0 > 0`), `residual_strength` (`0 <= f_cu <= f_c`), `ultimate_strain` (`eps_cu > eps_c0`), `unloading_slope_ratio` (`lambda` en `(0, 1]`), `tensile_strength` (`f_t >= 0`) y `tension_softening_modulus` (`E_ts > 0`). Las tensiones se convierten a SI con el factor de tensión; las deformaciones y proporciones no. El módulo inicial es `E0 = 2 f_c / eps_c0` y la validación exige que coincida con `materials[].e` (`1e-6` relativo).
- Envolvente de hormigón: compresión parabólica `-f_c (2r - r^2)` con `r = -eps/eps_c0` hasta `eps_c0`, ablandamiento lineal hasta `-f_cu` en `eps_cu` y meseta `-f_cu` después; tracción lineal con pendiente `E0` hasta `f_t`, ablandamiento lineal con pendiente `-E_ts` hasta tensión nula en `f_t/E0 + f_t/E_ts` y cero después. La descarga desde el máximo compresivo `c_max` usa una pendiente que degrada linealmente de `E0` en `eps_c0` a `lambda E0` en `eps_cu`, hasta tensión nula en la deformación residual `eps_p = -c_max - sigma_c(-c_max)/E_un(c_max) <= 0`; entre `eps_p` y cero no hay tensión y la recarga vuelve por la misma recta. La tracción descarga y recarga por la secante desde el origen hasta el máximo traccativo alcanzado, con la tangente de la rama activa y sin rigidez artificial en mesetas, zona abierta o fallo.
- `materials[].nonlinear.kind: "Mazars"` (esquema v19): `threshold_strain` (`e0 > 0`), `tensile_parameter` (`At` en `[0, 1]`), `tensile_rate` (`Bt > 0`), `compressive_parameter` (`Ac` en `[0, 1]`), `compressive_rate` (`Bc > 0`) y `beta > 0` (por defecto `1.06`). La deformación equivalente uniaxial es `kappa = eps` en tracción y `kappa = sqrt(2) nu |eps|` en compresión (contracción lateral de Poisson); `gt` y `gc` son las funciones de daño de OOFEM `MazarsMaterial` y `omega = max(omega_previo, omega_candidato)`; `sigma = (1 - omega) E eps`, con tangente consistente mientras crece el daño y secante `(1 - omega) E` al descargar. El daño es activo en tracción y compresión; no se usa la desactivación de compresión de la rama 1D de OOFEM.
- Estado confirmado por fibra y punto de integración: `FiberState` guarda `plastic_strain`, `compression_max`, `tension_max` y `damage`; se confirma solo al aceptar un paso (commit/revert). No se añaden campos de resultado: `results_schema_version` sigue en 7.
- Limitaciones: leyes locales sin parámetros de longitud característica; sin `Steel02`, `Hysteretic` genérico, `ElasticPPGap`, secciones mixtas ni S2K no lineal; sin carga cíclica en un caso estructural (los ciclos se verifican a nivel de material); `oracle_pending` frente a SAP2000.

## Control por desplazamiento y longitud de arco (decisión 0046)

- `LoadCase::NonlinearStatic.control` (esquema v16; omitido o `{ "type": "Load" }` es el comportamiento histórico): `{"type":"Load"}`, `{"type":"Displacement","joint","component","target"}` o `{"type":"ArcLength","psi","step_length","initial_step_length?","min_step_length","required_iterations","max_restarts"}`. Solo con `geometric: "None"`, sin barras solo tracción/compresión, liberaciones en barras de fibra ni asientos impuestos; se admite en barras lineales y de fibra. No se aplica al `LoadCase::Pushover` concentrado.
- `Displacement`: en cada paso `k = 1..steps` se prescribe el desplazamiento total `k/steps · target` del componente global indicado (nudo y componente libres) y se resuelve el factor de carga `λ` con Newton completo sobre el sistema aumentado `[K, -f_ref; e_cᵀ, 0]`. Convergencia por residuo relativo L2 `<= tolerance` y restricción relativa `<= tolerance`; los estados de fibra se confirman al final de cada paso.
- `ArcLength` (CALM de OOFEM): cada paso acepta un punto de equilibrio en la esfera `||Δu||² + (psi ||f_ref|| Δλ)² = ΔL²` alrededor del equilibrio anterior, con `delta_l` inicial `initial_step_length` (por defecto `step_length`), acotado por `[min_step_length, step_length]`. `psi` es una flexibilidad de referencia con unidades de longitud/fuerza en las unidades declaradas; se convierte a SI por longitud/fuerza junto con `target` y las longitudes de arco (longitud). El predictor usa `K δu = f_ref` y continúa el signo del incremento anterior (o `sign(δu·f_ref)` en el primer paso); si `K` es singular al inicio de un paso se reutiliza la dirección del incremento anterior. Los fallos de convergencia o factorización reinician con `ΔL/4` hasta `max_restarts`; agotados, `partial / physical_limit` si el sistema es singular y `error / numerical_non_convergence` si no converge. Tras un paso aceptado, `ΔL` se adapta con `req/it` si `it > req` y `(req/it)^(1/4)` si no, con `required_iterations = req` y `it` iteraciones del paso.
- Backends: `faer-sparse-ldlt` resuelve las matrices aumentadas no simétricas con LU disperso (pivoteo parcial por filas, equilibrado de filas, COLAMD) y las tangentes indefinidas con el mismo LU; `skyline-ldlt` usa un LU denso de referencia para clases no SPD. Ambos comprueban el presupuesto de memoria antes de factorizar; no hay regularización ni rigidez artificial.
- Resultados (`results_schema_version = 5`, ampliado a 6 en la decisión 0047, a 7 en la 0048 y a 8 en la 0050): `NonlinearResult.control` (`load`, `displacement`, `arc_length`), `load_factor`, `controlled_displacement` y `final_step_length` (siguiente longitud adaptada tras el último paso de arco). Las reacciones, estaciones y comprobaciones del estado final usan las cargas del caso multiplicadas por `load_factor`. `verify` admite `nonlinear_load_factor`, `nonlinear_controlled_displacement` y `nonlinear_final_step_length`.
- Limitaciones: sin búsqueda de línea, variantes de Newton, control por subconjunto de GDL (HPC) ni inercia en LU; sin P-Delta/pushover concentrado con control; sin importación S2K. El corotacional usa recorte adaptativo del paso de carga, no control por desplazamiento/arco (decisión 0048).

## Pandeo lineal (decisión 0047)

- `LoadCase::Buckling { name, loads, modes, tolerance }` (esquema v17): solución lineal estática de referencia bajo `loads`, axiles de barra `N_ref` (tracción positiva), matriz de tensión inicial `G = -K_g(N_ref)` con la rigidez geométrica de Hermite de las barras y autovalores positivos crecientes de `K φ = λ G φ`. `λ` es el factor multiplicador de las cargas de referencia del caso (equivalente al `w` de `K y = w K_sigma y` en OOFEM `LinearStability`); `modes` (entero `>= 1`) pide cuántos factores positivos y `tolerance` (por defecto 1e-10) es la tolerancia relativa del subespacio.
- Se admite en barras con rigidez elástica lineal (las secciones de fibra usan su rigidez elástica derivada; no intervienen leyes no lineales ni rótulas plásticas). La validación rechaza áreas, liberaciones de extremo, desplazamientos impuestos, barras T/C y combinaciones con casos de pandeo. Si la carga de referencia no produce rigidez geométrica positiva (solo tracción o axil nulo), el caso termina en error con `no positive buckling`; si hay menos modos positivos que los pedidos se devuelven los disponibles con aviso.
- El estado de referencia se reporta en `joints`, `frames` y `checks` del caso; `results_schema_version = 6` añade `CaseResult.buckling` (`modes[].load_factor`, `modes[].residual`, `modes[].shape`, `iterations`, `converged`). La forma modal se normaliza por la mayor traslación (o giro si no hay traslación). `verify` admite `buckling_load_factor` con entidad igual al número de modo (1-based).
- Limitaciones: sin post-pandeo, imperfecciones iniciales, plasticidad, láminas/sólidos ni S2K; oráculos externos `n/a`; `oracle_pending` frente a SAP2000.

## Grandes desplazamientos corotacionales y P-Delta con fibras (decisión 0048)

- `LoadCase::NonlinearStatic` admite `geometric: "Corotational"` (esquema v18) para barras 3D elásticas o con sección de fibra, con cargas nodales y resortes de nudo. La tríada local actual se obtiene de la cuerda deformada `e1 = d/Ln` y de la rotación media de los dos nudos (cuaternión medio normalizado) proyectada ortogonalmente a `e1`; el vector local contiene la elongación de cuerda `Δ = Ln − L0` en el GDL 6 y las rotaciones relativas de cada extremo respecto de la tríada actual en los GDL 3..5 y 9..11. La fuerza global es `Jᵀ f_local` y la tangente `Jᵀ k_local J + Σ f_i ∂²q_i/∂u²`, con derivadas de la cinemática por números duales de segundo orden.
- El cálculo corotacional es Newton por pasos de carga (los pasos aceptados se reportan en `NonlinearResult.steps`; puede haber más que los pedidos si hay recortes adaptativos). La factorización es SPD si puede y `SymmetricIndefinite` como respaldo; si ambas fallan por singularidad/no definición positiva el caso termina en `partial / physical_limit`; si no converge con el incremento mínimo, en `error / numerical_non_convergence`. No se añade rigidez residual.
- `results_schema_version = 7` mantiene `NonlinearResult.geometric` con el valor `"corotational"`. Los desplazamientos y reacciones son globales; `frames[].end_forces_local` y las estaciones se reportan en los ejes locales corotados actuales de cada tramo (en una barra subdividida cada tramo tiene su propia tríada), y las comprobaciones usan las fuerzas internas globales. Las cargas de vano y el peso propio no se admiten en corotacional (solo cargas nodales y resortes).
- Validación de `"Corotational"`: rechaza áreas, desplazamientos impuestos, `frame_loads`, peso propio, liberaciones, offsets, `load_only`, barras solo tracción/compresión y control distinto de `Load`. Las barras de fibra admiten pasos con `"PDelta"`; en ese camino se rechazan áreas, liberaciones, T/C y control distinto de `Load`.
- Limitaciones: sin láminas/sólidos, liberaciones, offsets, T/C, asientos, cargas de vano/peso propio ni control por desplazamiento/arco en corotacional; sin P-Delta en láminas ni en el `Pushover` de rótulas concentradas; sin imperfecciones iniciales, post-pandeo ni S2K no lineal; el logaritmo de rotación relativa por elemento supone ángulos relativos menores que π; `oracle_pending` frente a SAP2000.

## Enlaces, cables y tendones (decisión 0050)

- `links[]`: `{ name, i, j, components: [{ component, law }] }`, componentes en ejes globales `UX..RZ`; cada uno con una ley `Elastic { stiffness }`, `Gap { stiffness, gap }`, `Hook { stiffness, gap }` o `Bilinear { stiffness, yield_force, hardening }`. La rigidez es fuerza/longitud (traslaciones) o fuerza·longitud/rad (giros); `yield_force` fuerza o momento; `gap` longitud o radianes; `hardening` en `[0, 1)`. La fuerza interna en J es `F(Δ)` con `Δ = u_J − u_I` en esa componente y la de I es `−F`; `Gap` actúa en compresión para `Δ ≤ −gap`, `Hook` en tracción para `Δ ≥ gap`; `Bilinear` es endurecimiento cinemático con estado de deslizamiento plástico confirmado al aceptar el paso (decisión 0050). Los enlaces no elásticos exigen solo casos `NonlinearStatic` con `geometric: "None"`; los enlaces y cables se rechazan en P-Delta, corotacional, `Pushover` y `Buckling`.
- `cables[]`: `{ name, i, j, material, area, initial_tension?, sag? }`; como máximo uno de `initial_tension` y `sag`. La rigidez es axial `EA/L` y transversal `T0/L` (`A = (EA/L − T0/L) e1 e1ᵀ + (T0/L) I` en traslaciones); la fuerza inicial en J es `+T0 e1`. Con `sag` (solo chord horizontal, material con `unit_weight > 0`) se usa la parábola `T0 = unit_weight·area·Lh²/(8 sag)`. El peso propio del cable se reparte por mitades en sus dos nudos. Cable tenso linealizado, sin holgura ni gran geometría.
- `tendons[]`: `{ name, pattern, joints, force }` (al menos dos joints, consecutivos no coincidentes, `force > 0`); la polilínea aplica `+T e` en el anclaje inicial, `−T e` en el final y `T(e_prev + e_next)` en cada joint interior, escalado con el patrón del caso y sumado a la resultante aplicada.
- Resultados (`results_schema_version = 8`): `CaseResult.links[]` (`link`, `relative[6]` en `UX..RZ`, `force[6]` en `FX..MZ` como fuerza interna en J) y `CaseResult.cables[]` (`cable`, `force` = tracción positiva). `verify` admite `link_relative`, `link_force` y `cable_force`.
- Limitaciones: enlaces solo en ejes globales, sin orientación local ni componentes acopladas; sin amortiguadores viscosos ni fricción dependiente de velocidad (requieren historia temporal); cable sin holgura/gran geometría/catenaria exacta; tendón solo con cargas equivalentes, sin rigidez ni pérdidas; sin S2K; `oracle_pending` SAP2000.

## Rótulas plásticas concentradas y pushover (decisión 0045)

- `sections[].plastic`: `yield_stress` en unidades de tensión; `z22` y `z33` (módulos plásticos sobre ejes locales 2 y 3) en longitud³. Valores finitos y positivos; incompatible con `sections[].fibers`.
- Superficie de fluencia `Phi(fx, my, mz)` = `p² + m_z² + m_y⁴ + 3.5 p² m_z² + 3 p⁶ m_y² + 4.5 m_z⁴ m_y²`, con `p = |fx|/(fy A)`, `m_y = |My|/(fy z22)`, `m_z = |Mz|/(fy z33)`. Un extremo es rótula cuando `Phi >= 1 - 1e-3` (portado de PyNiteFEA `SteelSection`).
- `LoadCase::Pushover`: `preload` se aplica por completo; `push` se suma en `steps` incrementos base (cada uno `1/steps` del patrón, con retroceso adaptativo cuando una rótula alcanza `Phi = 1`). `load_factor` es la fracción del patrón `push` aplicada (0 a 1); `push_steps = load_factor · steps`. `mechanism_tol` (por defecto 1e-3) es el cociente mínimo de rigidez tangente a lo largo del patrón respecto al primer paso; una factorización singular del tangente también declara mecanismo. Sin rigidez residual en las rótulas.
- El estado final se reporta con las cargas totales `preload + load_factor·push`. `results_schema_version = 4` añadió `CaseResult.pushover` (`status`, `load_factor`, `push_steps`, `requested_steps`, `active_hinges`, `stiffness_ratio`, `hinge_events`, `message`) y `verify` admite `pushover_load_factor`, `pushover_push_steps`, `pushover_active_hinges` y `pushover_stiffness_ratio`.
- Limitaciones: solo primer orden (sin P-Delta) y sin áreas, fibras, barras T/C, `load_only`, liberaciones, offsets ni desplazamientos impuestos; el control por desplazamiento/arco de esta decisión no se aplica a este `Pushover` (sí a `NonlinearStatic`, decisión 0046); la superficie es la de `SteelSection` (interacción P-M-M, sin torsión ni cortante).

## Historia temporal (decisión 0051)

- **Esquema v21:** `time_functions[]` con `{ name, points: [[t, value], …] }` (mínimo un punto, `t >= 0` estrictamente creciente, finitos). El valor es interpolación lineal a trozos y se mantiene constante fuera del intervalo; la pendiente es la del tramo que contiene `t` (0 fuera y en el último punto). Los valores de las funciones están en **SI** con independencia de las unidades de fuerza/longitud declaradas en el modelo: multiplicadores de carga adimensionales, aceleraciones de base en `m/s²`, desplazamientos prescritos en `m` y giros en `rad`; `dt` y los tiempos de los puntos están en segundos.
- **`LoadCase::TimeHistory`:** `name`, `dt` (s), `steps` (muestras en `0, dt, …, steps · dt`), `method` (`direct` por defecto o `modal`), `integrator` (`Newmark` con `gamma = 0.5`, `beta = 0.25` por defecto, o `Hht` con `alpha` en `[-1/3, 0]` y `gamma = 0.5 - alpha`, `beta = (1 - alpha)^2/4`), `damping` Rayleigh (`mass`, `stiffness` para directo), `modal_damping` (ζ uniforme, defecto 0.05, solo modal), `modes` (defecto 1, solo modal), `loads`, `load_function` (multiplicador de los patrones de carga; 1 si se omite), `ground_acceleration { axis, function }`, `support_motions [{ joint, component, function }]`, `max_iterations` y `tolerance`.
- **Excitaciones:** `ground_acceleration` es una aceleración uniforme del suelo en `m/s²` en el eje global indicado; se resuelve en coordenadas relativas `M ü + C u̇ + f_int(u) = f_ext - M r a_g(t)` y la historia se reporta relativa al suelo. `support_motions` prescribe desplazamientos o giros absolutos en componentes restringidas de apoyos; la velocidad de la historia es la pendiente de la función lineal a trozos (0 fuera de su intervalo) y la aceleración es 0 entre nudos. No se combinan base y apoyos prescritos en el mismo caso; los apoyos prescritos exigen método directo y modelo lineal. Los desplazamientos impuestos de patrones (`joint_displacements`) no se admiten en modelos con casos temporales.
- **Métodos:** el directo lineal usa `C = damping.mass · M + damping.stiffness · K` y factoriza una vez la matriz efectiva constante de Newmark/HHT; el modal lineal usa modos normalizados en masa y un ζ uniforme en `q̈_i + 2 ζ ω_i q̇_i + ω_i² q_i = φ_iᵀ f(t)`; el directo no lineal usa Newton con materiales de fibra y/o enlaces `Gap`/`Hook`/`Bilinear` en el camino material (`geometric` implícitamente `None`), con estado confirmado solo al aceptar el paso y `tolerance` como residuo relativo L2. La aceleración inicial sale de `M a(0) = f(0) - f_int(0)` (GDL sin masa con aceleración inicial 0; masa acoplada factorizada o error). Sin amortiguamiento numérico oculto.
- **Resultados (`results_schema_version = 9`):** `CaseResult.history` (`dt`, `steps`, `method`, `integrator`, `joints[]` con `joint`, `displacement`, `velocity`, `acceleration`, un `[6]` global por muestra en `t = 0..steps · dt`). `joints`, `frames`, `areas`, `links` y `cables` del caso son el estado en `t_final = steps · dt` con las cargas finales; `checks` es nulo. `verify` admite `history_displacement`, `history_velocity`, `history_acceleration` con entidad = nudo, componente `UX..RZ`, unidad SI (`m`/`rad`, `m/s`, `m/s²`) y `step` entero 0-based obligatorio.
- **Límites:** sin `Generalized-alpha`, condiciones iniciales distintas de cero, historia con P-Delta/corotacional, apoyos prescritos en modal o no lineal, ζ por modo, amortiguadores viscosos, fricción dependiente de velocidad, persistencia por bloques de historias largas, S2K de casos temporales ni contraste SAP2000 (`oracle_pending`). Tolerancia de caso `time-history-v1`: `rtol = 5e-3` más `atol` por unidad, que acota el error de discretización del integrador en el `dt` declarado.
