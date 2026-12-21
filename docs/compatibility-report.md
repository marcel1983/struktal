# Informe de compatibilidad — perfil sap2000-ultimate-27.1.0-target

Fecha: 2026-12-21. Motor struktal 0.1.0, licencia AGPL-3.0 (decisión 0026). **Estado del perfil: specified_not_verified.** Plan para alcanzar a OpenSees en `docs/plan-opensees.md`; plan no lineal detallado en `docs/plan-no-lineal.md`; comparativa con OpenSees en `docs/comparativa-no-lineal.md`.

Se ha ejecutado SAP2000 una vez, el 2026-11-15, para contrastar el **camino estático lineal** con tres modelos escritos a mano (11 casos, 276 valores, sin diferencias; constancia en `verification/oracle/2026-11-15-campana-sap2000.md`). Ningún requisito pasa a `verified_sap`: la campaña no cubre cada contrato, y no se afirma compatibilidad con SAP2000 más allá de lo que esa constancia dice. Los contrastes con archivos reales del usuario no cambian estados.

## Inventario (spec/features.csv, no congelado: P00 sigue abierto hasta disponer de la instalación)

Denominador: 126 requisitos atómicos, 20 familias.

| Estado global | Requisitos |
|---|---|
| verified_independent | 41 |
| implemented | 3 |
| partial | 21 |
| specified | 60 |
| blocked | 1 |
| verified_sap | 0 |

Cobertura verificada independientemente: 41/126 (33 %). Cobertura contrastada con SAP2000: 0/126 (0 %) como requisitos, con 11 comparaciones de casos (276 valores) sobre 3 modelos como evidencia parcial del camino estático. El inventario crecerá en P00; el porcentaje bajará cuando se añadan requisitos descubiertos, y eso es lo esperado.

## Lo que la campaña del 2026-11-15 establece

Con SAP2000 27.1.0 Ultimate y los modelos `C01-signos`, `C02-ejes` y `C03-secciones` de `tools/gen_contrast_lot.py`:

- **Geometría y secciones.** Coordenadas, conectividad y propiedades de sección leídas del S2K coinciden con las del programa.
- **Cargas.** Nodales y distribuidas (uniformes, puntuales, trapezoidales) con sus resultantes.
- **Ejes locales.** Ángulo por barra (C02) y barras verticales, inclinadas y oblicuas.
- **Signos de `V2`, `V3`, `M2` y `M3`.** La pregunta que abría la decisión 0003: ningún componente salió con el signo cambiado.
- **Restricciones.** Los apoyos y las reacciones coinciden.

Lo que **no** establece: láminas, modos, espectros, combinaciones no lineales, temperatura, cargas proyectadas, mallas ni diseño. Y nada sobre el resto de los 126 requisitos.

## Lo que existe (subconjunto H0/H1 parcial)

- Pórtico 3D lineal con deformación por cortante (Timoshenko) cuando la sección tiene áreas de cortante, Euler–Bernoulli si son 0; liberaciones de extremo y fijación parcial (decisión 0008); offsets rígidos vectoriales (decisión 0010); diafragmas, body y equal por eliminación exacta (decisión 0011); resortes de nudo y desplazamientos impuestos (decisión 0012): barras, apoyos, cargas nodales, uniformes, trapezoidales y parciales, puntuales, momentos en vano (decisión 0014) y peso propio; casos lineales, combinaciones de suma lineal y envolventes con término gobernante (decisión 0016).
- Backend por defecto `faer-sparse-ldlt` (decisión 0005): LDLT para matrices SPD y LU disperso con pivoteo parcial por filas, equilibrado y COLAMD para matrices indefinidas/no simétricas (decisión 0046); `skyline-ldlt` como referencia, con LU denso de referencia para las clases no SPD.
- Diagnóstico de mecanismo con vectores del espacio nulo verificados: nulidad exacta cuando hay hueco espectral, modos con DOF dominantes y nudos afectados (decisión 0006); rechazo explícito de clases de matriz no admitidas.
- CLI con manifiesto, hash de snapshot y estados por caso.
- Láminas de 3 y 4 nudos para losas y muros, con taladro sin rigidez ficticia (decisiones 0019 y 0021); mallado de áreas para el análisis (decisión 0038); secciones de área laminadas con `A` y `D` sin acoplamiento `b` (decisión 0039); áreas planas y axisimétricas con 2 GDL por nudo (decisiones 0040 y 0041, esquema v18); núcleo de sólido de 8 nudos aún sin ensamblar; láminas alabeadas rechazadas por encima del 0,1 % (decisión 0043).
- Masas concentradas, fuente de masa con elementos, masas añadidas y patrones, modos propios y espectro de respuesta con CQC y SRSS (decisiones 0020 y 0022).
- Carga sísmica automática por coeficiente de usuario: `W` con los nudos libres en la dirección y excentricidad accidental por diafragmas (decisiones 0024 y 0044); funciones de norma tabuladas leídas como curva dada.
- Barras «solo carga», sin rigidez ni masa, desde secciones S2K con modificadores de rigidez nulos (decisión 0042).
- Mecanismos que las liberaciones dejan con solo redondeo en la diagonal, detectados aparte del control de pivotes (decisión 0025).
- Estático no lineal con P-Delta en barras: rigidez geométrica consistente de Hermite, iteración hasta converger, límite físico por pérdida de definición positiva y equilibrio en geometría deformada (decisión 0028, fase 1 del plan no lineal).
- Materiales uniaxiales no lineales (`Bilinear` con endurecimiento cinemático o ablandamiento lineal —`hardening` en `(-1,1)`—, `ElasticPerfectlyPlastic`, `Concrete` con envolvente de hormigón e histéresis de descarga/recarga y `Mazars` de daño escalar) en secciones de fibra homogéneas, con elemento de barra Euler–Bernoulli en desplazamientos, Newton con pasos de carga, control directo por desplazamiento y longitud de arco cilíndrica CALM y estado confirmado por fibra (decisiones 0029, 0046 y 0049, fase 2 parcial del plan no lineal); ley asimétrica elástica portada de OOFEM `isoasymm1d` (decisión 0032, V-MAT-001). P-Delta con fibras y pasos de carga (decisión 0048). Los sistemas aumentados de control y las tangentes indefinidas se resuelven con LU disperso en faer y LU denso de referencia en skyline (decisión 0046, F08-004); los diafragmas siguen por eliminación exacta. Faltan `Steel02`, `Hysteretic` genérico, `ElasticPPGap`, búsqueda de línea/variantes de Newton, control en P-Delta y en el pushover concentrado, P-Delta en láminas, liberaciones en fibras no lineales, secciones mixtas, historia temporal, enlaces no lineales, láminas/sólidos no lineales y post-pandeo.
- Barras solo tracción / solo compresión (F04-009, decisión 0031, portado de PyNiteFEA MIT): conjunto activo iterativo en estática no lineal y P-Delta, con V-TC-001 y coincidencia exacta con PyNiteFEA 3.3.0.
- Secciones generales con `i33`, `i22` o `j` nulos (decisión 0033): V-ZERO-001 con un pórtico 2D de I22 = J = 0 y grados fuera del plano restringidos; cargas de vano en un plano sin rigidez devuelven reacciones nulas sin NaN.
- Mallado de áreas para el análisis (decisión 0038): `auto_mesh {m, n}` sustituye el objeto por `m × n` sub-áreas (o `n²` triángulos), reutiliza nudos y conserva la resultante de la carga.
- Áreas planas y axisimétricas con 2 GDL por nudo (decisiones 0040 y 0041): `behavior: "Plane"` es tensión plana en un plano paralelo a uno global y `behavior: "Axisymmetric"` revuelve la sección meridiana alrededor del eje z con peso `2π r` (sin espesor); validación de planos, mezclas, cargas fuera de plano, radio, orden y centrífuga; resultados como tensiones; las fuerzas generalizadas de nudos axisimétricos quedan fuera de las resultantes globales. Casos V-PLANE-001 (solución exacta), V-AXI-001 (Lamé) y V-AXI-002 (disco).
- Rótulas plásticas concentradas y pushover adaptativo (F12-002/F12-005 parcial, decisión 0045, portados de PyNiteFEA MIT): `sections[].plastic` con interacción P-M-M y `LoadCase::Pushover` por control de carga con pasos adaptativos; V-PUSH-001 contra la superficie cerrada y coincidencia `match` con PyNiteFEA 3.3.0 (factor de colapso y estado final). El control por desplazamiento y longitud de arco está disponible en `NonlinearStatic` con materiales/fibras (V-CTRL-001/002, decisión 0046), no en este `Pushover`; sin P-Delta en pushover, sin áreas/fibras/T-C/liberaciones/offsets/load_only en pushover; `oracle_pending` SAP2000.
- Control por desplazamiento y longitud de arco (decisión 0046, esquema v16, resultados v5): `NonlinearControl` (`Load`, `Displacement`, `ArcLength` CALM con `psi`, longitudes inicial/mínima/máxima, iteraciones requeridas y reinicios); sistemas aumentados de Newton no simétricos con LU en ambos backends, adaptación de longitud y reinicios como OOFEM; `Bilinear` admite ablandamiento lineal. V-CTRL-001 (meseta elastoplástica con control por desplazamiento) y V-CTRL-002 (punto límite de ablandamiento con arco) pasan con ambos backends y coinciden con OpenSeesPy 3.8 (`match`, 23 valores).
- Pandeo lineal (F08-006, decisión 0047, esquema v17, resultados v6): `LoadCase::Buckling { loads, modes, tolerance }`; solución lineal de referencia, matriz de tensión inicial `G = -K_g(N_ref)` de barras y autovalores positivos de `K φ = λ G φ` por iteración de subespacio; `CaseResult.buckling` y consulta `buckling_load_factor` en `verify`. V-BUCK-001 (columna de Euler en dos planos) y V-BUCK-002 (pórtico contra funciones de estabilidad continuas) pasan con ambos backends; oráculos externos `n/a`, `oracle_pending` SAP2000.
- Grandes desplazamientos corotacionales y P-Delta con fibras (F12-004, decisión 0048, esquema v18, resultados v7): `NonlinearStatic` con `geometric: Corotational` (tríada media nodal, tangente consistente por números duales, pasos con recorte adaptativo) y P-Delta con secciones de fibra; `NonlinearResult.geometric = "corotational"` y `steps` aceptados en corotacional. V-CORO-001 (gran giro elástico contra arco circular), V-CORO-002 (P-Delta con fibra contra funciones de estabilidad) y V-CORO-003 (fibra elastoplástica corotacional contra suma de fibras) pasan con ambos backends; OpenSees V-CORO-001 `match`, V-CORO-002 `FORM-DIFF` y V-CORO-003 sin convergencia; `oracle_pending` SAP2000.
- Hormigón y daño (F12-001, decisión 0049, esquema v19): `Concrete` con parábola de compresión, ablandamiento hasta resistencia residual, tracción con ablandamiento y descarga/recarga histérica; `Mazars` reducido de OOFEM `mazarsmodel.C` (daño escalar monótono con deformación equivalente de Poisson y rigidez secante). Casos V-CONC-001 (compresión en ablandamiento y tracción, frente a la envolvente cerrada) y V-MAZ-001 (tracción y compresión frente a la fórmula de daño); ambos pasan con `faer` y `skyline`. OpenSees `Concrete02` coincide en V-CONC-001 (`match`, 23 valores por caso); V-MAZ-001 es `n/a` en OpenSees; `oracle_pending` SAP2000.
- Banco de 91 casos, 90 analíticos y 1 contra valores publicados, todos pasan con ambos backends (rtol 1e-8, o la que fija cada caso).

## Discrepancias y riesgos conocidos frente a SAP2000

| Tema | Situación |
|---|---|
| Convención de signos de V2, V3, M2, M3 | Propia (decisión 0003), **verificada en estático lineal** el 2026-11-15: 11 casos, 276 valores, sin diferencias. Resta el resto de casos y la convención de salida. |
| Ejes locales de barras verticales/casi verticales | Implementado según la ayuda [S06]; umbral sin confirmar. Contrastados en C02 para verticales, inclinadas y oblicuas, sin diferencias en los casos probados. |
| Deformación por cortante | Implementada (decisión 0007). Con una forma, As es automática por reglas de ingeniería (decisión 0017), sin contrastar con los valores de SAP2000; una sección general sin As se comporta como Euler–Bernoulli. |
| Láminas | MITC4 y MITC3 en lugar de una formulación delgada propia; el triángulo es rígido en flexión en su plano y pide mallas finas en muros (decisión 0021); secciones laminadas con `A` y `D`, sin acoplamiento `b` (decisión 0039); taladro y membrana distintos de lo que pueda usar SAP2000; ejes locales y signos sin confirmar. |
| Láminas alabeadas | Se rechazan por encima del 0,1 % de alabeo. Con el taladro G/1000, una viga torcida es un 30 % más flexible incluso con malla fina; pendiente de decidir con PAS (decisión 0043). |
| Áreas planas y axisimétricas | Tensión plana en un plano paralelo a un global y revolución de 4 nudos; sin triángulos axisimétricos, carga de borde ni mapeo en S2K; los oráculos externos no las traducen (`n/a`). |
| Mallado de áreas | El objeto se sustituye por `m × n` sub-áreas o `n²` triángulos con nudos compartidos; sin caso de verificación formal con referencia independiente ni contraste SAP2000 (decisión 0038). |
| Dinámica | Masa concentrada; la masa desde patrones reparte por fuerzas de empotramiento, con g y direcciones sin confirmar (decisión 0022); sin masa faltante, combinación direccional ni ajuste de la curva por amortiguamiento; sin recuento de Sturm. |
| Sismo automático | Solo coeficiente de usuario. En 4 edificios reales del usuario, las reacciones basales coinciden con SAP2000 en fuerza y momento, con excentricidad por diafragmas. La excentricidad se deja fuera cuando no hay diafragmas, y su sustitución manual se rechaza (decisión 0044). Sin normas. |
| Excentricidad en espectros | No implementada. SAP2000 suma un torsor estático por diafragma en valor absoluto. El tamaño encaja en Y, pero no en X, donde el ancho efectivo no se explica sin el manual (decisión 0044). |
| Secciones paramétricas | J de pared delgada y As por reglas de ingeniería; sin acuerdos de perfiles laminados, sin T, canal, ángulo ni tablas. C03 contrasta las propiedades de las formas que sí existen. |
| Carga uniforme en barras inclinadas | Por longitud real; las opciones de proyección no están implementadas. |
| Malla analítica | Subdivisión de barras por número de tramos y en nudos (decisión 0015); sin longitud máxima, y la tolerancia frente a SAP2000 está sin confirmar. |
| Offsets | Solo vectores globales; sin puntos cardinales ni factor de zona rígida. Zonas rígidas sin peso: sin confirmar. |
| Restricciones | Un apoyo sobre una componente atada se rechaza; body sin selección de componentes; locales y weld no implementados. |
| Desplazamientos impuestos | Un valor sobre una componente sin apoyo ni resorte es un error en Struktal; se cree que SAP2000 lo ignora. Sin confirmar. |
| Resortes de nudo | Solo lineales y en ejes globales. |
| Barras solo carga | Sin rigidez ni masa, solo entregan cargas de vano; sin liberaciones, offsets, estaciones propias ni combinación con materiales de fibra/T-C; solo se generan desde S2K con los seis modificadores de rigidez nulos (decisión 0042). |
| Intercambio S2K/OAPI | Lector S2K estricto de barras y áreas, con su malla de análisis, fuente de masa, modos, espectros, sismo por coeficiente y secciones sin rigidez como barras solo carga (decisiones 0018, 0021, 0022, 0024, 0034, 0042 y 0044): un caso que no puede representar es un problema y solo se deja fuera con `--allow-partial`, declarándolo; **contrastado con SAP2000 en estático lineal** (11 casos), sin probar con una malla o un espectro completos reales; sin escritura ni OAPI. |
| Recuento de modos de mecanismo | Exacto con hueco espectral; por encima de ~10⁵ ecuaciones puede quedar como cota inferior (F08-007, decisión 0006). Formato de aviso de SAP2000 no comparado. |
| P-Delta | Implementado solo en barras (F08-005, decisión 0028): rigidez geométrica de Hermite con axil medio, sin láminas ni combinaciones; admite secciones de fibra y pasos de carga (decisión 0048). Frente a OpenSees `PDelta` la convergencia con la malla es O(h⁴) frente a O(h²); Struktal detecta la pérdida de definición positiva en la carga crítica y OpenSees devuelve números. `oracle_pending` frente a SAP2000. |
| Grandes desplazamientos y P-Delta con fibras | Implementado para barras 3D (F12-004, decisión 0048): `geometric: "Corotational"` con tríada media nodal, tangente consistente y Newton con recorte adaptativo de pasos; P-Delta con secciones de fibra; sin áreas/láminas/sólidos, liberaciones, offsets, `load_only`, T/C, asientos, cargas de vano, peso propio ni control por desplazamiento/arco en corotacional; sin P-Delta en láminas ni en pushover concentrado; sin imperfecciones/post-pandeo ni S2K no lineal; `oracle_pending` SAP2000. V-CORO-001/002/003 verificados. |
| Pandeo lineal | Implementado para barras con rigidez elástica lineal (F08-006, decisión 0047): `LoadCase::Buckling` sobre `K φ = λ G φ`; sin áreas, liberaciones, T/C, asientos, imperfecciones ni post-pandeo; sin S2K; oráculos externos `n/a` (sin traducción fiel de autovalores de pandeo) y `oracle_pending` frente a SAP2000. V-BUCK-001 (Euler en dos planos) y V-BUCK-002 (pórtico contra funciones de estabilidad) verificados. |
| Materiales no lineales y fibras | Fase 2 parcial (decisiones 0029, 0032, 0046, 0048 y 0049): `Bilinear` (endurecimiento o ablandamiento lineal), `ElasticPerfectlyPlastic`, `AsymmetricElastic` (OOFEM isoasymm1d), `Concrete` (hormigón con histéresis de descarga/recarga) y `Mazars` (daño escalar reducido de OOFEM mazarsmodel) en secciones de fibra homogéneas, barras Euler–Bernoulli con Newton y control de carga/desplazamiento/arco; `steps` con `geometric: None`/`PDelta` y corotacional; control distinto de `Load` solo con `geometric: None`; sin `Steel02`, `Hysteretic` genérico, `ElasticPPGap`, secciones mixtas, `forceBeamColumn`, S2K no lineal, búsqueda de línea/variantes de Newton, control en P-Delta/pushover concentrado ni P-Delta en láminas; `oracle_pending` frente a SAP2000. Coincide con OpenSees `Steel01` + `section Fiber` + `dispBeamColumn` en V-NL-001/002, con `DisplacementControl`/`ArcLength` en V-CTRL-001/002 y con `Concrete02` en V-CONC-001; Mazars no se traduce a OpenSees (`n/a`). |
| Rótulas plásticas y pushover | Parcial (decisión 0045): rótulas concentradas en extremos con `sections[].plastic` y superficie P-M-M `SteelSection.Phi/G` (PyNiteFEA) en `LoadCase::Pushover` adaptativo por control de carga; sin control por desplazamiento/arco en ese `Pushover` (sí en `NonlinearStatic`, decisión 0046), sin P-Delta en pushover, sin ciclos/histéresis, sin áreas/fibras/T-C/liberaciones/offsets/load_only; `oracle_pending` SAP2000. V-PUSH-001 coincide con PyNiteFEA 3.3.0. |
| Barras T/C | Implementado (decisión 0031): solo barras, en estática no lineal y P-Delta; sin resortes T/C, sin combinaciones ni materiales de fibra combinados; PyNiteFEA como segunda opinión; `oracle_pending` SAP2000. |
| Alcance no lineal | Fases 1, 2 parcial y 4 parcial de `docs/plan-no-lineal.md` más barras T/C y pushover con rótulas concentradas: con hormigón histéretico y daño Mazars, sin `Steel02`/`Hysteretic` genérico/secciones mixtas, sin búsqueda de línea/variantes de Newton, control en P-Delta/pushover concentrado, P-Delta en láminas, post-pandeo/imperfecciones, enlaces no lineales, historia temporal, láminas/sólidos no lineales, etapas ni análisis avanzados. No iguala a OpenSees. |

## Bloqueos

- `oracle_pending` en la mayoría de los casos: la campaña del 2026-11-15 cubre 11 casos estáticos de 3 modelos, no el resto.
- **Build exacto de SAP2000: no se define por ahora** (decisión del mantenedor, 2026-11-16). La campaña queda como evidencia no reproducible en su fecha; cuando se decida, basta con Help → About y actualizar la constancia.
- F19-009: no hay ruta independiente documentada para leer `.sdb`.

## Dónde están las capturas

Fuera del repositorio, en el equipo con la licencia. Aquí solo entra la constancia: `verification/oracle/`.
