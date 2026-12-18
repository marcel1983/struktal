# Informe de compatibilidad — perfil sap2000-ultimate-27.1.0-target

Fecha: 2026-12-17. Motor struktal 0.1.0, licencia AGPL-3.0 (decisión 0026). **Estado del perfil: specified_not_verified.** Plan para alcanzar a OpenSees en `docs/plan-opensees.md`; plan no lineal detallado en `docs/plan-no-lineal.md`; comparativa con OpenSees en `docs/comparativa-no-lineal.md`.

No se ha ejecutado SAP2000. Ningún requisito está `verified_sap`. No se afirma compatibilidad con SAP2000 en ningún contrato.

## Inventario (spec/features.csv, no congelado: P00 sigue abierto hasta disponer de la instalación)

Denominador: 125 requisitos atómicos, 20 familias (+1 en esta revisión: F04-009).

| Estado global | Requisitos |
|---|---|
| verified_independent | 37 |
| implemented | 3 |
| partial | 17 |
| specified | 66 |
| blocked | 2 |
| verified_sap | 0 |

Cobertura verificada independientemente: 37/125 (30 %). Cobertura contrastada con SAP2000: 0/125 (0 %). El inventario crecerá en P00; el porcentaje bajará cuando se añadan requisitos descubiertos, y eso es lo esperado.

## Lo que existe (subconjunto H0/H1 parcial)

- Pórtico 3D lineal con deformación por cortante (Timoshenko) cuando la sección tiene áreas de cortante, Euler–Bernoulli si son 0; liberaciones de extremo y fijación parcial (decisión 0008); offsets rígidos vectoriales (decisión 0010); diafragmas, body y equal por eliminación exacta (decisión 0011); resortes de nudo y desplazamientos impuestos (decisión 0012): barras, apoyos, cargas nodales, uniformes, trapezoidales y parciales, puntuales, momentos en vano (decisión 0014) y peso propio; casos lineales, combinaciones de suma lineal y envolventes con término gobernante (decisión 0016).
- Backend por defecto `faer-sparse-ldlt` (decisión 0005); `skyline-ldlt` como referencia.
- Diagnóstico de mecanismo con vectores del espacio nulo verificados: nulidad exacta cuando hay hueco espectral, modos con DOF dominantes y nudos afectados (decisión 0006); rechazo explícito de clases de matriz no admitidas.
- CLI con manifiesto, hash de snapshot y estados por caso.
- Láminas de 3 y 4 nudos para losas y muros, con taladro sin rigidez ficticia (decisiones 0019 y 0021).
- Masas concentradas, fuente de masa con elementos, masas añadidas y patrones, modos propios y espectro de respuesta con CQC y SRSS (decisiones 0020 y 0022).
- Carga sísmica automática por coeficiente de usuario, desde la masa del modelo (decisión 0024).
- Mecanismos que las liberaciones dejan con solo redondeo en la diagonal, detectados aparte del control de pivotes (decisión 0025).
- Estático no lineal con P-Delta en barras: rigidez geométrica consistente de Hermite, iteración hasta converger, límite físico por pérdida de definición positiva y equilibrio en geometría deformada (decisión 0028, fase 1 del plan no lineal).
- Materiales uniaxiales no lineales (bilineal con endurecimiento cinemático y elastoplástico perfecto) en secciones de fibra homogéneas, con elemento de barra Euler–Bernoulli en desplazamientos, Newton con pasos de carga y estado confirmado por fibra (decisión 0029, fase 2 parcial del plan no lineal). Faltan hormigón, leyes histéricas, control por desplazamiento/arco, P-Delta combinado, liberaciones en fibras no lineales, secciones mixtas, grandes desplazamientos, historia temporal, enlaces no lineales y láminas/sólidos no lineales.
- Barras solo tracción / solo compresión (F04-009, decisión 0031, portado de PyNiteFEA MIT): conjunto activo iterativo en estática no lineal y P-Delta, con V-TC-001 y coincidencia exacta con PyNiteFEA 3.3.0.
- Ley uniaxial asimétrica elástica portada de OOFEM `isoasymm1d` (F12-001 parcial, decisión 0032): V-MAT-001 con fórmula cerrada y bisección independiente.
- Secciones generales con `i33`, `i22` o `j` nulos (decisión 0033): V-ZERO-001 con un pórtico 2D de I22 = J = 0 y grados fuera del plano restringidos; cargas de vano en un plano sin rigidez devuelven reacciones nulas sin NaN.
- Banco de 73 casos, 72 analíticos y 1 contra valores publicados, todos pasan con ambos backends (rtol 1e-8, o la que fija cada caso).

## Discrepancias y riesgos conocidos frente a SAP2000

| Tema | Situación |
|---|---|
| Convención de signos de V2, V3, M2, M3 | Propia (decisión 0003); mapeo SAP pendiente de oráculo. |
| Ejes locales de barras verticales/casi verticales | Implementado según la ayuda [S06]; umbral sin confirmar. |
| Deformación por cortante | Implementada (decisión 0007). Con una forma, As es automática por reglas de ingeniería (decisión 0017), sin contrastar con los valores de SAP2000; una sección general sin As se comporta como Euler–Bernoulli. |
| Láminas | Sin mallado propio de áreas; MITC4 y MITC3 en lugar de una formulación delgada propia; el triángulo es rígido en flexión en su plano y pide mallas finas en muros (decisión 0021); taladro y membrana distintos de lo que pueda usar SAP2000; ejes locales y signos sin confirmar. |
| Dinámica | Masa concentrada; la masa desde patrones reparte por fuerzas de empotramiento, con g y direcciones sin confirmar (decisión 0022); sin masa faltante, combinación direccional ni excentricidad accidental; sin ajuste de la curva por amortiguamiento; sin recuento de Sturm. |
| Sismo automático | Solo coeficiente de usuario. Peso, reparto con la altura y origen de las alturas recordados de la documentación, sin contrastar; la excentricidad se deja fuera cuando no hay diafragmas, y con diafragmas el patrón se rechaza (decisión 0024). |
| Secciones paramétricas | J de pared delgada y As por reglas de ingeniería; sin acuerdos de perfiles laminados, sin T, canal, ángulo ni tablas. |
| Carga uniforme en barras inclinadas | Por longitud real; las opciones de proyección no están implementadas. |
| Malla analítica | Subdivisión de barras por número de tramos y en nudos (decisión 0015); sin longitud máxima, y la tolerancia frente a SAP2000 está sin confirmar. |
| Offsets | Solo vectores globales; sin puntos cardinales ni factor de zona rígida. Zonas rígidas sin peso: sin confirmar. |
| Restricciones | Un apoyo sobre una componente atada se rechaza; body sin selección de componentes; locales y weld no implementados. |
| Desplazamientos impuestos | Un valor sobre una componente sin apoyo ni resorte es un error en Struktal; se cree que SAP2000 lo ignora. Sin confirmar. |
| Resortes de nudo | Solo lineales y en ejes globales. |
| Intercambio S2K/OAPI | Lector S2K estricto de barras y áreas, con su malla de análisis, fuente de masa, modos, espectros y sismo por coeficiente (decisiones 0018, 0021, 0022 y 0024), sin contrastar con SAP2000 ni probado con una malla o un espectro completo reales; sin escritura ni OAPI. |
| Recuento de modos de mecanismo | Exacto con hueco espectral; por encima de ~10⁵ ecuaciones puede quedar como cota inferior (F08-007, decisión 0006). Formato de aviso de SAP2000 no comparado. |
| P-Delta | Implementado solo en barras (F08-005, decisión 0028): rigidez geométrica de Hermite con axil medio, sin láminas, sin combinaciones y sin grandes desplazamientos. Frente a OpenSees `PDelta` la convergencia con la malla es O(h⁴) frente a O(h²); Struktal detecta la pérdida de definición positiva en la carga crítica y OpenSees devuelve números. `oracle_pending` frente a SAP2000. |
| Materiales no lineales y fibras | Fase 2 parcial (decisiones 0029 y 0032): Bilinear, ElasticPerfectlyPlastic y AsymmetricElastic (OOFEM isoasymm1d) en secciones de fibra homogéneas, barras Euler–Bernoulli con Newton y pasos de carga; `steps` solo con `geometric: None`; sin hormigón, histéresis, rótulas concentradas, secciones mixtas, control de desplazamiento/arco ni S2K; `oracle_pending` frente a SAP2000. Coincide con OpenSees `Steel01` + `section Fiber` + `dispBeamColumn` en V-NL-001/002. |
| Barras T/C | Implementado (decisión 0031): solo barras, en estática no lineal y P-Delta; sin resortes T/C, sin combinaciones ni materiales de fibra combinados; PyNiteFEA como segunda opinión; `oracle_pending` SAP2000. |
| Alcance no lineal | Fases 1 y 2 parciales de `docs/plan-no-lineal.md` más barras T/C: sin leyes de hormigón/histéresis, control por desplazamiento/arco, grandes desplazamientos, pandeo, enlaces no lineales, historia temporal, láminas/sólidos no lineales, etapas ni análisis avanzados. No iguala a OpenSees. |

## Bloqueos

- `oracle_pending` en todos los casos: falta instalación de SAP2000 27.1.0 Ultimate (build exacto y manuales).
- F08-004: el backend actual no resuelve matrices indefinidas.
- F19-009: no hay ruta independiente documentada para leer `.sdb`.
