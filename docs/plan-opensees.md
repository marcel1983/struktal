# Plan para alcanzar a OpenSees

Fecha: 2026-12-17. Estado: plan vigente (decisión 0030). Detalle de la parte no lineal ya ejecutada en `docs/plan-no-lineal.md`; comparativa actual en `docs/comparativa-no-lineal.md`.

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
| Láminas lineales | Implementadas Q4 (QM6+MITC4) y T3 (membrana constante+MITC3), cargas uniformes |
| Dinámica modal y espectro | Implementados modos propios, CQC/SRSS, sismo automático por coeficiente |
| Lector S2K | Estricto, barras y áreas con malla, masa, modos, espectros y sismo por coeficiente |
| No lineal | Fase 1 completa: P-Delta en barras (F08-005). Fase 2 parcial: materiales `Bilinear`/`ElasticPerfectlyPlastic`, secciones de fibra homogéneas, barra Euler–Bernoulli y Newton con pasos de carga (F12-001/F12-002 parciales) |
| Verificación | 72 casos, 72/72 `pass` con ambos backends; 193 pruebas |
| Comparación OpenSeesPy 3.8 | 67 `match`, 7 `FORM-DIFF`, 2 `DIFF` (V-TRI-001), 7 `ONLY-ST`, 7 `both-stop`, 16 `n/a` |
| Bases de terceros | PyNiteFEA 3.3.0 (MIT): barras solo tracción/compresión portadas y verificadas (V-TC-001, `match` exacto). OOFEM (LGPL-2.1-or-later): ley `AsymmetricElastic` portada (V-MAT-001); resto de módulos en la cola de tareas |

**Brecha principal frente a OpenSees:** solver indefinido/no simétrico y control por desplazamiento/arco; catálogo de materiales y secciones; elementos y enlaces no lineales; grandes desplazamientos y pandeo; historia temporal; láminas y sólidos no lineales; etapas y dependencia temporal; análisis avanzados y E/S no lineal.

## Estrategia

1. **Paridad por capacidad verificada:** cada fase amplía la matriz de paridad con un caso de verificación propio y un ejemplo equivalente en OpenSees. OpenSees es segunda opinión, nunca la referencia que sustituye a la solución cerrada.
2. **Arnés de comparación continuo:** `tools/compare_engines.py` se amplía con cada elemento/material/ley; las diferencias de formulación o discretización se marcan `FORM-DIFF` y se explican en decisiones. La matriz de `docs/comparativa-no-lineal.md` crece con cada fase.
3. **Núcleo de solver primero:** sin un solver para matrices indefinidas/no simétricas y control de carga/desplazamiento/arco no se pueden cerrar ablandamiento, colapso plástico, pandeo ni arco-length. Es la decisión bloqueante de las fases 1, 2, 4 y 5.
4. **Estado de prueba y retorno reutilizable:** materiales, secciones y elementos guardan estado confirmado; un paso fallido no contamina el siguiente.
5. **Esquema versionado y migraciones:** cada fase sube la versión del modelo y de resultados con migración o rechazo explícito, como hasta ahora.
6. **Rendimiento desde el principio:** reutilizar ensamblaje simbólico y factorizaciones; medir con `docs/benchmarks.md` y comparar con OpenSees en modelos equivalentes.

## Fases y entregables

La columna «Tamaño» es orientativa: S pequeño, M medio, L grande, XL muy grande. La columna «Depende» indica el camino crítico.

| Fase | Objetivo y entregables | Casos y comparación OpenSees | Tamaño | Depende | Estado |
|---|---|---|---|---|---|
| **F0. Arnés de paridad y brechas lineales** | Automatizar la matriz de paridad en `tools/compare_engines.py`; cerrar brechas lineales de modelos locales: cargas proyectadas (F06-009), temperatura (F06-008), ejes locales de nudo (F04-008), I23 real, secciones con I22 o J nulas, links lineales (F04-007), secciones paramétricas restantes | Casos nuevos por brecha; comparación con OpenSees donde aplique (`beamColumn` con ejes girados, `zeroLength` elástico, cargas térmicas) | M | — | Parcial: arnés P-Delta/fibras hecho; brechas lineales pendientes |
| **F1. Núcleo de solver no lineal** | Backend para matrices indefinidas/no simétricas (decisión MUMPS/faer LU/Bunch-Kaufman); control por desplazamiento y longitud de arco; búsqueda de línea; variantes de Newton; criterios de convergencia por fuerza/desplazamiento/energía; estado confirmado/revertido general | Colapso elastoplástico perfecto con control de desplazamiento; arco-length en snap-through; tangente indefinida; comparación con `DisplacementControl`/`ArcLength` de OpenSees | L | — | Parcial: Newton con control de carga y pasos (`steps`) hecho; backend indefinido y control por desplazamiento/arco pendientes |
| **F2. Materiales uniaxiales y secciones** | Completar leyes: `Steel01`/`Steel02` (endurecimiento cinemático e isotrópico), `Concrete01`/`Concrete02`, `Hysteretic`, `ElasticPPGap`, `Viscous`/`ViscousDamper`, multilineal; secciones de fibra con varios materiales y parches (rectángulo, círculo, polígono); elemento `forceBeamColumn` además del `dispBeamColumn`; torsión/cortante no lineales; rótulas plásticas concentradas (F12-002) | Casos de barra y viga cíclicos, sección P-M-M, hormigón armado básico, rótula plástica; comparación con `uniaxialMaterial` + `section Fiber` + `forceBeamColumn` de OpenSees | XL | F1 | Parcial: `Bilinear`, `ElasticPerfectlyPlastic`, fibras homogéneas y `dispBeamColumn` hechos; faltan leyes, secciones mixtas, `forceBeamColumn` y rótulas |
| **F3. Enlaces y elementos especiales** | `zeroLength`/`twoNodeLink` con componentes acopladas o independientes; gap, hook, fricción, aisladores elastoméricos, amortiguadores viscosos; barras de cable y tendón con pretensado (F05-001/F05-002); elementos truss/cable. **Portado de PyNiteFEA:** barras solo tracción/compresión (F04-009, V-TC-001) | Apertura/cierre de gap, hook, ciclo de fricción, aislador y amortiguador; comparación con `zeroLength`/`twoNodeLink` de OpenSees; T/C comparado con PyNiteFEA | L | F1, F2 | Parcial: barras T/C hechas (decisión 0031); faltan enlaces, cables y tendones |
| **F4. Geometría no lineal y estabilidad** | Transformación corotacional 3D (grandes desplazamientos, F12-004); P-Delta combinado con materiales no lineales; P-Delta en láminas; pandeo lineal (F08-006) con autovalores de `K_e` y rigidez geométrica; imperfecciones iniciales | Gran giro de viga-columna; carga crítica de Euler en columna y placa; columna con P-Delta y fibra; comparación con `geomTransf Corotational`/`PDelta` de OpenSees | L | F1, F2 | Planificado |
| **F5. Dinámica e historia temporal** | Integración directa lineal y no lineal (`Newmark`, `HHT`, `GeneralizedAlpha`); excitación de base uniforme y multi-apoyo (F11-001..004); amortiguamiento de Rayleigh/modal; condiciones iniciales; registros de salida; PSD, estado estacionario y FNA (F14-001..003) | Oscilador lineal contra solución cerrada; oscilador elastoplástico contra OpenSees; pórtico con excitación de base; espectro y combinación direccional | XL | F1, F2 | Planificado |
| **F6. Láminas y sólidos no lineales** | Láminas por capas con materiales uniaxiales, membrana/placa no lineales, cortante y taladro coherentes; sólidos de 8 nudos con leyes no lineales básicas (F03-004..007, F12-001) | Placa por capas en flexión, muro con cortante no lineal, patch tests de sólido; comparación con `LayeredShell`/sólidos de OpenSees | XL | F2 | Planificado |
| **F7. Construcción por etapas y tiempo** | Etapas de construcción con activación/desactivación de elementos y cargas (F13-001); fluencia y retracción (F13-002); pérdidas de pretensado (F13-003); tendones como elementos | Viga construida por etapas, columna con fluencia, pérdida de pretensado; referencias analíticas y comparación con OpenSees cuando exista equivalente | L | F2, F6 | Planificado |
| **F8. Análisis avanzados, E/S y rendimiento** | Pushover con control de desplazamiento/arco (F12-005); fuerza objetivo, análisis en frecuencia y PSD (F14-004/005); cargas móviles y líneas de influencia (F15-001..003); ampliar lector S2K a materiales no lineales, rótulas, enlaces y casos no lineales; API/CLI y rendimiento (reutilización simbólica, benchmarks frente a OpenSees) | Casos de pushover, carga móvil, PSD/FNA; comparación con OpenSees y benchmarks de tiempo/memoria | L | F1, F2, F5 | Planificado |

## Bases de terceros: PyNiteFEA y OOFEM

Solo se toma lo necesario para igualar a OpenSees, con atribución y licencia en `THIRD_PARTY_NOTICES.md` (decisión 0031).

| Fuente | Licencia | Qué se toma / se tomará | Estado |
|---|---|---|---|
| **PyNiteFEA 3.3.0** | MIT | **Hecho:** conjunto activo de barras solo tracción / solo compresión (`Analysis._first_order`, `_check_TC_convergence`, `_PDelta` y `Member3D` inactivo), con V-TC-001 y coincidencia exacta con PyNite. **Siguiente:** rótulas plásticas concentradas y pushover adaptativo (`Analysis._pushover_step`, `_yield_fraction`, `_check_pushover_stiffness`; `Section.SteelSection.Phi/G`; `Member3D.km`, `_hinge_gradients`) | T/C hecho; pushover pendiente |
| **OOFEM** | LGPL-2.1-or-later | **Hecho:** ley uniaxial `AsymmetricElastic` portada de `src/sm/Materials/1D/isoasymm1d.C` (V-MAT-001, decisión 0032). **Siguiente:** control no lineal y arco (`src/sm/EngineeringModels/nlinearstatic.C`), pandeo lineal (`linearstability.C`), dinámica no lineal (`nlineardynamic.C`, `diidynamic.C`), transporte transitorio (`src/tm/EngineeringModels/`), materiales (`ConcreteMaterials/`, `misesmat.C`, `rankinemat.C`), elementos (`Beams/libeam3dnl.C`, `Shells/mitc4.C`, `shell7base.C`) | Parcial: una ley portada; resto planificado |

No se portan módulos de OOFEM de transporte, multiphysics, paralelización MPI ni otros que no hagan falta para la paridad estructural con OpenSees.

## Secuencia recomendada y camino crítico

1. **F0 en paralelo** con F1: cerrar el arnés de paridad y las brechas lineales que bloquean modelos locales (cargas proyectadas, temperatura, ejes locales de nudo, I23, I22/J nulas, links lineales).
2. **F1 inmediato:** decidir e implementar el backend indefinido/no simétrico y añadir control por desplazamiento y longitud de arco. Sin esto no se cierran F2 (colapso perfecto), F4 (pandeo) ni F5 (no lineal con ablandamiento).
3. **F2:** completar materiales y secciones (leyes de hormigón/acero, secciones mixtas, `forceBeamColumn`, rótulas). Es el prerrequisito de F3, F4, F5 y F6.
4. **F3 y F4 en paralelo** tras F2: enlaces/cables/tendones y grandes desplazamientos/pandeo.
5. **F5:** historia temporal lineal y no lineal; después F6 (láminas/sólidos no lineales) y F7 (etapas/tiempo).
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

1. **Backend indefinido/no simétrico:** bloquea F1, F2 (colapso/ablandamiento), F4 (pandeo) y F5. Opciones: MUMPS por FFI u otro backend; revisar licencias, empaquetado Windows/Linux y presupuesto de memoria.
2. **Alcance del catálogo de materiales y elementos:** OpenSees tiene decenas de leyes y elementos de investigación; se priorizarán las que usan modelos estructurales reales y el perfil SAP2000, sin prometer equivalencia con leyes no implementadas.
3. **Coste de verificación:** cada ley/elemento necesita caso independiente y comparación; no se aceptarán coincidencias con OpenSees como sustituto de la solución cerrada.
4. **Rendimiento:** el ensamblaje simbólico reutilizable y la reutilización de factorizaciones son necesarios antes de F5/F6/F8 en modelos grandes.
5. **Oráculo SAP2000:** sigue pendiente la revisión de licencia; todo lo nuevo queda `oracle_pending` frente a SAP2000.
6. **Compatibilidad y API:** el esquema JSON crecerá; cada cambio de versión debe mantener migración o rechazo explícito. La API Python/OAPI y la escritura S2K quedan para F8 salvo que un modelo real las exija antes.

## Próximos pasos inmediatos

1. Decidir el backend para matrices indefinidas/no simétricas y añadir su contrato y pruebas en `struktal-math`.
2. Implementar control por desplazamiento y longitud de arco en el solver no lineal, con un caso de colapso elastoplástico perfecto y otro de snap-through comparados con OpenSees.
3. Completar F2: `Steel01/02`, `Concrete01/02`, `Hysteretic`, secciones de fibra con varios materiales y parches, `forceBeamColumn` y rótulas plásticas.
4. Abrir F3 (enlaces no lineales, cables y tendones) y F4 (corotacional y pandeo) tras F2.
5. En paralelo, cerrar F0 con las brechas lineales de modelos locales y mantener actualizada la matriz de paridad.
