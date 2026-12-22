# 0049 — Materiales de hormigón, histéresis y daño (F12-001)

Fecha: 2026-12-21. Estado: aceptada.

## Origen

Tarea 9 de `docs/task-queue.md` (F12-001, fase F2 del plan OpenSees): completar el catálogo de materiales uniaxiales con hormigón, comportamiento histéretico de descarga/recarga y daño escalar. Se estudiaron OOFEM `src/sm/Materials/ConcreteMaterials/` (`concrete2.C`, `concretefcm.C`) y `src/sm/Materials/ConcreteMaterials/mazarsmodel.C` (Copyright (C) 1993-2025 Borek Patzak, LGPL-2.1-or-later; atribución en `THIRD_PARTY_NOTICES.md`) y la documentación de `Concrete02` de OpenSees como referencia conceptual. No se copió código de OpenSees (licencia incompatible con AGPL-3.0). La ley `Concrete` se implementa desde cero con la formulación propia descrita abajo; `Mazars` es la reducción uniaxial de las funciones de daño de `MazarsMaterial`.

## Modelo (esquema v19)

- `UniaxialLaw::Concrete` (`materials[].nonlinear.kind: "Concrete"`):
  - `compressive_strength` (`f_c > 0`), `peak_strain` (`eps_c0 > 0`), `residual_strength` (`0 <= f_cu <= f_c`), `ultimate_strain` (`eps_cu > eps_c0`), `unloading_slope_ratio` (`lambda` en `(0, 1]`), `tensile_strength` (`f_t >= 0`), `tension_softening_modulus` (`E_ts > 0`). Las magnitudes de tensión usan las unidades de tensión del modelo y se convierten a SI en `Model::to_si`; las deformaciones son adimensionales.
  - El módulo inicial es `E0 = 2 f_c / eps_c0`; la validación exige que coincida con `materials[].e` (tolerancia relativa `1e-6`) para que el caso lineal y la tangente inicial de la ley no sean dos materiales distintos.
- `UniaxialLaw::Mazars` (`materials[].nonlinear.kind: "Mazars"`):
  - `threshold_strain` (`e0 > 0`), `tensile_parameter` (`At` en `[0, 1]`), `tensile_rate` (`Bt > 0`), `compressive_parameter` (`Ac` en `[0, 1]`), `compressive_rate` (`Bc > 0`) y `beta > 0` (por defecto `1.06`; se omite en JSON si no se da, como en `AsymmetricElastic.smoothing`). El módulo `e` y el coeficiente de Poisson `nu` salen del material.
- Los archivos de esquema v1–v18 sin estas leyes migran sin cambios; un archivo anterior a v19 con `kind: "Concrete"` o `"Mazars"` se rechaza con `NewerField`. Las leyes nuevas no añaden campos de resultado: `results_schema_version` sigue en 7.
- `FiberState` añade `compression_max`, `tension_max` y `damage` además de `plastic_strain`. El estado de prueba se calcula siempre desde el estado confirmado; solo se confirma al aceptar un paso y un intento fallido no modifica la historia (commit/revert).

## Cálculo

### Hormigón (`FiberMaterial::Concrete`)

- **Compresión** (`c = -eps >= 0`, `r = c / eps_c0`): parábola `sigma = -f_c (2 r - r^2)` hasta `eps_c0`, rama lineal de ablandamiento hasta `-f_cu` en `eps_cu`, y meseta residual `-f_cu` para `c > eps_cu`. Tangentes: `E0 (1 - r)`, `-(f_c - f_cu)/(eps_cu - eps_c0)` y `0`.
- **Tracción** (`eps > 0`): rama elástica con pendiente `E0` hasta `f_t` en `eps_t0 = f_t / E0`, ablandamiento lineal con pendiente `-E_ts` hasta tensión nula en `eps_tu = eps_t0 + f_t / E_ts` y tensión/tangente nulas después. Con `f_t = 0` no hay tracción.
- **Histéresis de descarga/recarga en compresión:** la pendiente de descarga se degrada linealmente desde `E0` en `eps_c0` hasta `lambda E0` en `eps_cu` (constante `lambda E0` después). La descarga desde el máximo compresivo `c_max` es una recta de pendiente `E_un(c_max)` hasta tensión nula en la deformación residual `eps_p = -c_max - sigma_c(-c_max)/E_un(c_max) <= 0`. Entre `eps_p` y `0` hay una zona sin tensión (fisura/grieta abierta); al recargar hacia compresión se vuelve por la misma recta hasta `c_max` y, si se supera, se sigue la envolvente.
- **Histéresis en tracción:** la descarga y recarga desde el máximo traccativo `t_max` siguen la secante desde el origen hasta `(t_max, sigma_t(t_max))`, con pendiente `sigma_t(t_max)/t_max` (cero si la sección ya superó `eps_tu`, sin rigidez artificial). Superar `t_max` vuelve a la envolvente.
- Cada rama devuelve la tangente consistente de la rama activa; en mesetas, zona abierta y fallo por tracción la tangente es nula. La ley es propia y sigue la envolvente monótona documentada de hormigón; las ramas cíclicas se verifican con pruebas unitarias propias y no se presentan como idénticas a las de OpenSees `Concrete02`.

### Daño de Mazars (`FiberMaterial::Mazars`)

- **Deformación equivalente:** con la deformación uniaxial `eps` y la contracción lateral de Poisson `-nu eps`, la reducción de `MazarsMaterial::computeEquivalentStrain` da `kappa = eps` en tracción (`eps > 0`) y `kappa = sqrt(2) nu |eps|` en compresión (`eps < 0`).
- **Funciones de daño:** para `kappa > e0`,
  - `gt = 1 - (1 - At) e0 / kappa - At exp(-Bt (kappa - e0))`,
  - `gc = 1 - (1 - Ac) e0 / kappa - Ac exp(-Bc (kappa - e0))`,
  y `gt = gc = 0` por debajo del umbral. La combinación uniaxial usa `alpha_t = alpha^beta`, `alpha_c = (1 - alpha)^beta` con `alpha = 1` en tracción y `0` en compresión, de modo que `omega = gt` o `gc`; `beta` se conserva en el modelo y en la validación.
- **Tensión y tangente:** `omega = max(omega_confirmado, omega_candidato)` es monótono; `sigma = (1 - omega) E eps`. Mientras el daño crece, la tangente es `(1 - omega) E - E eps (d omega/d eps)` con `d omega/d eps = dg/dkappa · dkappa/d eps`; al descargar o recargar con daño constante es la rigidez secante `(1 - omega) E`. No se usa la rama especial de OOFEM que desactiva el daño en compresión uniaxial en `giveRealStressVector`: aquí el daño degrada la rigidez en ambos signos, que es el comportamiento de una ley de barra con daño escalar.
- **Límites de la reducción:** no se usan los parámetros de longitud característica (`hReft`, `hRefc`) ni la variante exponencial de tracción (`version = 1`) de OOFEM; el modelo es local, sin regularización de malla.

### Resolución

Las leyes nuevas se evalúan por fibra y punto de integración en el camino existente `evaluate_material`/`fiber_element_response` (5 puntos de Gauss en la longitud). No se cambia el solver: con control de carga un ablandamiento puede terminar en `partial / physical_limit` por pérdida de definición positiva; con control por desplazamiento o longitud de arco se recorre la rama de ablandamiento con el sistema aumentado de la decisión 0046. El estado de cada fibra se confirma solo al converger cada paso.

## Verificación

- **Pruebas unitarias de `fibers.rs`:** envolventes de hormigón (parábola, pico, ablandamiento, residual, tracción elástica/ablandamiento/fallo), histéresis de compresión (descarga a deformación residual, recarga, zona abierta y tracción posterior), secante de tracción; Mazars (umbral, daño y tensión en tracción y compresión con `sqrt(2) nu`, descarga con rigidez secante, irreversibilidad del daño, tangente analítica contra diferencias finitas). Pruebas de validación de `validate.rs`: parámetros, módulo inicial, unidades kN/mm, valores por defecto de `beta`, migración v18 y rechazo de ambas leyes en versiones anteriores. Pruebas de análisis en `linear_static.rs`: barras de hormigón y Mazars con control por desplazamiento en tracción y compresión, con ambos backends y subdivisión del camino.
- **`V-CONC-001`:** barra de fibra de hormigón (`E0 = 30 GPa`, `f_c = 30 MPa`, `eps_c0 = 0.002`, `f_cu = 5 MPa`, `eps_cu = 0.01`, `lambda = 0.1`, `f_t = 3 MPa`, `E_ts = 30 GPa`, `A = 0.01 m²`, `L = 2 m`) con dos casos de control por desplazamiento: compresión a `eps = -0.006` (`sigma = -17.5 MPa`, `N = -175 kN`) y tracción a `eps = 0.00015` (`sigma = 1.5 MPa`, `N = 15 kN`). Las referencias cerradas se calculan en `tools/gen_cases.py`; pasa con `faer` y `skyline`. OpenSees `Concrete02` coincide en ambos casos (`match`, 23 valores cada uno, peor 3,3e-10 y 4,8e-10 de la tolerancia).
- **`V-MAZ-001`:** barra de fibra con `Mazars` (`E = 30 GPa`, `nu = 0.2`, `e0 = 1e-4`, `At = 0.8`, `Bt = 2000`, `Ac = 0.8`, `Bc = 1000`, `beta = 1.06`) bajo control por desplazamiento en tracción (`eps = 4e-4`, `damage = 0.5109506911`, `sigma = 5.8685917 MPa`) y compresión (`eps = -0.001`, `kappa = sqrt(2) nu |eps|`, `damage = 0.2629700018`, `sigma = -22.1109 MPa`). Referencias de la fórmula en `tools/gen_cases.py`; pasa con ambos backends. OpenSees no traduce `Mazars` (`n/a`), por lo que la referencia válida es la fórmula reducida y la resolución del caso; `oracle_pending` frente a SAP2000.
- `spec/features.csv` mantiene F12-001 en `partial` (faltan `Steel02`, un `Hysteretic` genérico, `ElasticPPGap`, secciones mixtas y S2K no lineal) sin inflar el recuento de cobertura.

## Límites

- Secciones de fibra homogéneas (un solo material por sección); sin secciones mixtas hormigón/acero ni `forceBeamColumn`.
- Sin carga cíclica en un caso estructural (`NonlinearStatic` solo aplica una escala monótona de un patrón; los ciclos se verifican a nivel de material con commit/revert). Sin historia temporal ni validación de fatiga.
- Sin `Steel02`/isotrópico, `Hysteretic` genérico, `ElasticPPGap`, vínculos no lineales, leyes no lineales en láminas/sólidos, S2K no lineal ni contraste SAP2000.
- La ley `Concrete` no reproduce las ramas cíclicas de una implementación externa concreta; su envolvente monótona coincide con OpenSees `Concrete02` en los casos verificados. Mazars no reproduce la desactivación de daño en compresión uniaxial de OOFEM.
