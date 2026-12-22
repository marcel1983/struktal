# 0050 — Enlaces, cables y tendones (F04-007, F12-003, F05-001/F05-002)

Fecha: 2026-12-21. Estado: aceptada. Actualización (decisión 0051): los enlaces no lineales también se admiten en `TimeHistory` directo; el resto de límites de esta decisión se mantiene.

## Origen

Tarea 10 de `docs/task-queue.md`: enlaces lineales y no lineales, cables con flecha o tensión inicial y tendones de pretensado con sus cargas equivalentes. Se tomaron como referencia conceptual las órdenes `zeroLength`/`twoNodeLink` y los materiales `Elastic`, `Steel01` y `ElasticPPGap` de OpenSees (usados además como segunda opinión externa en `tools/compare_engines.py`, sin incorporar código de OpenSees) y la modelización de cables y tendones de OOFEM. No se copió código de ninguno de los dos proyectos: las leyes de enlace, el elemento de cable y las cargas de tendón se implementan desde cero en `crates/struktal-elements/src/link.rs`, `crates/struktal-elements/src/cable.rs` y `crates/struktal-analysis/src/linear_static.rs`.

## Modelo (esquema v20)

- **Enlaces `links[]`**: `{ name, i, j, components: [{ component, law }] }`. Cada componente está en ejes globales (`UX`, `UY`, `UZ`, `RX`, `RY`, `RZ`) y tiene una sola ley:
  - `Elastic { stiffness }`: muelle lineal `F = k Δ` con `Δ = u_J − u_I` en esa componente.
  - `Gap { stiffness, gap }`: contacto unilateral; abierto (`F = 0`) para `Δ > −gap`, compresión `F = k(Δ + gap)` para `Δ ≤ −gap`.
  - `Hook { stiffness, gap }`: gancho unilateral; holgado (`F = 0`) para `Δ < gap`, tracción `F = k(Δ − gap)` para `Δ ≥ gap`.
  - `Bilinear { stiffness, yield_force, hardening }`: endurecimiento cinemático bilineal (fricción/aislador como ley bilineal), con `hardening` en `[0, 1)`; `hardening = 0` es deslizamiento perfectamente plástico.
  - Unidades en el archivo: `stiffness` es fuerza/longitud en traslaciones y fuerza·longitud/rad en giros; `yield_force` es fuerza o momento; `gap` es longitud en traslaciones y radianes en giros; `hardening` es adimensional. `to_si` los convierte una sola vez. Se rechazan componentes repetidas, rigideces no positivas, gaps negativos, `yield_force` no positivo y `hardening` fuera de `[0, 1)`.
- **Cables `cables[]`**: `{ name, i, j, material, area, initial_tension?, sag? }`. Exactamente uno (o ninguno, cable flojo) de `initial_tension` y `sag` puede darse; `initial_tension > 0` en fuerza y `sag > 0` en longitud. Con `sag`, el material necesita `unit_weight > 0` y el chord debe ser horizontal; la tensión inicial sigue la parábola `T0 = w Lh²/(8 sag)`, con `w = unit_weight · area` y `Lh` la proyección horizontal del chord. El área y la tensión se convierten a SI. Se rechazan joints coincidentes, material desconocido y la combinación de ambos campos.
- **Tendones `tendons[]`**: `{ name, pattern, joints: [n0, …, nn], force }`, con al menos dos joints, joints consecutivos no coincidentes, patrón existente y `force > 0` (fuerza en unidades del modelo). La polilínea aplica cargas nodales equivalentes en el patrón indicado (se escalan con el patrón del caso).
- Los archivos v1–v19 sin `links`, `cables` ni `tendons` migran sin cambios; un archivo anterior a v20 con alguna de esas colecciones se rechaza con `NewerField`. Los resultados suben a `results_schema_version = 8`: `CaseResult.links` (`LinkResult { link, relative[6], force[6] }`) y `CaseResult.cables` (`CableResult { cable, force }`).
- Los enlaces no elásticos (`Gap`, `Hook`, `Bilinear`) exigen que todos los casos sean `NonlinearStatic` con `geometric: "None"`. Los enlaces y cables solo se admiten con `LinearStatic`, `NonlinearStatic` (`geometric: "None"`), `Modal` y `ResponseSpectrum`; se rechazan en `PDelta`, `Corotational`, `Pushover` y `Buckling`. Los tendones son cargas y funcionan en cualquier caso.

## Cálculo

### Enlaces (`link.rs`)

- La rigidez de un componente une los GDL globales `g_i` y `g_j` con la bloque `[[k, −k], [−k, k]]`, atravesando la eliminación de restricciones `DofMap` como las barras y áreas. La fuerza interna del enlace en J es `F` y en I es `−F`.
- `Gap` y `Hook` evalúan su tramo activo directamente desde `Δ`; su tangente es `k` en contacto/tracción y `0` fuera. `Elastic` es lineal con tangente `k`.
- `Bilinear` reutiliza el retorno radial cinemático de la ley de fibras: `F = k(Δ − Δp)`, `h = b k/(1−b)`, superficie `|F − h Δp| ≤ Fy`, incremento plástico `( |η| − Fy)/(k + h)` y tangente plástica `k h/(k + h)` en la rama activa; en el borde de fluencia se devuelve la tangente plástica para que Newton siga en la rama activa tras confirmar un paso. El estado plástico `LinkState { plastic_slip }` se confirma por componente al aceptar un paso y un intento fallido no lo modifica.
- La respuesta recorre todos los enlaces en `evaluate_material` y añade sus fuerzas y tangentes al sistema; en los casos sin no linealidad material se ensambla la rigidez elástica inicial en `assemble_stiffness` y la fuerza se calcula desde `u` en la respuesta.

### Cables (`cable.rs`)

- Elemento recto de dos nudos con tres traslaciones por nudo (las rotaciones no tienen rigidez). Con `e1` el unitario I→J, `L` la longitud, `EA/L` la rigidez axial y `T0` la tensión inicial, la bloque 3×3 de cada nudo es
  `A = (EA/L − T0/L) e1 e1ᵀ + (T0/L) I`, y la rigidez global es `[[A, −A], [−A, A]]`.
  La fuerza interna en J es `A (u_J − u_I) + T0 e1` y en I la opuesta; la tracción reportada es `T = T0 + (EA/L) e1ᵀ (u_J − u_I)`. Es un cable tenso linealizado en desplazamientos pequeños (rigidez transversal `T0/L` de cuerda tensa), no un cable con holgura o gran geometría.
- Si la tensión viene de `sag`, se usa la aproximación parabólica `T0 = w Lh²/(8 sag)`. El peso propio del cable (patrones con `self_weight_multiplier`) se reparte en mitades en los dos nudos de anclaje como fuerzas `−Z`; así las reacciones horizontales son `±T0` y las verticales el peso total medio en cada anclaje, tal como corresponde a la parábola. La fuerza inicial `T0` se resta del lado derecho del sistema lineal (`K u = f_ext − f0`); en el camino material se incluye en `f_int`.
- Pruebas unitarias de `cable.rs`: patch test axial (`EA/L`), traslación rígida sin fuerza, rigidez transversal `T0/L`, fuerzas iniciales opuestas y fórmula parabólica; el caso `V-CABLE-001` verifica las reacciones de anclaje y la tracción.

### Tendones

- Las cargas equivalentes de la polilínea `x0 … xn` con tensión `T` se suman a las cargas nodales del patrón:
  - en el anclaje inicial `+T e_0` con `e_0 = (x1 − x0)/|x1 − x0|`;
  - en el anclaje final `−T e_{n−1}`;
  - en cada joint interior `k`, `T (e_{k−1} + e_k)` con `e_{k−1}` y `e_k` unitarios hacia el joint anterior y el siguiente.
  Las fuerzas y momentos de la polilínea se suman a la resultante aplicada del caso; el par de anclajes de un tendón recto es igual y opuesto. `V-TENDON-001` (recto) y `V-TENDON-002` (con desviador interior) comprueban las reacciones y el equilibrio.

## Verificación

- **Unitarias:** `link.rs` (muelle equivalente, apertura/cierre de gap y hook y ciclo reversible, fluencia/endurecimiento/descarga de bilineal, bucle con energía disipada y tangente contra diferencias finitas); `cable.rs` (patch test, traslación rígida, rigidez transversal, tensión parabólica); `validate.rs` (esquema v20, parámetros, unidades kN/mm, rechazo de colecciones en versiones anteriores); `linear_static.rs` (enlaces lineales en ambos backends, gap/hook en paralelo con barra, bilineal en paralelo contra la fórmula, cable con flecha y pretensión axial/transversal, tendones recto y quebrado).
- **Casos nuevos (6):**
  - `V-LINK-001`: enlace lineal con componentes `UX` y `RX`, contra el resorte equivalente (`u = 0.005 m`, `θ = 0.004 rad`, reacciones `−1000 N` y `−400 N·m`, trabajo `3.3 J`). Pasa con ambos backends; OpenSees `zeroLength` con `Elastic` coincide (`match`, 22 valores, peor 2,2e-10 de la tolerancia).
  - `V-LINK-002`: enlace gap y hook en paralelo con una barra axial (`kf = 1e6`, `kg = 2e6`, `kh = 3e6`, `gg = 0.001`, `gh = 0.002`), con dos casos de control de carga en 4 pasos: tracción `5000 N` (gap abierto, hook activo, `u = 2,75e-3 m`) y compresión `−8000 N` (hook holgado, gap activo, `u = −3,333e-3 m`). Pasa con ambos backends; OpenSees no traduce los contactos `Gap`/`Hook` con fidelidad (`n/a`).
  - `V-LINK-003`: enlace bilineal (`k = 2e6`, `Fy = 4000 N`, `b = 0.1`) en paralelo con una barra axial `kf = 1e6` a `10 kN`; `u = 5,333e-3 m`, fuerza de enlace `4666,67 N`, barra `5333,33 N`. Pasa con ambos backends y coincide con OpenSees `zeroLength` + `Steel01` (`match`, 23 valores).
  - `V-CABLE-001`: cable horizontal con `sag = 0.25 m`, `w = 1 N/m`, `L = 10 m`, `H = 50 N` y peso total `10 N`; reacciones de anclaje `±50 N` horizontales y `+5 N` verticales, tracción `50 N`. Pasa con ambos backends; OpenSees no traduce la rigidez transversal de un cable tenso (`n/a`).
  - `V-TENDON-001`: tendón recto `T = 2500 N` sobre `(0,0,0)→(4,3,0)`, reacciones `(−2000,−1500,0)` y `(2000,1500,0)`. Pasa con ambos backends; OpenSees coincide (`match`, 24 valores).
  - `V-TENDON-002`: tendón quebrado `(0,0,0)→(3,0,0)→(6,3,0)` con `T = 1000 N`, reacciones en los tres joints (anclajes y desviador). Pasa con ambos backends; OpenSees coincide (`match`, 36 valores).

## Límites

- Los enlaces están en ejes globales; no hay orientación local, ejes de nudo ni componentes acopladas entre sí (cada componente es independiente, como `zeroLength` con `-dir`). No se traducen a `zeroLength` con orientación arbitraria.
- Los enlaces no lineales (`Gap`, `Hook`, `Bilinear`) solo funcionan en `NonlinearStatic` con `geometric: "None"`; no hay gap/hook con P-Delta/corotacional ni componentes con fricción de Coulomb dependiente de velocidad, aislamiento elastomérico avanzado ni amortiguadores viscosos (estos necesitan historia temporal, tarea 11). La fricción y un aislador bilineal se representan con `Bilinear` (perfectamente plástico o con endurecimiento).
- El cable es un cable tenso linealizado de dos nudos con tres traslaciones; no hay cable flojo (tensión sólo si la fuerza supera cero, sin holgura), gran geometría, catenaria exacta, carga de vano repartida fuera del peso propio ni rigidez a flexión. La flecha dada solo se acepta en chords horizontales con material de peso específico positivo.
- Los tendones solo generan cargas equivalentes en un patrón; no son elementos con rigidez, no descuentan pérdidas por rozamiento ni penetración de anclaje (F13-003), y no hay pretensado aplicado como deformación inicial en barras.
- Sin importación S2K de enlaces, cables ni tendones; `oracle_pending` frente a SAP2000.
