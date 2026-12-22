# 0045 — Rótulas plásticas concentradas y pushover adaptativo (PyNiteFEA)

Fecha: 2026-12-19. Estado: aceptada.

## Origen

Tarea 5 de `docs/task-queue.md` (fases F2/F3 del plan OpenSees): rótulas plásticas concentradas en extremos de barra y pushover adaptativo por control de carga, portados de PyNiteFEA 3.3.0 (MIT). Se toman como base `Pynite/Section.py` (`Section.SteelSection.Phi` y `G`), `Pynite/Member3D.py` (`km`, `_hinge_gradients`, `lamb`, `_axial_force_nonlin`, convención de fuerzas de extremo) y `Pynite/Analysis.py` (`_pushover_step`, `_yield_fraction`, `_load_step_ratio`, `_check_pushover_stiffness`, `analyze_pushover`). La atribución y la licencia MIT quedan en `THIRD_PARTY_NOTICES.md`.

## Modelo (esquema v15)

- `sections[].plastic = { yield_stress, z22, z33 }`: superficie de fluencia de acero para una sección homogénea. `yield_stress` usa unidades de tensión; `z22` y `z33` son los módulos plásticos (longitud³) sobre los ejes locales 2 y 3. Todos deben ser finitos y positivos. Es incompatible con `sections[].fibers` (plasticidad distribuida y concentrada no se mezclan en la misma sección).
- `load_cases` de tipo `Pushover`: `preload` (patrones aplicados por completo), `push` (patrón empujado, no vacío), `steps` (incrementos base, por defecto 10), `max_iterations` (reintentos por intento, por defecto 50) y `mechanism_tol` (umbral de rigidez tangente relativa, por defecto 1e-3, en `(0, 1)`). Los patrones de `preload` y `push` se validan como los de los demás casos.
- Un modelo con un caso `Pushover` no admite: áreas, secciones de fibra, barras `load_only`, barras solo tracción/compresión, liberaciones de extremo, offsets rígidos ni desplazamientos impuestos. Se rechaza al validar con el motivo, en vez de ignorar esos efectos.
- Migración: un archivo anterior a v15 que lleve `sections[].plastic` o un caso `Pushover` se rechaza con `NewerField`; los archivos v1–v14 sin esos campos migran a v15 sin cambios.

## Cálculo

- Superficie y gradiente: se portan literalmente `SteelSection.Phi` (McGuire–Gallagher–Ziemian, *Matrix Structural Analysis* 2ª ed., ec. 10.18) y `SteelSection.G`, con `p = |Fx|/(fy A)`, `m_y = |My|/(fy z22)` y `m_z = |Mz|/(fy z33)`. El gradiente se escribe con las razones `p, m_y, m_z` para no perder precisión en las potencias altas, con la misma fórmula y signo que PyNite.
- Matriz de reducción plástica local: `[km] = −[ke][G]([G]ᵀ[ke][G])⁻¹[G]ᵀ[ke]` con las columnas de gradiente activas de los extremos I y J (`Member3D.km`). Las columnas se normalizan antes de invertir (la fórmula es invariante a la escala) y se usa una pseudo-inversa simétrica de orden ≤ 2; un extremo no plástico aporta columna nula. No se añade rigidez residual: la tangente pierde rango en la dirección plástica y el colapso se detecta al singularizarse la factorización o al caer la rigidez tangente por debajo de `mechanism_tol`. Esto difiere de PyNite en `RESIDUAL_HINGE_STIFFNESS = 1e-6` (McGuire, nota 5 de §12.7), que se omite a propósito para no introducir rigidez artificial; el factor de carga de colapso coincide con PyNite en V-PUSH-001.
- Pushover incremental (`_pushover_step`): en cada intento se arma `K = Ke + Km` (solo primer orden; sin P-Delta), se resuelve el incremento de carga y se comprueba la rigidez a lo largo del patrón (`S = ΔPᵀΔP / (ΔPᵀΔD)` normalizada con el primer paso). Se calcula la deformación plástica de cada rótula (`lamb`); si una rótula descarga (`lambda < 0`) se marca elástica para ese intento y se repite. Si algún extremo elástico cruza `Phi = 1` durante el incremento, se reduce el paso a la fracción `tau` que resuelve `Phi(f + tau df) = 1` por regla falsa de Illinois (`_yield_fraction`), de modo que la rótula se forme al final del paso, y el resto del incremento se aplica después. Solo se confirman los incrementos en los que no hay descarga ni sobrepaso.
- Carga previa: se aplica en un único paso elástico primer orden. Si ya produce alguna rótula, se avisa en los mensajes y se trata como plástica desde el primer paso, igual que PyNite.
- El estado final reporta desplazamientos, reacciones, fuerzas de extremo, estaciones (con las cargas totales `preload + load_factor·push`) y un bloque `CaseResult.pushover` (`results_schema_version = 4`): `status` (`completed`, `mechanism`, `limit_point`), `load_factor`, `push_steps`, `requested_steps`, `active_hinges`, `stiffness_ratio` (cuando se midió en la comprobación de rigidez), `hinge_events` (formación/descarga con su factor de carga) y `message`. Un colapso plástico o punto límite es un resultado completo (`complete / response_computed`) con su estado en `pushover.status` (PyNite los considera resultado esperado); un fallo de reintentos es `error / numerical_non_convergence`.

## Verificación

- `V-PUSH-001`: columna en voladizo con precarga axial `P = 0.3 fy A` y push lateral. La base alcanza `Phi(P, 0, M) = 1`, cuya solución cerrada es `M = fy z33 sqrt((1-p²)/(1+3.5 p²))`; se comprueban `pushover_load_factor`, `pushover_active_hinges`, desplazamientos, giro y reacciones en el estado de colapso contra la fórmula lineal previa a la rótula. Pasa con `faer` y `skyline`.
- Comparación externa: `tools/oracles/pynite_runner.py` traduce `Pushover` y `sections[].plastic` a PyNiteFEA 3.3.0; `tools/compare_engines.py` compara el estado final y el factor de carga. V-PUSH-001 da `match` (19 valores; peor 6,4e-10 de la tolerancia, factor de carga) y el factor de colapso coincide con PyNite hasta ~2e-13 relativo.
- Pruebas unitarias: `plasticity.rs` (Phi/G, gradiente por diferencias centrales contra la fórmula, fracción de fluencia contra raíz cerrada y bisección, `K + Km` anula la dirección de gradiente, `lamb` cambia de signo al descargar), `validate.rs` (esquema v15, propiedades positivas, incompatibilidad con fibras, rechazo de áreas/liberaciones/offsets/load_only/asientos y parámetros inválidos, conversión de unidades) y `linear_static.rs` (voladizo P-M contra la superficie y colapso en la base; caso elástico completo contra la respuesta lineal).

## Límites

- Pushover solo primer orden: sin P-Delta, sin cargas impuestas, sin áreas, sin fibras, sin barras T/C, sin liberaciones, sin offsets y sin barras `load_only`. Sin control por nodo/desplazamiento ni longitud de arco (tarea 6).
- La superficie implementada es la de `SteelSection` de PyNiteFEA para secciones doblemente simétricas tipo I; no admite superficies personalizadas ni interacción con torsión/cortante.
- No se añade rigidez residual en las rótulas; un mecanismo local de nudo puede detectarse antes que en PyNite. El resto de la formulación y los factores de carga de los casos verificados coinciden.
- Sin importación S2K de `plastic` ni de `Pushover` todavía; `oracle_pending` frente a SAP2000.
