# 0029 — Materiales uniaxiales y secciones de fibra (F12-001, F12-002, fase 2 del plan no lineal)

Fecha: 2026-12-17. Estado: aceptada. Segunda fase de `docs/plan-no-lineal.md`, parcial.

## Modelo y esquema v10

- `materials[].nonlinear`: ley uniaxial opcional:
  - `Bilinear { yield_stress, hardening }`: endurecimiento cinemático lineal (estilo Steel01 de OpenSees), con `hardening = Et/E` en `[0, 1)`.
  - `ElasticPerfectlyPlastic { yield_stress }`: límite elástico perfecto.
  - Sin ley, el material es elástico lineal.
- `sections[].fibers`: lista de fibras `{ area, y, z }` en ejes locales (y según eje 2, z según eje 3). La validación deriva `area = Σ A`, `i33 = Σ A y²`, `i22 = Σ A z²`, exige centro de gravedad en el origen y prohíbe darla junto con `shape`; `j` sigue siendo explícito y `as2 = as3 = 0` (sección Euler–Bernoulli para el elemento de fibra). Las fibras usan el material de la sección (un solo material por sección en esta fase).
- Una ley no lineal exige una sección con fibras; no se admite en secciones generales ni en secciones de área.
- `NonlinearStatic` añade `steps` (por defecto 1): pasos iguales de carga para la no linealidad de material. Solo se admite con `geometric: None` y secciones con fibras; con P-Delta o sin fibras se rechaza en la validación.
- Los archivos anteriores a v10 con `nonlinear`, `fibers` o `steps` se rechazan; un `NonlinearStatic` v9 sin `steps` migra con `steps = 1`.
- Esquema de resultados v3: `NonlinearResult` añade `steps`.

## Formulación

- **Material uniaxial** (`struktal-elements/src/fibers.rs`): retorno radial con endurecimiento cinemático lineal. Estado confirmado por fibra y punto de integración: deformación plástica. La deformación total de la fibra es `ε = ε0 + z κ2 − y κ3`; las fuerzas de sección son `N = Σ σ A`, `M2 = Σ z σ A`, `M3 = Σ −y σ A`, y la tangente es `Σ Et A g⊗g`.
- **Elemento de barra con fibras**: formulación en desplazamientos Euler–Bernoulli con las funciones cúbicas de Hermite, 5 puntos de Gauss–Legendre en la longitud, más torsión elástica `GJ`. Sus fibras elásticas reproducen exactamente `frame3d::local_stiffness` con `as2 = as3 = 0` (prueba unitaria).
- **Newton-Raphson con pasos de carga**: en cada paso `λ = k/steps` se itera `K_t Δx = λ f − f_int(u)` desde el estado confirmado anterior; la convergencia es el residuo relativo L2 reducido `<= tolerance`; al converger se confirman los estados de prueba. Si la tangente deja de ser definida positiva o singular, el caso termina en `partial / physical_limit`; si no converge en `max_iterations`, en `error / numerical_nonconvergence`.
- **Trabajo externo**: se acumula por pasos con la regla del trapecio del factor de carga; con un solo paso coincide con `½ uᵀ f`.
- **Límites declarados de esta fase:** sin hormonigón ni leyes histéricas; sin control de desplazamiento ni arco (solo control de carga); sin P-Delta combinado con fibras; sin liberaciones en barras con fibras en el camino no lineal; sin asientos impuestos en el camino no lineal; sin secciones de fibra con varios materiales; sin importación S2K de materiales no lineales; `oracle_pending` frente a SAP2000. El solver de matrices indefinidas sigue pendiente para ablandamiento y colapso perfectamente plástico.

## Verificación

- Unitarias de `fibers`: fibras elásticas reproducen la rigidez y fuerzas de extremo de `frame3d`; material bilineal con fluencia, endurecimiento, descarga y recarga; elastoplástico perfecto con tensión limitada y tangente nula.
- Unitarias de validación: derivación de propiedades de fibras, centro de gravedad, conflictos con `shape`, ley no lineal sin fibras, parámetros de ley, `steps`, migración v9/v10.
- Unitarias de análisis: caso con fibras elásticas igual a `LinearStatic`; rechazo de P-Delta con fibras y de liberaciones en fibras.
- **V-NL-001:** barra axial con material bilineal (`fy = 250 MPa`, `b = 0.01`, `E = 200 GPa`, `A = 1e-3 m²`, `L = 2 m`) a 400 kN: `u = 0.1525 m` (fórmula cerrada) y caso lineal `u = 0.004 m`.
- **V-NL-002:** voladizo con sección de fibra (20×4 fibras, 0,3×0,2 m) y momento constante en punta: suma independiente de fibras en `tools/gen_cases.py`; `UZ = 0.04 m`, `RY = −0.04 rad`; caso lineal `UZ = 0.023743 m`.
- Comparación con OpenSeesPy 3.8 (`tools/compare_engines.py`): V-NL-001 y V-NL-002 coinciden en sus casos lineal y no lineal (`match`, peor error 4,2e-9 y 1,1e-6 de la tolerancia), traduciendo las fibras a `section Fiber` + `dispBeamColumn` con `Steel01` y 5 puntos de Legendre. Ver `docs/comparativa-no-lineal.md`.
