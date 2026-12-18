# 0028 — P-Delta en barras (F08-005)

Fecha: 2026-12-17. Estado: aceptada. Primera fase de `docs/plan-no-lineal.md`.

## Modelo

Esquema v9: `LoadCase::NonlinearStatic { name, loads, geometric, max_iterations, tolerance }`.

- `geometric`: `None` (por defecto; se resuelve como estático lineal y queda reservado para materiales no lineales) o `PDelta`.
- `max_iterations`: por defecto 50, mínimo 1.
- `tolerance`: cambio relativo L2 de los desplazamientos libres entre iteraciones; por defecto 1e-10, finito y > 0.
- Los archivos anteriores a v9 con un caso `NonlinearStatic` se rechazan; los demás migran sin cambios.
- Un caso no lineal no puede entrar todavía en una combinación; la validación lo rechaza con causa propia.

## Formulación

- **Rigidez geométrica consistente** (`frame3d::geometric_stiffness`): `N ∫ N_i' N_j' dx` con las funciones cúbicas de Hermite en cada plano de flexión, con `N` positivo en tracción. Nula sin axil, rigidiza en tracción y ablanda en compresión. No tiene rigidez geométrica axial ni torsional. Con secciones con área de cortante se usa la misma matriz de Hermite (aproximación; pendiente de afinar con funciones de Timoshenko).
- **Iteración:** se resuelve primero el caso elástico; en cada iteración se obtiene el axil medio de cada barra (media de las acciones en sus dos extremos), se arma `K_e + K_g(N)` con la misma condensación de liberaciones y se vuelve a resolver con la carga completa. Se para cuando el cambio relativo de desplazamientos es `<= tolerance`. Si no converge en `max_iterations`, el caso termina en `error / numerical_non_convergence` con el último cambio.
- **Límite físico:** si la rigidez actualizada deja de ser definida positiva (o falla la condensación de liberaciones), el caso termina en `partial / physical_limit` indicando que se alcanzó el pandeo o la inestabilidad. No se regulariza.
- **Comprobación de equilibrio:** las fuerzas internas de la rigidez total menos las de la rigidez elástica dan la resultante geométrica; el resultado aplicado se corrige con ella para comparar contra las reacciones (en vez de usar posiciones deformadas aproximadas). Así la comprobación de equilibrio sigue siendo exacta para cargas de nudo, vano, asientos y liberaciones.
- **Limitaciones declaradas:** solo barras; un caso P-Delta con áreas se rechaza con causa. Sin combinaciones. Sin P-Delta en láminas ni grandes desplazamientos. `oracle_pending` frente a SAP2000.

## Verificación

- Unitarias de `frame3d`: rigidez geométrica nula sin axil, simétrica, igual a `N ∫ v'² dx` por Gauss de 4 puntos, y tracción/compresión rigidizan/ablandan.
- Unitarias de validación: esquema v9, valores por defecto, errores de `max_iterations` y `tolerance`, patrón desconocido, combinación rechazada y archivo v8 rechazado.
- Unitarias de análisis: no lineal sin geometría igual a lineal, no convergencia con una iteración y rechazo con láminas.
- **V-PD-001:** columna en voladizo con compresión axial y carga lateral en punta; caso lineal y P-Delta contra la solución exacta de viga-columna (funciones de estabilidad). Malla de 32 tramos; error relativo de Struktal ~5e-10 frente a 1e-8 de tolerancia.
- **V-PD-002:** carga 1,5 veces la de Euler; el caso P-Delta termina en `partial / physical_limit` y el lineal se resuelve.
- Comparación con OpenSeesPy 3.8 (decisión 0013): `V-PD-001` coincide con OpenSees `PDelta` en el caso lineal; en P-Delta hay `FORM-DIFF` porque la transformación P-Delta de OpenSees converge como O(h²) (error 6,8e-5 con 32 tramos) y la rigidez geométrica consistente de Struktal como O(h⁴) (5,4e-10). En `V-PD-002`, Struktal detecta la pérdida de definición positiva y OpenSees devuelve números.
