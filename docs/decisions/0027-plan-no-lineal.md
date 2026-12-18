# 0027 — Plan para igualar el alcance no lineal de OpenSees

Fecha: 2026-12-17. Estado: aceptada.

## Decisión

Se adopta `docs/plan-no-lineal.md` como hoja de ruta para cubrir el alcance no lineal de OpenSees que interesa al perfil SAP2000. Puntos de arquitectura:

- **Sin código de OpenSees.** Su licencia Regents no es compatible con AGPL-3.0. OpenSeesPy sigue siendo solo una segunda opinión externa opcional (decisión 0013), no la referencia de los casos.
- **Casos no lineales como casos de carga versionados.** El esquema v9 añade `NonlinearStatic` con `geometric` (`None` o `PDelta`), `max_iterations` y `tolerance`. Los casos no lineales no entran todavía en combinaciones; la validación lo rechaza con causa.
- **Fases completas.** Cada fase se cierra con modelo, validación, cálculo, prueba independiente, documentación y comprobaciones locales; no se marca como verificado lo que no lo esté.
- **Estado de prueba y retorno** en materiales, secciones y elementos, **Newton incremental** con control de carga/desplazamiento/arco y **solver para matrices indefinidas o no simétricas** como base de las fases 2 y 4. La elección del backend indefinido queda como decisión pendiente.
- **Resultados versionados:** el esquema de resultados pasa a v2 con el bloque opcional `nonlinear` (geometría, iteraciones, cambio relativo, convergencia).

## Estado

Fase 0 (plan y esquema) y fase 1 (P-Delta en barras, decisión 0028) hechas. Fases 2 a 8 planificadas. El alcance no lineal de OpenSees **no está igualado todavía**.
