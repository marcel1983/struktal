# 0030 — Plan para alcanzar a OpenSees

Fecha: 2026-12-17. Estado: aceptada.

## Decisión

Se adopta `docs/plan-opensees.md` como plan vigente para alcanzar la paridad funcional con OpenSees en el análisis estructural del perfil SAP2000. Puntos acordados:

- **Alcance:** estática lineal/no lineal, materiales y secciones, barras/láminas/sólidos, enlaces, dinámica e historia temporal, etapas y análisis avanzados. Quedan fuera de la paridad fiabilidad, optimización, sensibilidad, paralelismo y scripting Tcl.
- **Método:** paridad por capacidad verificada; OpenSeesPy sigue siendo solo segunda opinión externa (decisión 0013); sin código de OpenSees por licencia.
- **Prioridad:** F1 (solver indefinido/no simétrico y control por desplazamiento/arco) es bloqueante de F2/F4/F5; F0 (arnés de paridad y brechas lineales) avanza en paralelo; después F2 (materiales/secciones), F3 (enlaces), F4 (geometría no lineal/pandeo), F5 (historia temporal), F6 (láminas/sólidos), F7 (etapas/tiempo) y F8 (avanzados/E-S/rendimiento).
- **Sin cambio de estados en `spec/features.csv`:** este cambio es solo de planificación; el detalle de la parte no lineal ya ejecutada sigue en `docs/plan-no-lineal.md`.

## Estado

Plan vigente. Fases 1 y 2 parciales del plan no lineal ya ejecutadas; F0 parcial y F1–F8 con los estados de `docs/plan-opensees.md`.
