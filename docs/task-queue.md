# Cola de tareas del plan OpenSees

Bucle de trabajo: tomar la primera tarea `pendiente`, implementarla completa (modelo/validación, cálculo, prueba independiente, comparación externa si aplica, documentación y comprobaciones locales), pasarla a `hecho` en este archivo y en `docs/agent-state.md`, actualizar el PR y repetir con la siguiente. No se abre un PR nuevo apilado sobre otro: se sigue en la rama/PR activos hasta que se integren.

| # | Tarea | Fase | Fuente / base | Estado |
|---|---|---|---|---|
| 1 | P-Delta en barras (F08-005) | F1 | Propia, decisiones 0028 | Hecho |
| 2 | Materiales bilineal / elastoplástico perfecto y secciones de fibra (F12-001, F12-002 parcial) | F2 | Propia, decisión 0029 | Hecho |
| 3 | Barras solo tracción / solo compresión (F04-009) | F3 | PyNiteFEA 3.3.0 MIT, decisión 0031 | Hecho |
| 4 | Ley uniaxial asimétrica elástica (F12-001 parcial) | F2 | OOFEM `isoasymm1d.C` LGPL-2.1-or-later, decisión 0032 | Hecho |
| 4b | Secciones con I33/I22/J nulos (pórticos 2D) y guarda de cargas de vano sin rigidez | F0/F2 | Propia, decisión 0033 | Hecho |
| 5 | Rótulas plásticas concentradas y pushover adaptativo | F2/F3 | PyNiteFEA `Analysis._pushover_step`, `Section.SteelSection`, `Member3D.km` | Pendiente (siguiente) |
| 6 | Control por desplazamiento y longitud de arco; backend indefinido/no simétrico | F1 | OOFEM `nlinearstatic.C`/`nrsolver`/`calmls` | Pendiente |
| 7 | Pandeo lineal (F08-006) | F4 | OOFEM `linearstability.C` | Pendiente |
| 8 | Grandes desplazamientos corotacionales y P-Delta con fibras (F12-004) | F4 | OOFEM `libeam3dnl.C`; OpenSees Corotational | Pendiente |
| 9 | Materiales de hormigón, histéresis y daño (F12-001) | F2 | OOFEM `ConcreteMaterials/`, `mazarsmodel.C` | Pendiente |
| 10 | Enlaces no lineales, cables y tendones (F04-007, F12-003, F05-001/002) | F3 | OpenSees `zeroLength`/`twoNodeLink`; OOFEM | Pendiente |
| 11 | Historia temporal lineal y no lineal (F11-001..004) | F5 | OOFEM `nlineardynamic.C`, `diidynamic.C` | Pendiente |
| 12 | Láminas por capas y sólidos no lineales (F03-004..007) | F6 | OOFEM `Shells/mitc4.C`, `shell7base.C` | Pendiente |
| 13 | Construcción por etapas, fluencia, retracción y pretensado (F13-001..003) | F7 | OOFEM | Pendiente |
| 14 | Brechas lineales: cargas proyectadas, temperatura, ejes locales de nudo, I23, I22/J nulas, links lineales | F0 | Propia | Pendiente |
| 15 | Análisis avanzados: PSD/FNA/fuerza objetivo, cargas móviles, S2K no lineal, rendimiento (F14, F15, F19) | F8 | OOFEM `tm/EngineeringModels/` | Pendiente |
