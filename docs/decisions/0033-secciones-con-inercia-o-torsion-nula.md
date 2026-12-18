# 0033 — Secciones con inercia o torsión nulas (F02-001)

Fecha: 2026-12-17. Estado: aceptada.

## Decisión

La validación de secciones generales admite `i33`, `i22` y `j` iguales a cero (finitos y >= 0), además de positivos. Es habitual en pórticos 2D con `i22 = j = 0` y los grados fuera del plano restringidos o ligados. Las secciones con forma o fibras siguen derivando valores positivos.

`frame3d::fixed_end_plane` devuelve reacciones de empotramiento nulas cuando `E·I = 0` en un plano, en vez de dividir por cero al construir las cargas nodales equivalentes (aunque no haya cargas en ese plano). Si los grados sin rigidez no están restringidos, el diagnóstico de mecanismos existente los detecta.

## Verificación

- `V-ZERO-001`: viga en voladizo en el plano 1-2 con `i22 = j = 0`, grados fuera del plano restringidos; `UZ`, `RY` y reacciones contra la viga de Euler–Bernoulli. Pasa con ambos backends.
- Unitarias: validación de secciones con ceros y rechazo de negativos/NaN; cargas de empotramiento finitas y nulas en un plano sin rigidez.

## Límites

Sin producto de inercia `I23` ni secciones con área nula; las cargas transversales en un plano de rigidez nula no se pueden equilibrar (se informa como mecanismo si no hay otras rigideces).
