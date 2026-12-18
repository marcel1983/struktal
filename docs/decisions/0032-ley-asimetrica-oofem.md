# 0032 — Ley uniaxial asimétrica elástica portada de OOFEM (F12-001)

Fecha: 2026-12-17. Estado: aceptada.

## Decisión

Se porta a Struktal la ley `IsotropicAsymmetric1DMaterial` de OOFEM (`src/sm/Materials/1D/isoasymm1d.C`, Copyright (C) 1993-2025 Borek Patzak, LGPL-2.1-or-later). El aviso y el texto de la licencia están en `THIRD_PARTY_NOTICES.md` y `LICENSES/LGPL-2.1.txt`; la cabecera de `crates/struktal-elements/src/fibers.rs` identifica el archivo de origen.

## Modelo

`materials[].nonlinear` admite `AsymmetricElastic` (esquema v11):

- `tension_modulus` (Et, módulo en tracción); el módulo `e` del material es el de compresión (Ec).
- `tension_failure_strain` opcional (> 0) y `compression_failure_strain` opcional (< 0): fuera de ese intervalo la tensión y la tangente son nulas (sin rigidez residual artificial).
- `smoothing` (m, por defecto 15, > 0).

## Formulación

Para `x = m ε`, mientras no falla:

- `σ = 0.5 (Et − Ec) ln(cosh x)/m + 0.5 (Ec + Et) ε`, con `ln(cosh x)` evaluado de forma estable;
- `Et_tan = Ec + 0.5 (1 + tanh x)(Et − Ec)`.

Es una ley elástica no lineal sin estado plástico; en el elemento de fibra se evalúa por fibra y punto de integración como las demás. Un fallo devuelve tensión y tangente nulas; si toda la sección falla, la tangente global puede ser singular y el caso termina en `partial / physical_limit` o no convergencia, sin regularización.

## Verificación

- Unitarias de `fibers`: fórmula, tangente, asimetría tracción/compresión y fallo.
- Unitarias de validación: parámetros y rechazo en esquemas anteriores a v11.
- **V-MAT-001:** barra con sección de fibra y material `AsymmetricElastic` (Ec = 10 GPa, Et = 30 GPa, m = 15) a 100 kN en tracción y en compresión; deformación obtenida por bisección independiente de la fórmula en `tools/gen_cases.py`. Pasa con ambos backends. OpenSees no tiene esta ley exacta: se marca `n/a` en la comparación externa; la referencia es la fórmula y la bisección independiente.

## Límites

Ley elástica asimétrica, no plástica; sin comparación con OOFEM ejecutándose; `oracle_pending` frente a SAP2000.
