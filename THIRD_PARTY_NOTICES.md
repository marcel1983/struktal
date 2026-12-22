# Avisos de terceros

Struktal incorpora o toma como base código de los proyectos siguientes. Sus avisos y licencias se conservan aquí.

## PyNiteFEA 3.3.0

- Proyecto: https://github.com/JWock82/Pynite (PyPI: `PyNiteFEA` 3.3.0)
- Copyright: Copyright (c) 2018 D. Craig Brinck
- Licencia: MIT (texto completo abajo)

Código portado a Rust (decisiones 0031 y 0045): la lógica de iteración de conjunto activo para barras solo tracción / solo compresión, adaptada de `Pynite/Analysis.py` (`_first_order`, `_check_TC_convergence`, `_PDelta` en lo relativo al estado activo de barras) y el comportamiento de rigidez nula de una barra inactiva de `Pynite/Member3D.py`; y las rótulas plásticas concentradas y el pushover adaptativo de `Pynite/Section.py` (`SteelSection.Phi`, `G`), `Pynite/Member3D.py` (`km`, `_hinge_gradients`, `lamb`, convención de fuerzas de extremo) y `Pynite/Analysis.py` (`_pushover_step`, `_yield_fraction`, `_load_step_ratio`, `_check_pushover_stiffness`, `analyze_pushover`). La implementación Rust está en `crates/struktal-analysis/src/linear_static.rs` (`run_tc_case`, `update_tc_active`, `FrameStiffness::inactive`, `pushover_step`, `run_pushover_case`) y `crates/struktal-elements/src/plasticity.rs`. No se copió código Python literal: se portó la formulación y el flujo del algoritmo, manteniendo esta atribución y la licencia MIT. La matriz de reducción plástica no incluye la rigidez residual de PyNite (`RESIDUAL_HINGE_STIFFNESS`), por decisión 0045.

```
MIT License

Copyright (c) 2018 D. Craig Brinck

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## OOFEM

- Proyecto: https://github.com/oofem/oofem
- Copyright: Copyright (C) 1993-2025 Borek Patzak, Czech Technical University, Faculty of Civil Engineering
- Licencia: GNU Lesser General Public License v2.1 o posterior (LGPL-2.1-or-later), compatible con el proyecto en los términos de la propia LGPL. Los archivos derivados conservarán el aviso de copyright y licencia de OOFEM.

OOFEM se usa como base para las fases avanzadas del plan (`docs/plan-opensees.md`, decisiones 0031 y 0032).

Código portado: la ley uniaxial `IsotropicAsymmetric1DMaterial` de `src/sm/Materials/1D/isoasymm1d.C` se ha portado a `UniaxialLaw::AsymmetricElastic` en `crates/struktal-core/src/model.rs` y a `FiberMaterial::AsymmetricElastic` en `crates/struktal-elements/src/fibers.rs` (fórmula de tensión y tangente con transición suave y fallo por deformación). La ley de daño `Mazars` se ha portado como reducción uniaxial de `MazarsMaterial` de `src/sm/Materials/ConcreteMaterials/mazarsmodel.C` (`UniaxialLaw::Mazars` y `FiberMaterial::Mazars`: deformación equivalente con contracción de Poisson, funciones `gt`/`gc` y umbral de daño, decisión 0049). La ley `Concrete` se implementó desde cero tomando `src/sm/Materials/ConcreteMaterials/concrete2.C` y `concretefcm.C` como referencia conceptual de la envolvente y de la histéresis de descarga/recarga; no se copió código. OpenSees `Concrete02` se usa solo como segunda opinión externa en `tools/compare_engines.py`, sin incorporar código de OpenSees. Los algoritmos de control no lineal de `src/core/nlinearstatic.C`, `src/core/nrsolver.C` y `src/core/calmls.C` se tomaron como referencia para el control directo por desplazamiento, la restricción cilíndrica CALM, la adaptación de longitud de paso y los reinicios de `NonlinearControl` en `crates/struktal-core/src/model.rs` y `crates/struktal-analysis/src/linear_static.rs` (decisión 0046). El caso de pandeo lineal y su planteamiento de solución lineal de referencia más autovalores de la matriz de tensión inicial se basan en `src/sm/EngineeringModels/linearstability.C` y su cabecera (decisión 0047), con implementación propia en `crates/struktal-core/src/model.rs`, `crates/struktal-math/src/eigen.rs` y `crates/struktal-analysis/src/linear_static.rs`. Para la formulación corotacional de la decisión 0048 se estudiaron `src/sm/Elements/Beams/libeam3dnl.C` y su cabecera como referencia conceptual, sin copiar código; la cinemática y la tangente se implementan desde cero en `crates/struktal-elements/src/corotational.rs`. El planteamiento de dinámica no lineal de `src/core/nlineardynamic.C` y `diidynamic.C` se tomó como referencia conceptual para `LoadCase::TimeHistory` (decisión 0051), con integración Newmark/HHT, actualización de estado confirmado y control de convergencia implementados desde cero en `crates/struktal-core/src/model.rs`, `validate.rs` y `crates/struktal-analysis/src/linear_static.rs`; no se copió código de OOFEM. El texto de la LGPL-2.1 está en `LICENSES/LGPL-2.1.txt`. Otros módulos de OOFEM se portarán más adelante con el mismo aviso.
