# Comparativa no lineal Struktal / OpenSees

Fecha: 2026-12-17. Struktal 0.1.0 con esquema v9 (fase 1 del plan: P-Delta) frente a OpenSeesPy 3.8.0.0 (repositorio OpenSees/OpenSees, rama `master`). OpenSees es segunda opinión externa (decisión 0013), no referencia de los casos. Las referencias de Struktal son las soluciones cerradas de `verification/cases/`.

## Resumen

| Capacidad no lineal | OpenSees | Struktal | Estado |
|---|---|---|---|
| P-Delta en barras | `geomTransf PDelta` + `elasticBeamColumn` | `NonlinearStatic` con `geometric: PDelta` | **Implementado**; verificado con solución exacta; `FORM-DIFF` frente a OpenSees por orden de convergencia |
| Detección de pérdida de estabilidad P-Delta | devuelve números por encima de la carga crítica | `partial / physical_limit` con mensaje | Struktal más estricto |
| Materiales uniaxiales elastoplásticos | `uniaxialMaterial Steel01`, `ElasticPP`, `Concrete01`, ... | no existe en el esquema | No implementado (fase 2) |
| Secciones de fibra / plasticidad distribuida | `section Fiber` + `forceBeamColumn` | no existe | No implementado (fase 2) |
| Enlaces no lineales (gap, hook, fricción, aisladores, amortiguadores) | `zeroLength`/`twoNodeLink` + materiales | no existe | No implementado (fase 3) |
| Grandes desplazamientos | `geomTransf Corotational` | solo P-Delta | No implementado (fase 4) |
| Pandeo lineal | montado con rigidez geométrica y autovalores | no existe; solver indefinido pendiente | No implementado (fase 4) |
| Historia temporal lineal y no lineal | `integrator Newmark`/`HHT`/`GeneralizedAlpha`, `Transient` | no existe | No implementado (fase 5) |
| Láminas/sólidos no lineales, capas | `ShellMITC4`/`ASDShell`/`LayeredShell`, sólidos | láminas lineales | No implementado (fase 6) |
| Construcción por etapas, fluencia, retracción, pretensado | activar/desactivar, materiales dependientes del tiempo | no existe | No implementado (fase 7) |
| Estado estacionario, PSD, FNA, fuerza objetivo, cargas móviles | comandos de frecuencia y carga móvil | no existe | No implementado (fase 8) |

**Conclusión de alcance:** Struktal solo cubre hoy la fase 1 (P-Delta en barras). **No iguala el alcance no lineal de OpenSees**; las fases 2 a 8 están planificadas en `docs/plan-no-lineal.md`.

## Ejemplo 1 — P-Delta en voladizo (implementado en ambos)

Modelo: columna vertical de 5 m, empotrada en la base, `E = 200 GPa`, `A = 0.01 m²`, `I33 = I22 = 1e-4 m⁴`, sin área de cortante (Euler–Bernoulli), carga lateral `H = 1000 N` en +X y compresión axial `P = 500 kN` en la punta. Malla de 32 tramos. `P/P_cr = 0.253`.

**Struktal** (`verification/cases/V-PD-001/model.json`, extracto):

```json
{
  "schema_version": 9,
  "frames": [{"name": "COL", "i": "A", "j": "T", "section": "B", "auto_mesh": {"segments": 32}}],
  "joint_loads": [{"pattern": "L", "joint": "T", "values": [1000.0, 0.0, -500000.0, 0.0, 0.0, 0.0]}],
  "load_cases": [
    {"type": "LinearStatic", "name": "LIN", "loads": [{"pattern": "L", "scale": 1.0}]},
    {"type": "NonlinearStatic", "name": "PD", "loads": [{"pattern": "L", "scale": 1.0}], "geometric": "PDelta"}
  ]
}
```

```bash
target/release/struktal solve verification/cases/V-PD-001/model.json
```

**OpenSeesPy 3.8** (equivalente; también en `tools/oracles/opensees_runner.py`):

```python
import openseespy.opensees as ops
E, A, I, L, H, P = 200e9, 0.01, 1e-4, 5.0, 1000.0, 5e5
ops.wipe(); ops.model("basic", "-ndm", 3, "-ndf", 6)
for i in range(33):
    ops.node(i + 1, 0.0, 0.0, L * i / 32)
ops.fix(1, 1, 1, 1, 1, 1, 1)
ops.geomTransf("PDelta", 1, 0.0, 1.0, 0.0)      # vecxz = +Y
for e in range(32):
    ops.element("elasticBeamColumn", e + 1, e + 1, e + 2, A, E, E / 2.6, 2e-4, I, I, 1)
ops.timeSeries("Constant", 1); ops.pattern("Plain", 1, 1)
ops.load(33, H, 0.0, -P, 0.0, 0.0, 0.0)
ops.system("UmfPack"); ops.numberer("RCM"); ops.constraints("Transformation")
ops.integrator("LoadControl", 1.0); ops.algorithm("Newton")
ops.test("NormDispIncr", 1e-10, 100); ops.analysis("Static")
ops.analyze(1); ops.reactions()
```

Solución exacta de viga-columna: `w(L) = H (tan(kL) − kL)/(P k)`, `θ(L) = H (sec(kL) − 1)/P`, `M(0) = −H tan(kL)/k`, con `k² = P/(EI)`.

| Magnitud | Exacta | Struktal (32 tramos) | Error Struktal | OpenSees `PDelta` (32 tramos) | Error OpenSees |
|---|---:|---:|---:|---:|---:|
| UX punta [m] | 2.7806153251e-3 | 2.7806153236e-3 | 5.4e-10 | 2.7804264564e-3 | 6.8e-5 |
| RY punta [rad] | 8.4316781113e-4 | 8.4316781066e-4 | 5.5e-10 | 8.4311006004e-4 | 6.8e-5 |
| MY base [N·m] | −6390.3076626 | −6390.3076625 | 4.7e-12 | −6390.2132282 | 1.5e-5 |
| UX caso lineal [m] | 2.0833333333e-3 | 2.0833333333e-3 | ~0 | 2.0833333333e-3 | ~0 |
| MY caso lineal [N·m] | −5000 | −5000 | ~0 | −5000 | ~0 |

- `tools/compare_engines.py`: `V-PD-001 LIN` → `match`; `V-PD-001 PD` → `FORM-DIFF` (la transformación P-Delta de OpenSees converge como O(h²); la rigidez geométrica consistente de Hermite de Struktal como O(h⁴)).
- Caso con carga 1,5 veces la de Euler (`V-PD-002`): Struktal termina en `partial / physical_limit` («stiffness is no longer positive definite»); OpenSees con `PDelta` + `Newton` devuelve números sin avisar. `tools/compare_engines.py` lo marca `ONLY-ST`.

## Ejemplo 2 — Material elastoplástico (solo OpenSees)

Barra axial de 2 m, `A = 1e-3 m²`, `E = 200 GPa`, acero `Steel01` con `fy = 250 MPa` y endurecimiento cinemático `b = 0.01`, carga axial de 400 kN.

```python
import openseespy.opensees as ops
E, A, L, fy, b = 200e9, 1e-3, 2.0, 250e6, 0.01
ops.wipe(); ops.model("basic", "-ndm", 1, "-ndf", 1)
ops.node(1, 0.0); ops.node(2, L); ops.fix(1, 1)
ops.uniaxialMaterial("Steel01", 1, fy, E, b)
ops.element("Truss", 1, 1, 2, A, 1)
ops.timeSeries("Linear", 1); ops.pattern("Plain", 1, 1); ops.load(2, 50_000.0)
ops.system("UmfPack"); ops.numberer("RCM"); ops.constraints("Transformation")
ops.integrator("LoadControl", 1.0); ops.algorithm("Newton")
ops.test("NormDispIncr", 1e-12, 50); ops.analysis("Static")
for _ in range(8):
    ops.analyze(1)
print(ops.nodeDisp(2, 1))   # 0.1525 m a 400 kN
```

| Programa | Resultado a 400 kN |
|---|---|
| OpenSees `Steel01` | `u = 0.1525 m` (cede a 250 kN en 2,5 mm; después rigidez `0,01 EA/L`) |
| Struktal (mismo modelo con `NonlinearStatic` y `geometric: None`) | `u = 0.004 m` (lineal elástico; no hay material no lineal) |

En Struktal `capabilities` declara `nonlinear_material` en `not_supported`; el esquema no tiene leyes de material no lineales. Fase 2.

## Ejemplo 3 — Sección de fibra y plasticidad distribuida (solo OpenSees)

Columna en voladizo de 4 m, sección 0,3 × 0,3 m con 20 × 20 fibras `Steel01` (`fy = 250 MPa`, `E = 200 GPa`, `b = 0.01`), elemento `forceBeamColumn` con 5 puntos de Lobatto, desplazamiento impuesto en la punta de 0,2 m.

```python
import openseespy.opensees as ops
E, fy, b, L, d = 200e9, 250e6, 0.01, 4.0, 0.3
ops.wipe(); ops.model("basic", "-ndm", 2, "-ndf", 3)
ops.node(1, 0.0, 0.0); ops.node(2, 0.0, L); ops.fix(1, 1, 1, 1)
ops.uniaxialMaterial("Steel01", 1, fy, E, b)
ops.section("Fiber", 1); ops.patch("rect", 1, 20, 20, -d/2, -d/2, d/2, d/2)
ops.beamIntegration("Lobatto", 1, 1, 5)
ops.geomTransf("PDelta", 1); ops.element("forceBeamColumn", 1, 1, 2, 1, 1)
ops.timeSeries("Linear", 1); ops.pattern("Plain", 1, 1); ops.load(2, 1.0, 0.0, 0.0)
ops.system("UmfPack"); ops.numberer("RCM"); ops.constraints("Transformation")
ops.integrator("DisplacementControl", 2, 1, 0.002); ops.algorithm("Newton")
ops.test("NormDispIncr", 1e-10, 100); ops.analysis("Static")
for _ in range(100):
    ops.analyze(1)
ops.reactions(); print(-ops.nodeReaction(1, 1))   # 467 kN a 0.2 m
```

| Programa | Cortante en la base a 0,2 m de desplazamiento |
|---|---|
| OpenSees fibra + `Steel01` | 467,4 kN (elástico sería 1265 kN; hay fluencia distribuida) |
| Struktal | No implementado: sin secciones de fibra ni materiales no lineales (fase 2) |

## Ejemplo 4 — Grandes desplazamientos (solo OpenSees)

Voladizo horizontal de 5 m, `E = 200 GPa`, `I = 1e-4 m⁴`, `A = 0.01 m²`, carga vertical en punta `P = 600 kN`.

```python
import openseespy.opensees as ops
ops.wipe(); ops.model("basic", "-ndm", 2, "-ndf", 3)
ops.node(1, 0.0, 0.0); ops.node(2, 5.0, 0.0); ops.fix(1, 1, 1, 1)
ops.geomTransf("Corotational", 1)
ops.element("elasticBeamColumn", 1, 1, 2, 0.01, 200e9, 1e-4, 1)
ops.timeSeries("Constant", 1); ops.pattern("Plain", 1, 1); ops.load(2, 0.0, -600000.0, 0.0)
ops.system("UmfPack"); ops.numberer("RCM"); ops.constraints("Transformation")
ops.integrator("LoadControl", 1.0); ops.algorithm("Newton")
ops.test("NormDispIncr", 1e-10, 100); ops.analysis("Static"); ops.analyze(1)
print(ops.nodeDisp(2))
```

| Programa | UX [m] | UY [m] | RZ [rad] |
|---|---:|---:|---:|
| OpenSees `Linear` / `PDelta` | 0 | −1,2500 | −0,3750 |
| OpenSees `Corotational` | −0,1462 | −1,2017 | −0,3640 |
| Struktal | 0 (solo P-Delta, que no actúa sin axil; sin corotacional) | −1,2500 | −0,3750 |

Struktal no tiene transformación corotacional ni grandes desplazamientos (F12-004, fase 4).

## Ejemplo 5 — Historia temporal no lineal y enlaces no lineales (solo OpenSees)

```python
# SDOF no lineal: masa 1000 kg, zeroLength con Steel01 (k = 1e5 N/m, Fy = 1000 N, b = 0.02)
# carga escalón de 2000 N, Newmark 0.5/0.25, 500 pasos de 0.005 s
ops.uniaxialMaterial("Steel01", 1, 1000.0, 1.0e5, 0.02)
ops.element("zeroLength", 1, 1, 2, "-mat", 1, "-dir", 1)
ops.mass(2, 1000.0)
ops.integrator("Newmark", 0.5, 0.25); ops.analysis("Transient")
# desplazamiento máximo ≈ 1,02 m (elástico sería ≈ 0,04 m en la misma ventana)
```

- OpenSees: `zeroLength`/`twoNodeLink` con `ElasticPPGap`, `Hysteretic`, `ViscousDamper`, etc.; integración `Newmark`, `HHT`, `GeneralizedAlpha`.
- Struktal: `capabilities` declara `time_history` y `nonlinear_links` en `not_supported`; F11-001..004 y F04-007/F12-003 están `specified` (fases 5 y 3).

## Cómo reproducir la parte implementada

```bash
cargo build --release
./target/release/struktal verify --backend faer verification/cases/V-PD-001/case.json verification/cases/V-PD-002/case.json
./target/release/struktal verify --backend skyline verification/cases/V-PD-001/case.json verification/cases/V-PD-002/case.json
python3 tools/compare_engines.py --struktal target/release/struktal --engine opensees=/ruta/al/python/con/openseespy V-PD-001 V-PD-002
```

Salida esperada de `compare_engines.py`: `V-PD-001 LIN` `match`, `V-PD-001 PD` `FORM-DIFF`, `V-PD-002 LIN` `match`, `V-PD-002 PD` `ONLY-ST` (Struktal `physical_limit`, OpenSees devuelve números).
