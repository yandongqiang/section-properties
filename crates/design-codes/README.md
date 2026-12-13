# design-codes

Design-code data and checks, kept separate from the general solvers (`structural-analysis`) and from the model (`structural-model`). This crate does not use a GUI.

| Module | Content |
|---|---|
| `psc_design` | JTG 3362-2018 PSC checks: flexure, shear, cracking, stresses, construction, crack width, deflection. |
| `time_dependent` | JTG 3362 Annex C / CEB-FIP 1990 creep and shrinkage, plus `ParamInfo` metadata. |
| `prestress` | JTG 3362 §6.2 prestress losses. |
| `jtg_d60` | JTG D60-2015 moving-load values: lane load, vehicle, impact factor, lane factors. |
| `materials` | Bundled GB / JTG / EN / ASTM material database. Each row has a verification status. |

Every code value has a default (the code value) and a verification status (`verified` / `partial` / `unverified`). The app lets the user edit each value and reset it.

Dependencies: `section-properties` only.
