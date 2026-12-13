# midas Civil NX GUI / ribbon map: summary

Data: `civil_nx_ribbon.json` (generator: `build.py`). Retrieved 2026-12-08, all text-only (no screenshots were checked).

## How the map was built
- The main source is the official **MIDAS Support "Online Help_CIVIL NX"** help center (https://support.midasuser.com/hc/en-us/categories/29005878321433-Online-Help-CIVIL-NX). Its section tree follows the ribbon:
  - level 1 = tab
  - level 2 = group (for Load and Results, a "Load Type"/"Result Type" mode instead)
  - level 3 = dropdown button, or a group under a mode
- I checked group names against the paths given in official CIVIL NX tutorials, e.g. `[Load] Tab > [Load Type] Group > Moving Load > [Moving Load Analysis Data] Group > Traffic Line Lanes`, `[Results] Tab > [Result Display] Group > Forces > Beam Diagrams`, `[Boundary] Tab > [Tables] Group > Boundary Tables > Rigid Link`, `[Project] Tab > [Setting] Group > Unit System`.
- Command names are the help article titles. Real ribbon labels are often shorter (for example "Moving Load" rather than "Moving Load Analysis Control", or "Influ. Lines").

## Tabs, in help-center order (actual ribbon order not checked against screenshots)
| # | Tab | Groups | Commands | Dropdown items | Confidence | Notes |
|---|-----|--------|----------|----------------|-----------|-------|
| 0 | File (app menu) | – | 14 | 6 (Export) | high (Export items: low) | |
| 1 | Project | 4 | 12 | 0 | high | new in NX: Management, Settings (Unit System, Structure Type), Group, Bill |
| 2 | View | 8 | 36 | 0 | high | |
| 3 | Structure | 6 | 13 | 7 | high | wizards: Base Model, RC, PSC, Steel, Cable, RSI |
| 4 | Node / Element | 6 | 36 | 13 | high | includes the Query group |
| 5 | Properties | 5 | 17 | 31 | high | |
| 6 | Boundary | 6 | 16 | 17 | high | |
| 7 | Load | 1 selector + 23 groups across 9 modes | 94 | 34 | high | mode-switching tab |
| 8 | Analysis | 2 | 12 | 3 | high | |
| 9 | Results | 1 selector + 22 groups across 4 modes | 44 | 103 | medium | mode-switching; some group placement inferred |
| 10 | Pushover | 8 | 18 | 0 | high | 5 dropdowns not retrieved |
| 11 | Design | 7 | 77 | 0 | medium | PSC/Common/Steel/RC/SRC/Composite; 7 dropdowns not retrieved |
| 12 | Rating | 3 | 10 | 0 | medium | 5 dropdowns not retrieved |
| 13 | Apps | 1 | 13 | 0 | medium | replaces Tools; grouping not checked |

Totals: 103 groups, 398 commands and 208 dropdown items, plus 14 File menu entries.

Load modes: Static Loads, Temperature, Prestress, Moving Load, Dynamic Loads, Construction Stage, Heat of Hydration, Settlement, Misc.
Results modes: Analysis Result, Bridge Specialization, Time History Analysis, Heat of Hydration.

Civil NX has **no separate PSC, Query or Tools tab**:
- PSC design is a group on the Design tab.
- Query is a group on the Node/Element tab.
- Tools became Apps.
- Structure Type, Unit System and Groups moved to the new Project tab.

## Panes and other UI (`panes`, `status_bar`, `other_ui` in the JSON)
- **Checked against the Civil NX Frameworks Configuration article:** Model Window (multiple windows, each with its own coordinate system), ribbon, Tree Menu, Tree Menu 2, Stage Step dropdown, View Navigation, tabbed Icon toolbar, Task Pane, Context Menu, Table Window and Message Window.
- **Status bar:** Status, hovered node/element number, UCS and GCS coordinates, selected count, Unit Change, View Controller, Scale Slider and Scale Level Box.
- **Tree Menu tabs** (Menu, Tables, Group, Works): these come from the **Gen NX** Tree Menu article. A Report tab appears in classic Civil only. Confidence: medium.

## Gaps / not verified
1. **Some dropdown items were never fetched.** support.midasuser.com returned HTTP 429 and I stopped there. The JSON marks each of these as "not retrieved":
   - Design: Design Position, General Design Table, Steel Design Table, Concrete Code Design / Check, Meshed Design, SRC Design Tables
   - Rating: General Design Tables, AASHTO, CS454/20
   - Pushover: Hinge Result Tables and the Pushover Diagram dropdowns
   - Structure: PSC Box Bridge, PSC Bridge Option, Composite Option
   - File: Import sub-items
   - Not fetched at all: the Type of Display, Task Pane, Keyboard Shortcuts and Table Tool articles
2. **No screenshots were checked**, so these are unconfirmed:
   - the exact tab order, button labels, icon sizes and split-button pairing (for example Translate Nodes/Elements)
   - the widget style of the Load Type / Result Type selectors
   - whether Design is also mode-switching
3. **Results placement:** where Reactions, Deformations and Stresses sit, and the Detail, Mode Shape, Damping and RS groups, is inferred by analogy. Only Forces, Influ. Lines and Moving Tracer are confirmed by the tutorials.
4. **Quick Access Toolbar:** no NX source found. The listed items are labelled `inferred`.
5. **Properties window and Query/Info window:** not found in NX sources.
6. **Select toolbar:** the selection modes are not documented in the NX help.
7. **Status bar:** no snap or filter controls are mentioned in it.
8. **File > Export items** come from the midas Gen 2020 manual (low confidence).
9. **Small spelling fixes:** I corrected obvious typos in help titles, e.g. "Generatior" to "Generator" and "Properites" to "Properties". "未知荷重係数" is rendered as "Unknown Load Factor".

## Sources
- Category index: https://support.midasuser.com/hc/en-us/categories/29005878321433-Online-Help-CIVIL-NX
- Frameworks Configuration: https://support.midasuser.com/hc/en-us/articles/13437262359193-Frameworks-Configuration
- About 90 help-center section pages under https://support.midasuser.com/hc/en-us/sections/… (each one is cited on its group in the JSON)
- Tutorials:
  - Moving Load EN1991-2: https://support.midasuser.com:443/hc/en-us/articles/46903969677977--CIVIL-NX-Moving-Load-Anlaysis-as-per-EN1991-2
  - PC Cable-Stayed: https://support.midasuser.com:443/hc/en-us/articles/45821010549401--CIVIL-NX-Final-and-Forward-Construction-Stage-Analysis-for-a-PC-Cable-Stayed-Bridge-Part-I
  - I-Girder Composite: https://support.midasuser.com:443/hc/en-us/articles/45820908965913--CIVIL-NX-Construction-Stage-Analysis-of-an-I-Girder-Bridge-Using-Composite-Section
  - Arch AASHTO: https://support.midasuser.com:443/hc/en-us/articles/47452536731417--CIVIL-NX-Single-Span-Arch-Bridge-Modeling-and-Structural-Analysis-AASHTO
- FAQs:
  - Temperature gradient: https://support.midasuser.com/hc/en-us/articles/26962289385369--CIVIL-NX-How-to-input-temperature-gradient-load-for-a-general-or-PSC-section
  - Section Manager: https://support.midasuser.com/hc/en-us/articles/26903507354521--CIVIL-NX-How-to-reduce-the-section-capacity-to-model-a-cracked-section-approximately
- Tree Menu (Gen NX): https://support.midasuser.com:443/hc/en-us/articles/30023333119129-Tree-Menu
- Classic Civil Frame Work: https://manual.midasuser.com/en_common/civil/910/Start/GUI_Information/Frame_Work.htm
- Gen 2020 Export: https://manual.midasuser.com/EN_common/gen/820/Start/01_File/Export.htm
