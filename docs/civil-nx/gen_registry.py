#!/usr/bin/env python3
"""Generate apps/viewport-poc/src/ui/nx/registry_data.rs from the Civil NX
ribbon research JSON (docs/civil-nx/civil_nx_ribbon.json).

One-shot bootstrap: after generation, registry_data.rs is the source of
truth and is edited by hand when a placeholder gets wired.  Re-running this
script overwrites hand edits — only do that to re-import a new research
snapshot, and port the wiring in MAP / EXTRAS below first.

Usage: python3 docs/civil-nx/gen_registry.py
"""
import json, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
SRC = os.path.join(HERE, "civil_nx_ribbon.json")
OUT = os.path.join(ROOT, "apps/viewport-poc/src/ui/nx/registry_data.rs")

# Tab → work module.
MODULE = {
    "Project": None, "View": None, "Structure": "M::Model",
    "Node / Element": "M::Model", "Properties": "M::Section",
    "Boundary": "M::Model", "Load": "M::Load", "Analysis": "M::Analysis",
    "Results": "M::Results", "Pushover": None, "Design": None,
    "Rating": None, "Apps": None,
}

# Default roadmap phase for placeholders, by tab (overridden per command).
PHASE = {
    "File": 9, "Project": 2, "View": 2, "Structure": 8, "Node / Element": 2,
    "Properties": 3, "Boundary": 4, "Load": 5, "Analysis": 5,
    "Results": 5, "Pushover": 9, "Design": 9, "Rating": 9, "Apps": 9,
}
# Per Load / Results mode.
MODE_PHASE = {
    "Static Loads": 5, "Temperature": 5, "Prestress": 8, "Moving Load": 8,
    "Dynamic Loads": 6, "Construction Stage": 7, "Heat of Hydration": 9,
    "Settlement": 5, "Misc.": 9, "Analysis Result": 5,
    "Bridge Specialization": 8, "Time History Analysis": 6,
}

# (tab, command) → ("done"|"part"|"builtin", rust Command expr or None, phase, note)
# "builtin": partial, no command — available through viewport interaction.
MAP = {
    # File
    ("File", "New Project"): ("done", "C::New", 0, ""),
    ("File", "Open Project"): ("done", "C::Open", 0, ".saproject files"),
    ("File", "Close Project"): ("part", "C::ClearProject", 2, "clears the model; no multi-document"),
    ("File", "Save"): ("done", "C::Save", 0, ""),
    ("File", "Save As"): ("done", "C::SaveAs", 0, ""),
    ("File", "Save Current Stage As"): (None, None, 7, ""),
    ("File", "Graphic Files"): ("part", "C::Screenshot", 9, "viewport BMP screenshot only"),
    # Project
    ("Project", "Unit System"): (None, None, 2, "model is fixed SI (N, m)"),
    ("Project", "Structure Type"): (None, None, 2, "always 3-D frame"),
    ("Project", "Structure Group"): (None, None, 7, ""),
    ("Project", "Boundary Group"): (None, None, 7, ""),
    ("Project", "Define Load Group"): (None, None, 7, ""),
    ("Project", "Tendon Group"): (None, None, 8, ""),
    ("Project", "Change Boundary Group"): (None, None, 7, ""),
    ("Project", "Change Load Group"): (None, None, 7, ""),
    ("Project", "Bill of Material"): (None, None, 5, ""),
    # View
    ("View", "Initial View"): ("done", "C::ResetView", 0, ""),
    ("View", "View Point"): ("part", "C::StandardView(StandardView::Iso)", 2,
                             "Iso here; Front/Top/Right/Back/Left/Bottom via the view cube and palette"),
    ("View", "Pan"): ("builtin", None, 2, "middle-drag / Shift-drag in the viewport"),
    ("View", "Rotate"): ("builtin", None, 2, "right-drag orbit in the viewport"),
    ("View", "Zoom"): ("part", "C::Fit", 2, "Zoom Fit + mouse wheel; no zoom window"),
    ("View", "Capture"): ("part", "C::Screenshot", 2, "BMP to Pictures\\section-properties"),
    ("View", "Rendering Option"): ("part", "C::ToggleShading", 2, "shading on/off only (GPU renderer)"),
    ("View", "Active"): ("part", "C::ShowAll", 2, "Show All (unhide) only; activate/deactivate planned"),
    ("View", "Select"): ("part", "C::SelectAll", 2, "Select All + click/box select in the viewport; no polygon / by-ID"),
    ("View", "Unselect"): ("done", "C::ClearSelection", 0, ""),
    ("View", "Grids"): ("done", "C::ToggleGrid", 0, "ground grid"),
    # Structure
    ("Structure", "Base Structures"): ("part", "C::LoadPreset(PresetModel::Grid3x3)", 2,
                                       "sample models only (File › Sample models)"),
    ("Structure", "Rail Track Analysis Model"): (None, None, 9, ""),
    ("Structure", "Rail Track Analysis Report"): (None, None, 9, ""),
    # Node / Element
    ("Node / Element", "Create Nodes"): ("part", "C::SwitchModule(M::Model)", 2, "by coordinates in the Properties panel (Model)"),
    ("Node / Element", "Create Element"): ("part", "C::SwitchModule(M::Model)", 2, "BEAM (3-D frame) only, by node i / j"),
    ("Node / Element", "Delete Nodes"): ("done", "C::DeleteSelection", 0, "deletes the selection; attached elements cascade"),
    ("Node / Element", "Delete Elements"): ("done", "C::DeleteSelection", 0, "deletes the selection"),
    ("Node / Element", "Node Numbering"): ("done", "C::ToggleNodeLabels", 0, ""),
    ("Node / Element", "Edit Nodes"): ("part", "C::SwitchModule(M::Model)", 2, "coordinates via double-click quick edit / Properties panel"),
    ("Node / Element", "Node Table"): ("done", "C::OpenTable(TableKind::Node)", 0, "read-only"),
    ("Node / Element", "Node Local Axis"): (None, None, 4, ""),
    ("Node / Element", "Edit Elements"): ("part", "C::SwitchModule(M::Model)", 2, "connectivity via quick edit / Properties panel"),
    ("Node / Element", "Element Table"): ("done", "C::OpenTable(TableKind::Element)", 0, "read-only"),
    ("Node / Element", "Check Element Local Axis"): ("done", "C::ToggleLocalAxes", 0, "for the selected element"),
    ("Node / Element", "Change Element Parameters"): ("part", "C::SwitchModule(M::Model)", 2, "section / reference vector / releases in the Properties panel"),
    ("Node / Element", "Display Free Edge / Face"): (None, None, 9, "needs plate / solid elements"),
    ("Node / Element", "Auto-Mesh Planar Area"): (None, None, 9, "needs plate elements"),
    ("Node / Element", "Map-Mesh 4-Node Area"): (None, None, 9, "needs plate elements"),
    ("Node / Element", "Define Domain"): (None, None, 9, ""),
    ("Node / Element", "Define Sub-Domain"): (None, None, 9, ""),
    ("Node / Element", "Query Nodes"): ("part", "C::SwitchModule(M::Model)", 2, "select a node; the Properties panel shows it"),
    ("Node / Element", "Query Elements"): ("part", "C::SwitchModule(M::Model)", 2, "select an element; the Properties panel shows it"),
    # Properties
    ("Properties", "Material Properties"): ("part", "C::SwitchModule(M::Model)", 3, "E / G / density per element; no material database"),
    ("Properties", "Time Dependent Material"): (None, None, 7, ""),
    ("Properties", "Material Link"): (None, None, 7, ""),
    ("Properties", "Plastic Material"): (None, None, 9, ""),
    ("Properties", "Section Data"): ("part", "C::SwitchModule(M::Section)", 3,
                                    "section builder (section-properties crate) + A / Iy / Iz / J per element; no section DB / PSC / tapered"),
    ("Properties", "Thickness"): (None, None, 9, "needs plate elements"),
    ("Properties", "Effective Width Scale Factor"): (None, None, 8, ""),
    ("Properties", "Inel. Control Data"): (None, None, 9, ""),
    ("Properties", "Inelastic Hinge"): (None, None, 9, ""),
    ("Properties", "Inelastic Material"): (None, None, 9, ""),
    ("Properties", "Moment Curvature Curve"): (None, None, 9, ""),
    ("Properties", "Group Damping : Element Mass & Stiffness Proportional"): (None, None, 6, ""),
    ("Properties", "Group Damping : Strain Energy Proportional"): (None, None, 6, ""),
    ("Properties", "Property Tables"): ("part", "C::OpenTable(TableKind::Section)", 3, "per-element section table only"),
    # Boundary
    ("Boundary", "Define Supports"): ("done", "C::AddSupport", 0, "6-DOF fixed / pinned / custom at the selected node; no boundary group"),
    ("Boundary", "Beam End Release"): ("part", "C::SwitchModule(M::Model)", 4, "rotational releases (pins) only, no partial fixity"),
    ("Boundary", "Plate End Release"): (None, None, 9, ""),
    ("Boundary", "Seismic Device"): (None, None, 6, ""),
    ("Boundary", "Panel Zone Effects"): (None, None, 9, ""),
    ("Boundary", "Boundary Tables"): ("part", "C::OpenTable(TableKind::Support)", 4, "supports table only"),
    # Load / Static
    ("Load", "Static Load Cases"): ("part", "C::SwitchModule(M::Load)", 5, "add / rename / delete cases in the Properties panel (Load); no load-case type"),
    ("Load", "Self Weight"): ("part", "C::SwitchModule(M::Load)", 5, "per-case toggle, global -Y; no factor / direction"),
    ("Load", "Nodal Loads"): ("done", "C::AddNodeLoad", 0, "at the selected node, active load case"),
    ("Load", "Element Beam Loads"): ("part", "C::AddMemberLoad", 5, "uniform + concentrated in local axes; no trapezoidal / projected"),
    ("Load", "Static Load Tables"): ("part", "C::OpenTable(TableKind::NodalLoad)", 5, "nodal / beam load tables only"),
    # Analysis
    ("Analysis", "Analysis Options"): ("part", "C::SolverBackend(SolverBackend::Auto)", 5, "linear solver backend selection only"),
    ("Analysis", "Perform Analysis"): ("done", "C::RunAnalysis", 0, "linear static, all cases + combinations"),
    ("Analysis", "P-Delta Analysis Control"): (None, None, 6, ""),
    ("Analysis", "Buckling Analysis Control"): (None, None, 6, ""),
    ("Analysis", "Eigenvalue Analysis Control"): (None, None, 6, ""),
    ("Analysis", "Heat of Hydration Analysis Control"): (None, None, 9, ""),
    ("Analysis", "Moving Load Analysis Control"): (None, None, 8, ""),
    ("Analysis", "Nonlinear Analysis Control"): (None, None, 9, ""),
    ("Analysis", "Construction Stage Analysis Control"): (None, None, 7, ""),
    ("Analysis", "Boundary Change Assignment to Load Cases/Analyses"): (None, None, 7, ""),
    ("Analysis", "Import Analysis Result"): (None, None, 9, ""),
    # Results
    ("Results", "Load Combination"): ("part", "C::SwitchModule(M::Load)", 5, "Add-type combinations in the Properties panel (Load); no envelope / generator"),
    ("Results", "Reactions"): ("part", "C::ResultMode(ResultViewMode::Reaction)", 5, "reaction indicators; no search / soil pressure"),
    ("Results", "Deformations"): ("part", "C::ResultMode(ResultViewMode::Deformed)", 5, "deformed shape; contour via Displacement Contour"),
    ("Results", "Forces"): ("part", "C::ToggleDiagrams", 5, "beam M / V / N diagrams; no truss / plate"),
    ("Results", "Vibration Mode Shapes"): (None, None, 6, ""),
    ("Results", "Buckling Mode Shapes"): (None, None, 6, ""),
    ("Results", "Result Tables"): ("part", "C::SwitchModule(M::Results)", 5, "displacement / member end-force tables in the Results work area"),
    # Apps
    ("Apps", "Sectional Property Calculator"): ("part", "C::SwitchModule(M::Section)", 3, "section builder with FEM warping / torsion (section-properties crate)"),
    ("Apps", "General Section Designer"): ("part", "C::SwitchModule(M::Section)", 3, "basic parametric shapes only"),
}

# Extra commands of this app (not in Civil NX), appended to a panel.
EXTRAS = {
    ("File", None): [
        ("done", "Sample: Portal Frame", "C::LoadPreset(PresetModel::Portal)"),
        ("done", "Sample: Inclined Frame", "C::LoadPreset(PresetModel::Inclined)"),
        ("done", "Sample: Grid 1x1", "C::LoadPreset(PresetModel::Grid1x1)"),
        ("done", "Sample: Grid 3x3", "C::LoadPreset(PresetModel::Grid3x3)"),
        ("done", "Sample: Grid 10x10", "C::LoadPreset(PresetModel::Grid10x10)"),
        ("done", "Exit", "C::Exit"),
    ],
    ("View", "View"): [
        ("done", "Fit", "C::Fit"),
        ("done", "Front", "C::StandardView(StandardView::Front)"),
        ("done", "Top", "C::StandardView(StandardView::Top)"),
        ("done", "Right", "C::StandardView(StandardView::Right)"),
    ],
    ("View", "Display"): [
        ("done", "Global Axes", "C::ToggleGlobalAxes"),
        ("done", "Local Axes", "C::ToggleLocalAxes"),
        ("done", "Section Cut", "C::ToggleSectionCut"),
        ("done", "Section Cap", "C::ToggleCap"),
        ("done", "GPU Renderer", "C::RendererGpu"),
        ("done", "Software Renderer", "C::RendererSoftware"),
        ("done", "MSAA", "C::ToggleMsaa"),
        ("done", "Light / Dark", "C::ToggleTheme"),
    ],
    ("View", "Window"): [
        ("done", "Tree Menu", "C::ToggleLeftPanel"),
        ("done", "Properties", "C::ToggleRightPanel"),
        ("done", "Message / Table", "C::ToggleBottomDock"),
        ("done", "Classic Menu", "C::ToggleClassicChrome"),
    ],
    ("Node / Element", "Node Detail"): [],
    ("Load", "Static Load Tables"): [
        ("done", "Beam Load Table", "C::OpenTable(TableKind::BeamLoad)"),
        ("done", "Load Case Table", "C::OpenTable(TableKind::LoadCase)"),
    ],
    ("Analysis", "Perform"): [
        ("done", "Solver: Dense", "C::SolverBackend(SolverBackend::Dense)"),
        ("done", "Solver: Skyline LDLT", "C::SolverBackend(SolverBackend::SkylineLdlt)"),
        ("done", "Solver: Sparse LU", "C::SolverBackend(SolverBackend::SparseLu)"),
        ("done", "Solver: CG", "C::SolverBackend(SolverBackend::Cg)"),
        ("done", "Solver: ICCG", "C::SolverBackend(SolverBackend::Iccg)"),
    ],
    ("Results", "Result Display"): [
        ("done", "Displacement Contour", "C::ResultMode(ResultViewMode::Displacement)"),
        ("done", "Member End Forces", "C::ResultMode(ResultViewMode::MemberEndForces)"),
        ("done", "Model Only", "C::ResultMode(ResultViewMode::Model)"),
    ],
    ("Results", "Combination"): [
        ("done", "Combination Table", "C::OpenTable(TableKind::Combination)"),
    ],
    ("Apps", None): [
        ("done", "Command Palette", "C::TogglePalette"),
    ],
}

used = set()


def rs(s):
    return json.dumps(s, ensure_ascii=False)


def item(tab, cmd, mode=None):
    name = cmd["name"]
    key = (tab, name)
    sub = [s for s in cmd.get("sub", []) if s != name]
    default_phase = MODE_PHASE.get(mode, PHASE[tab])
    if key in MAP:
        used.add(key)
        kind, expr, phase, note = MAP[key]
    else:
        kind, expr, phase, note = None, None, default_phase, ""
    if not note and cmd.get("note") and "not retrieved" not in cmd.get("note", ""):
        pass  # research notes are descriptions, not status; keep them out of the UI
    if kind == "done":
        s = f"done({rs(name)}, {expr})"
        if note:
            s += f".note({rs(note)})"
    elif kind == "part":
        s = f"part({rs(name)}, {expr}, {phase}, {rs(note)})"
    elif kind == "builtin":
        s = f"builtin({rs(name)}, {phase}, {rs(note)})"
    else:
        s = f"todo({rs(name)}, {phase or default_phase})"
        if note:
            s += f".note({rs(note)})"
    if sub:
        s += ".sub(&[" + ", ".join(rs(x) for x in sub) + "])"
    return s


def extra(kind, label, expr):
    assert kind == "done"
    return f"done({rs(label)}, {expr}).note(\"extra (not a Civil NX command)\")"


def panel_rs(tab, p, mode=None, indent="        "):
    items = [item(tab, c, mode) for c in p["commands"]]
    items += [extra(*e) for e in EXTRAS.get((tab, p["name"]), [])]
    if not items:
        return None
    body = "".join(f"{indent}    {i},\n" for i in items)
    return f"{indent}panel(\n{indent}    {rs(p['name'])},\n{indent}    &[\n" + "".join(
        f"{indent}        {i},\n" for i in items) + f"{indent}    ],\n{indent}),\n"


def main():
    d = json.load(open(SRC))
    out = []
    out.append("// @generated once by docs/civil-nx/gen_registry.py from the Civil NX research\n"
               "// snapshot (docs/civil-nx/civil_nx_ribbon.json); hand-edited since.\n"
               "// Wire a placeholder by turning its `todo(..)` into `done(..)` / `part(..)`.\n\n")
    out.append("use super::*;\n\n")
    # File menu: split into panels for readability.
    fm = d["file_menu"]["items"]
    file_items = [item("File", c) for c in fm]
    out.append("/// The application (File) menu.\npub const FILE_MENU: NxTab = tab(\n    \"File\",\n    None,\n    &[mode(\n        \"\",\n        &[\n")
    out.append("            panel(\n                \"Project\",\n                &[\n")
    for i in file_items:
        out.append(f"                    {i},\n")
    out.append("                ],\n            ),\n")
    out.append("            panel(\n                \"Sample models\",\n                &[\n")
    for e in EXTRAS[("File", None)]:
        out.append(f"                    {extra(*e)},\n")
    out.append("                ],\n            ),\n        ],\n    )],\n);\n\n")

    out.append("/// The main ribbon tabs, in Civil NX order.\npub const TABS: &[NxTab] = &[\n")
    for t in d["tabs"]:
        name = t["name"]
        module = MODULE[name] and f"Some({MODULE[name]})" or "None"
        out.append(f"    tab(\n        {rs(name)},\n        {module},\n        &[\n")
        if "modes" in t:
            for m in t["modes"]:
                out.append(f"            mode(\n                {rs(m['name'])},\n                &[\n")
                for p in m["panels"]:
                    s = panel_rs(name, p, m["name"], indent="                    ")
                    if s:
                        out.append(s)
                out.append("                ],\n            ),\n")
        else:
            panels = list(t["panels"])
            if name == "Apps":
                panels[0] = dict(panels[0], name="Apps")
            out.append("            mode(\n                \"\",\n                &[\n")
            for p in panels:
                s = panel_rs(name, p, indent="                    ")
                if s:
                    out.append(s)
            if name == "Apps":
                items = [extra(*e) for e in EXTRAS[("Apps", None)]]
                out.append("                    panel(\n                        \"This App\",\n                        &[\n")
                for i in items:
                    out.append(f"                            {i},\n")
                out.append("                        ],\n                    ),\n")
            out.append("                ],\n            ),\n")
        out.append("        ],\n    ),\n")
    out.append("];\n")
    missing = set(MAP) - used
    if missing:
        sys.exit(f"MAP entries not matched: {sorted(missing)}")
    open(OUT, "w").write("".join(out))
    print("wrote", OUT)


main()
