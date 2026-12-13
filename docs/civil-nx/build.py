import json
S = "https://support.midasuser.com/hc/en-us/sections/"
CAT = "https://support.midasuser.com/hc/en-us/categories/29005878321433-Online-Help-CIVIL-NX"
FW = "https://support.midasuser.com/hc/en-us/articles/13437262359193-Frameworks-Configuration"
T_ML = "https://support.midasuser.com:443/hc/en-us/articles/46903969677977--CIVIL-NX-Moving-Load-Anlaysis-as-per-EN1991-2"
T_CS = "https://support.midasuser.com:443/hc/en-us/articles/45821010549401--CIVIL-NX-Final-and-Forward-Construction-Stage-Analysis-for-a-PC-Cable-Stayed-Bridge-Part-I"
T_IG = "https://support.midasuser.com:443/hc/en-us/articles/45820908965913--CIVIL-NX-Construction-Stage-Analysis-of-an-I-Girder-Bridge-Using-Composite-Section"
T_AR = "https://support.midasuser.com:443/hc/en-us/articles/47452536731417--CIVIL-NX-Single-Span-Arch-Bridge-Modeling-and-Structural-Analysis-AASHTO"
FAQ_TEMP = "https://support.midasuser.com/hc/en-us/articles/26962289385369--CIVIL-NX-How-to-input-temperature-gradient-load-for-a-general-or-PSC-section"
FAQ_SM = "https://support.midasuser.com/hc/en-us/articles/26903507354521--CIVIL-NX-How-to-reduce-the-section-capacity-to-model-a-cracked-section-approximately"
TREE = "https://support.midasuser.com:443/hc/en-us/articles/30023333119129-Tree-Menu"
GEN_EXPORT = "https://manual.midasuser.com/EN_common/gen/820/Start/01_File/Export.htm"
CLASSIC_FW = "https://manual.midasuser.com/en_common/civil/910/Start/GUI_Information/Frame_Work.htm"
BLOG_TREE = "https://www.youngcivilengineering.com/2021/12/tree-menu-in-midas-civil.html?showComment=1676646001250"

def c(name, sub=None, note=None, **kw):
    d = {"name": name}
    if note: d["note"] = note
    if sub is not None: d["sub"] = sub
    d.update(kw)
    return d
def p(name, url, commands, **kw):
    d = {"name": name, "sources": [url] if isinstance(url, str) else url, "commands": commands}
    d.update(kw); return d
UNFETCHED = "dropdown exists in help tree but its item list was not retrieved (rate limit)"

tabs = []
# ---------- Project ----------
tabs.append({"name": "Project", "sources": [S+"25505041018649-Project", T_CS, T_AR], "confidence": "high", "panels": [
  p("Management", S+"25505166150681-Management", [c("Project Information"), c("Preferences"), c("Project Status")]),
  p("Settings", [S+"25505168129177-Settings", T_CS], [c("Unit System"), c("Structure Type", note="moved here from the classic Structure tab")], alias="tutorials call it the [Setting] group"),
  p("Group", S+"25505172228505-Group", [c("Structure Group"), c("Boundary Group"), c("Define Load Group"), c("Tendon Group"), c("Change Boundary Group"), c("Change Load Group")]),
  p("Bill", S+"25505173807513-Bill", [c("Bill of Material")]),
]})
# ---------- View ----------
tabs.append({"name": "View", "sources": [S+"22210211862809-View"], "confidence": "high", "panels": [
  p("View", S+"25505821345433-View", [c(x) for x in ["Initial View","Previous View","Redraw","View Point","Pan","Zoom","Rotate","Named View","Named Plane","Capture","Capture Option","View Options for C.S."]]),
  p("Display", S+"22217256889753-Display", [c(x) for x in ["Display","Display Option","Hidden","Shrink","Perspective","Transparency","Rendering Option"]]),
  p("Activations", S+"22217240127641-Activations", [c("Active", note="classic Civil Active dropdown (Active/Inactive/Active All/Invert...) not verified for NX")]),
  p("Select", S+"22217238459161-Select", [c("Select"), c("Unselect")]),
  p("Grid / Snap", S+"22217202750105-Grid-Snap", [c("Grids"), c("Define Grid"), c("Snap")]),
  p("Window", S+"22217287929241-Window", [c(x) for x in ["New Window","Close","Close All","Next","Previous","Cascade","Tile Horizontally","Tile Vertically"]]),
  p("Coordinate System", S+"25506314488857-Coordinate-System", [c("GCS / UCS"), c("Define UCS")]),
  p("Screen", S+"27153925258521-Screen", [c("Full Screen")]),
]})
# ---------- Structure ----------
tabs.append({"name": "Structure", "sources": [CAT, T_AR], "confidence": "high", "panels": [
  p("Base Model", [S+"22221057699865-Base-Model", T_AR], [c("Base Structures", sub=["Beam","Column","Arch","Frame","Truss","Plate","Shell"], note="tutorial path: [Base Model] Group > Base Structures > Arch")]),
  p("RC Structure", S+"25518131253401-RC-Structure", [c("R.C. Slab Bridge Wizard", note="dialog tabs: Longitudinal / Transverse / Loads"), c("R.C. Frame/Box Wizard", note="dialog tabs: Longitudinal / Transverse / Loads")]),
  p("PSC Bridge", S+"25509671780889-PSC-Bridge", [c("PSC Box Bridge", note=UNFETCHED), c("PSC Bridge Option", note=UNFETCHED), c("Prestressed Composite Bridge Wizard", note="dialog tabs: Layout / Section / Tendon / Load / Construction Stage")]),
  p("Steel Bridge", S+"25518625464729-Steel-Bridge", [c("Composite Option", note=UNFETCHED), c("Steel Composite Girder Bridge Wizard", note="dialog tabs: Layout / Section / Load / Construction Stage")]),
  p("Cable Bridge", S+"22221496881561-Cable-Bridge", [c("Suspension Bridge"), c("Suspension Bridge Form-Finding"), c("Cable Stayed Bridge")]),
  p("RSI", S+"25519134800025-RSI", [c("Rail Track Analysis Model", note="dialog tabs: Layout / Section / Boundary / Load / Wizard Option"), c("Rail Track Analysis Report")], note="Rail-Structure Interaction"),
]})
# ---------- Node/Element ----------
tabs.append({"name": "Node / Element", "sources": [CAT, T_AR], "confidence": "high", "panels": [
  p("General", S+"25532724556185-General", [c(x) for x in ["Create Nodes","Create Element","Translate Nodes","Translate Elements","Divide Nodes","Divide Element","Merge Nodes","Merge Elements","Delete Nodes","Delete Elements","Rotate Nodes","Rotate Elements","Mirror Nodes","Mirror Elements"]], note="NX help lists node/element variants separately; ribbon may pair them as split buttons (not verified)"),
  p("Numbers", S+"25532798068761-Numbers", [c(x) for x in ["Node Numbering","Element Numbering","Renumbering Node","Renumbering Element","Compact Node Numbers","Compact Element Numbers"]]),
  p("Node Detail", S+"25532819773593-Node-Detail", [c("Edit Nodes", sub=["Project Nodes","Scale Nodes"]), c("Node Table", sub=["Node Table","Node Local Axis Table"]), c("Node Local Axis")]),
  p("Element Detail", [S+"25532821750681-Element-Detail", T_AR], [c("Edit Elements", sub=["Extrude Elements","Intersect Elements"], note="tutorial: [Element Detail] Group > Edit Elements > Extrude"), c("Advanced Create", sub=["Create Line Elements on Curve","Create Eccentric Elements"]), c("Display Free Edge / Face", sub=["Display Free Edge","Display Free Face"]), c("Element Table", sub=["Elements Table","Element Detail Table","Element Weight Table"]), c("Check Element Local Axis"), c("Change Element Parameters", note="tutorial label: Change Parameters"), c("Check and Remove Duplicate Elements")]),
  p("Mesh", S+"22925899219993-Mesh", [c("Auto-Mesh Planar Area"), c("Map-Mesh 4-Node Area"), c("Define Domain"), c("Define Sub-Domain")]),
  p("Query", S+"25532847172505-Query", [c("Query Nodes"), c("Query Elements")], note="classic Civil had a separate Query tab; in NX help Query lives here"),
]})
# ---------- Properties ----------
tabs.append({"name": "Properties", "sources": [CAT, T_IG, T_AR, FAQ_SM], "confidence": "high", "panels": [
  p("Material Properties", [S+"22309344198553-Material-Properties", T_IG], [c("Time Dependent Material", sub=["User Define","Creep/Shrinkage","Comp. Strength"]), c("Material Properties"), c("Change Property"), c("Material Link"), c("Plastic Material")]),
  p("Section Properties", [S+"22309348947993-Section-Properties", T_AR], [c("Section Data", sub=["Section Properties - Common","Section Properties - DB/User","Section Properties - Value","Section Properties - SRC","Section Properties - Combined","Section Properties - PSC","Section Properties - Tapered","Section Properties - Composite","Section Properties - Steel Girder"], note="help article split by Section dialog tabs; ribbon button label is 'Section Properties' per tutorials"), c("Section Manager", sub=["Element Stiffness Scale Factor","Section Manager - Stiffness","Section Manager - Reinforcements","Section Manager - Stress Points","Plate Stiffness Scale Factor","Virtual Section Definition"]), c("Thickness"), c("Tapered Section Group"), c("Effective Width Scale Factor")]),
  p("Inelastic Properties", S+"22309367391385-Inelastic-Properties", [c("Inel. Control Data", sub=["Select Inelastic Hinge Result Output","Inelastic Properties Control Data"]), c("Inelastic Hinge", sub=["Inelastic Hinge Properties","Assign Inelastic Hinge Properties"]), c("Inelastic Material", sub=["Fiber Division of Section","Inelastic Material Properties"]), c("Moment Curvature Curve")]),
  p("Damping", S+"22309388722969-Damping", [c("Group Damping : Element Mass & Stiffness Proportional"), c("Group Damping : Strain Energy Proportional")]),
  p("Property Tables", S+"22309381077529-Property-Tables", [c("Property Tables", sub=["Material Table","Section Table","Thickness Table","Change Element Dependent Material Property Table","Inelastic Hinge Property Table","Plate Stiffness Scale Factor Table","Effective Width Scale Factor Table"], note="by analogy with Boundary '[Tables] Group > Boundary Tables > ...' this is probably a dropdown in a 'Tables' group", inferred_grouping=True)]),
]})
# ---------- Boundary ----------
tabs.append({"name": "Boundary", "sources": [S+"22210345773337-Boundary", T_CS], "confidence": "high", "panels": [
  p("Supports", [S+"22210345773337-Boundary", T_CS, T_IG], [c("Define Supports")], note="tutorial group name [Supports]; help lists Define Supports at Boundary top level"),
  p("Springs", S+"22312250406937-Springs", [c("General Spring", sub=["General Spring Supports","Define General Spring Type"]), c("Point Spring Supports"), c("Surface Spring Supports")], note="may be merged into the Supports group on the ribbon (not verified)"),
  p("Links", [S+"22312296481817-Links", T_CS], [c("General Link", sub=["General Link Properties","General Link","Change General Link Property"]), c("Elastic Link"), c("Rigid Link")]),
  p("Release / Offset", [S+"22312284695833-Release-Offset", T_CS], [c("Beam End Release"), c("Beam End Offsets"), c("Plate End Release")]),
  p("Advanced", S+"22312278533785-Advanced", [c("Seismic Device", sub=["Seismic Device Properties"]), c("Soil Spring"), c("Linear Constraints"), c("Define Constraint Label Direction"), c("Panel Zone Effects")]),
  p("Tables", [S+"22316975266073-Boundary-Tables", T_CS], [c("Boundary Tables", sub=["Supports Table","Point Spring Supports Table","General Spring Supports Table","Surface Spring Table","Change General Link Property Table","Elastic Link Table","General Link Table","Beam End Release Table","Beam End Offsets Table","Plate End Release Table","Rigid Link Table"], note="tutorial: [Tables] Group > Boundary Tables > Rigid Link")]),
]})
# ---------- Load (mode-switching) ----------
def lm(name, url, panels, **kw):
    d = {"name": name, "sources": [url], "panels": panels}; d.update(kw); return d
load_modes = [
  lm("Static Loads", S+"22318312869401-Static-Loads", [
    p("Create Load Cases", S+"22318680227097-Create-Load-Cases", [c("Static Load Cases"), c("Create Load Cases Using Load Combinations")]),
    p("Static Loads", S+"25594764925721-Static-Loads", [c(x) for x in ["Self Weight","Nodal Loads","Element Beam Loads","Line Beam Loads","Typical Beam Loads","Specified Displacements of Supports"]]),
    p("Masses", S+"22318653142681-Masses", [c("Nodal Masses"), c("Loads to Masses"), c("Nodal Body Force")]),
    p("Pressure Load", S+"22318715973017-Pressure-Load", [c(x) for x in ["Define Pressure Load Type","Assign Pressure Loads","Hydrostatic Pressure","Define Plane Load Type","Assign Plane Loads","Define Floor Load Type","Assign Floor Loads","Finishing Material Loads"]]),
    p("Static Load Tables", S+"22346606337049-Static-Load-Tables", [c("Static Load Tables", sub=["Nodal Body Force Table","Nodal Masses Table","Nodal Loads Table","Specified Displacements Table","Beam Loads Table","Floor Load Type Table","Floor Loads Table","Finishing Material Loads Table","Pressure Loads Table","Plane Loads Table","Mass Summary Table","Load Summary Table"])]),
  ]),
  lm("Temperature", S+"22318274534809-Temperature", [
    p("Temperature Loads", S+"22321338173977-Temperature-Load-Tables", [c(x) for x in ["Element Temperatures","Temperature Gradient","Beam Section Temperatures","Plate Thickness Temperatures","System Temperature","Nodal Temperatures"]], note="help section titles for loads vs tables look swapped; the section titled 'Temperature Load Tables' holds the load commands"),
    p("Temperature Load Tables", S+"22346594585497-Temperature-Loads", [c("Temperature Load Tables", sub=["Nodal Temperatures Table","Element Temperatures Table","Temperature Gradient Table","Beam Section Temperatures Table"])]),
  ], note="FAQ path 'Load > Temp./Prestress > Beam Section Temp.' suggests the Load Type selector label may be 'Temp./Prestress' combining Temperature and Prestress", note_sources=[FAQ_TEMP]),
  lm("Prestress", S+"25596069568281-Prestress", [
    p("Prestress Loads", S+"22321389913753-Prestress-Loads", [c(x) for x in ["Tendon Property","Tendon Profile","Change Tendon Profile","Tendon Location for Composite Section","Tendon Prestress Loads","Prestress Beam Loads","Pretension Loads","External Type Loadcase for Pretension","Approximate Estimate of Time Dependent Tendon Losses"]]),
    p("Prestress Load Tables", S+"22346596077721-Prestress-Load-Tables", [c("Prestress Load Tables", sub=["Prestress Loads Table","Pretension Loads Table","Tendon Prestress Loads Table"])]),
  ]),
  lm("Moving Load", S+"22318552457113-Moving-Load", [
    p("Moving Load Code", S+"22318552457113-Moving-Load", [c("Moving Load Code")], note="tutorial: '[Load] Tab > Moving Load' then pick code (e.g. EUROCODE)", inferred_grouping=True),
    p("Moving Load Analysis Data", [S+"22324559556889-Moving-Load-Analysis-Data", T_ML], [c(x) for x in ["Traffic Line Lanes","Moving Load Optimization (Line Lanes)","Traffic Surface Lanes","Moving Load Optimization (Surface Lanes)","Vehicles","Moving Load Cases"]], note="verified group name: [Load Type] Group > Moving Load > [Moving Load Analysis Data] Group > Traffic Line Lanes"),
    p("Advanced", S+"25598691538713-Advanced", [c(x) for x in ["Lane Supports All Forces/Moments","Lane Supports (Negative Moments at Interior Piers)","Lane Supports (Reactions at Interior Piers)","Plate Elements for Influence Surface","Concurrent Reaction Group","Concurrent Joint Force Group","Vehicle Classes","Railway Dynamic Factor","Railway Dynamic Factor by Element","Railway Dynamic Factor by Element Table"]]),
  ]),
  lm("Dynamic Loads", S+"22318553469081-Dynamic-Loads", [
    p("Response Spectrum Data", S+"22344320875801-Response-Spectrum-Data", [c("Response Spectrum Functions"), c("Response Spectrum Load Cases")]),
    p("Time History Analysis Data", S+"22344323159961-Time-History-Analysis-Data", [c(x) for x in ["Time History Load Cases","Time History Functions","Ground Acceleration","Dynamic Nodal Loads","Time Varying Static Loads","Multiple Support Excitation","Define Result Functions","Define Concurrent Result Groups","Train Load Generator"]]),
    p("Time History Analysis Load Table", S+"22346611925401-Time-History-Analysis-Load-Table", [c("Dynamic Nodal Loads Table")]),
  ]),
  lm("Construction Stage", S+"22318588303001-Construction-Stage", [
    p("Construction Stage Data", S+"22345219911321-Construction-Stage-Data", [c(x) for x in ["Define Construction Stage","Composite Section for Construction Stage","Time Loads for Construction Stage","Set-Back Loads for Nonlinear Construction Stage","Creep Coefficient for Construction Stage","Group Activation of Construction Stage"]]),
    p("C.S Load Tables", S+"22346632797721-C-S-Load-Tables", [c("C.S Load Tables", sub=["Time Loads for Construction Stage Table","Creep Coefficient for Construction Stage Table"])]),
  ]),
  lm("Heat of Hydration", S+"22318601937945-Heat-of-Hydration", [
    p("Heat of Hydration Analysis Data", S+"22345902669977-Heat-of-Hydration-Analysis-Data", [c(x) for x in ["Ambient Temperature Functions","Convection Coefficient Functions","Element Convection Boundary","Prescribed Temperature","Heat Source Functions","Assign Heat Source","Pipe Cooling","Define Construction Stage for Hydration"]]),
    p("Heat of Hydration Load Tables", S+"22346659114777-Heat-of-Hydration-Load-Tables", [c("Heat of Hydration Load Tables", sub=["Element Convection Boundary Table","Prescribed Temperature Table","Assign Heat Source Table"])]),
  ]),
  lm("Settlement", S+"22318607649305-Settlement", [
    p("Settlement Analysis Data", S+"22346278743193-Settlement-Analysis-Data", [c("Settlement Group"), c("Settlement Load Cases")]),
  ]),
  lm("Misc.", S+"25596209350809-Misc", [
    p("Etc.", S+"22346276428697-Etc", [c("Pre-Composite Section"), c("Load Sequence for Nonlinear"), c("Wave Loads")]),
    p("Initial Forces", S+"22319835827481-Initial-Forces", [c(x) for x in ["Initial Forces for Geometric Stiffness","Equilibrium Element Nodal Forces","Initial Forces Control Data","Initial Element Forces","Initial Element Forces (CS)"]]),
    p("Misc. Load Tables", S+"25740193097881-Misc-Load-Tables", [c("Misc. Load Tables", sub=["Initial Forces Geometric Stiffness Table"])]),
  ]),
]
tabs.append({"name": "Load", "sources": [S+"22210322589593-Load", T_ML, FAQ_TEMP], "confidence": "high",
  "layout": "mode-switching: a 'Load Type' group on the left selects a load category; the remaining groups of the tab are replaced by that category's groups (verified from tutorial path '[Load] Tab > [Load Type] Group > Moving Load > [Moving Load Analysis Data] Group > Traffic Line Lanes'). Selector widget style (dropdown vs. buttons) not verified.",
  "panels": [p("Load Type", T_ML, [c("Load Type", sub=[m["name"] for m in load_modes], note="mode selector; item labels from help sections, exact ribbon labels may differ (e.g. 'Temp./Prestress')")])],
  "modes": load_modes})
# ---------- Analysis ----------
tabs.append({"name": "Analysis", "sources": [CAT, T_ML], "confidence": "high", "panels": [
  p("Analysis Control", [S+"22349583850649-Analysis-Control", T_ML], [c("Main Control Data", note="help lists it at Analysis top level; group placement inferred", inferred_grouping=True)] + [c(x) for x in ["P-Delta Analysis Control","Buckling Analysis Control","Eigenvalue Analysis Control","Heat of Hydration Analysis Control","Moving Load Analysis Control","Nonlinear Analysis Control","Construction Stage Analysis Control","Boundary Change Assignment to Load Cases/Analyses"]], note="tutorial: [Analysis] Tab > [Analysis Control] Group > Moving Load (ribbon labels are short, e.g. 'Moving Load')"),
  p("Perform", [S+"22349532979097-Perform", T_ML], [c("Analysis Options", sub=["Analysis Options","Perform Batch Analysis","Restart Construction Stage Analysis"]), c("Perform Analysis"), c("Import Analysis Result")]),
]})
# ---------- Results (mode-switching) ----------
res_modes = [
  lm("Analysis Result", S+"22351961251481-Analysis-Result", [
    p("Combination", T_AR, [c("Load Combination")], note="tutorial: [Results] Tab > [Load Type] Group > Analysis Results > [Combination] Group > Load Combination"),
    p("Result Display", [S+"22351961251481-Analysis-Result", T_ML], [
      c("Reactions", sub=["Reaction Forces/Moments","Search Reaction Forces/Moments","Soil Pressure"], sources=[S+"22352097258265-Reactions"]),
      c("Deformations", sub=["Deformed Shape","Displacement Contour","Search Displacements"], sources=[S+"22352126190745-Deformations"]),
      c("Forces", sub=["Truss Forces","Beam Forces/Moments","Beam Diagrams","Plate Forces/Moments","Plate Cutting Line Diagram","Resultant Force Diagram"], sources=[S+"22352121275417-Forces"], note="tutorial: [Result Display] Group > Forces > Beam Diagrams"),
      c("Stresses", sub=["Truss Stresses","Beam Stresses","Beam Stress Diagrams","Beam Stresses (Equivalent)","Beam Stresses (PSC)","Plane-Stress/Plate Stresses","Plane-Strain Stresses","Axisymmetric Stresses","Solid Stresses"], sources=[S+"22352134858521-Stresses"]),
      c("Diagram", sub=["Define Diagrams","Plot Diagrams"], sources=[S+"22352129699737-Diagram"], inferred_grouping=True),
    ], note="Forces placement verified; Reactions/Deformations/Stresses assumed in the same group by analogy"),
    p("Detail Result", S+"22352041754009-Detail-Result", [c(x) for x in ["Local Direction Force Sum","Reduction Moment at the Inner Pier","Beam Detail Analysis","Element Detail Results"]], inferred_grouping=True),
    p("C.S/Nonlinear", S+"26098837421337-C-S-Nonlinear", [c("Stage/Step History Graph")], inferred_grouping=True),
    p("Moving Load", [S+"25764410082585-Moving-Load-Result", T_AR], [
      c("Influ. Lines", sub=["Reactions","Displacements","Truss Forces","Beam Forces/Moments","Plate Forces/Moments","Beam Stresses","Solid Stresses"], sources=[S+"28209415263641-Influence-Lines"]),
      c("Influ. Surfaces", sub=["Reactions","Displacements","Truss Forces","Beam Forces/Moments","Plate Forces/Moments","Beam Stresses","Solid Stresses"], sources=[S+"28209432987033-Influence-Surfaces"]),
      c("Moving Tracer", sub=["Reactions","Displacements","Truss Forces","Beam Forces/Moments","Elastic Link Forces/Moments","General Link Forces/Moments","Plate Forces/Moments","Beam Stresses","Batch Conversion from MVLTRC to Static Load"], sources=[S+"28209489095577-Moving-Load-Tracer"]),
    ], note="tutorial: [Results] Tab > [Moving Load] Group > Influ. Lines > Reaction; '... > Moving Tracer'"),
    p("Mode Shape", S+"22351989855385-Mode-Shape", [c("Vibration Mode Shapes"), c("Buckling Mode Shapes")], inferred_grouping=True),
    p("Damping", S+"25764286507801-Damping", [c("Modal Damping Ratio based on Group Damping")], inferred_grouping=True),
    p("Response Spectrum", S+"25764295953049-Response-Spectrum", [c("Nodal Results of RS")], inferred_grouping=True),
    p("Analysis Result Tables", S+"25779156120857-Analysis-Result-Tables", [c("Result Tables", sub=["Reaction Result Table","Concurrent (Max/Min) Reaction Result Table","Concurrent (Max/Min) Joint Force Result Table","Displacements Result Table","Truss Force & Stress Result Table","Cable Force Result Table","Cable Configuration Result Table","Cable Efficiency Result Table","Beam Force & Stress Result Table","Beam Force Result Table","Beam Forces(Static Prestress)","Beam Stress (PSC)","Plate Force & Stress Result Table","Plane Stress Force & Stress Result Table","Plane Strain Force & Stress Result Table","Axisymmetric Force & Stress Result Table","Solid Force & Stress Result Table","Elastic Link Result Table","General Link Result Table","Vibration Mode Shape Result Table","Buckling Mode Shape Result Table","Effective Span Length Result Table","Tendon Coordinates Result Table","Tendon Elongation Result Table","Tendon Arrangement Result Table","Tendon Loss Result Table","Tendon Weight Result Table","Tendon Stress Limit Check Result Table","Composite Section For C.S. - Beam Force & Stress Result Table","Composite Section For C.S. - Self-Constraint Force & Stress Result Table"], note="button label inferred", inferred=True)]),
  ]),
  lm("Bridge Specialization", S+"22352007618585-Bridge-Specialization", [
    p("General Camber", S+"22360603158553-General-Camber", [c("General Camber Control"), c("General Camber Graph View"), c("General Camber Table")]),
    p("FCM Camber", S+"22360612077081-FCM-Camber", [c("FCM Camber Control"), c("FCM Camber Graph View"), c("FCM Camber Table")]),
    p("ILM Reaction", S+"22360633244057-ILM-Reaction", [c("Reaction by Position Data"), c("Reaction by Position Table (Local)"), c("Reaction by Position Table (Global)")]),
    p("Cable Control", S+"22352217591833-Cable-Control", [c("Unknown Load Factor", note="help article title shown in Japanese (未知荷重係数)"), c("Cable Force Tuning")]),
    p("Bridge Girder / Tendon", S+"22352007618585-Bridge-Specialization", [c("Bridge Girder Diagrams"), c("Tendon Time-dependent Loss Graph")], note="group name invented as placeholder; items listed at Bridge Specialization top level", inferred_grouping=True),
  ]),
  lm("Time History Analysis", S+"22352043935641-Time-History-Analysis", [
    p("Inelastic Hinge Result Tables", S+"22352329165593-Inelastic-Hinge-Result-Tables", [c("Inelastic Hinge Result Tables", sub=["Event Time Result Table","Beam Summary Result Table","Truss Summary Result Table","GL-Link Summary Result Table","Deformation Result Table","Ductility Factor (D/D1) Result Table","Ductility Factor (D/D2) Result Table","Force Result Table"])]),
    p("Time History Analysis Result Tables", S+"22352353994393-Time-History-Analysis-Result-Tables", [c("Time History Result Tables", sub=["Displ/Vel/Accel Result Table","Displ./Vel./Accel.(Concurrent) Result Table","Beam Force Result Table","Truss Force Result Table","General Link Result Table"])]),
    p("Time History Results", S+"25776146906265-Time-History-Results", [c("Displ./Velo./Accel."), c("Force (Beam/Truss/General Link)"), c("Force Diagram (Beam/Truss/General Link)"), c("Time History Text")]),
    p("Time History Graph", S+"25776200836889-Time-History-Graph", [c("Time History Graph")]),
    p("Fiber Section", S+"25776233797785-Fiber-Section", [c("Analysis Results of Fiber Section")]),
  ]),
  lm("Heat of Hydration", S+"22352137437977-Heat-of-Hydration", [
    p("Heat of Hydration Result Tables", S+"22352354976409-Heat-of-Hydration-Result-Tables", [c("HY Result Tables", sub=["Stress","Temperature","Displacement","Allowable Tensile Stress","Pipe Cooling Nodal Temperature"])]),
    p("HY Result Diagram", S+"25775433800857-HY-Result-Diagram", [c("HY Result Diagram", sub=["Stress","Temperature","Displacement","Allowable Tensile Stress","Crack Ratio"])]),
    p("Graph", S+"22352137437977-Heat-of-Hydration", [c("Heat of Hydration Analysis Result Graph")], inferred_grouping=True),
  ]),
]
tabs.append({"name": "Results", "sources": [CAT, T_ML, T_AR], "confidence": "medium",
  "layout": "mode-switching like Load: a 'Result Type' (tutorials also say 'Load Type') group selects Analysis Result / Bridge Specialization / Time History Analysis / Heat of Hydration. In Results, the help's 3rd-level sections (Reactions, Forces, Influ. Lines...) are dropdown buttons inside groups, not groups themselves (verified for Forces and Influ. Lines only).",
  "panels": [p("Result Type", T_ML, [c("Result Type", sub=[m["name"] for m in res_modes], note="tutorial: [Results] Tab > [Result Type] Group > Analysis Result")])],
  "modes": res_modes})
# ---------- Pushover ----------
tabs.append({"name": "Pushover", "sources": [CAT], "confidence": "high", "panels": [
  p("Control", S+"22365681709337-Control", [c("Pushover Global Control")]),
  p("Load Case", S+"22365682751641-Load-Case", [c("Pushover Load Case"), c("Pushover Increment Functions")]),
  p("Properties", S+"22365715648281-Properties", [c("Define Pushover Hinge Properties"), c("Assign Pushover Hinge Properties")]),
  p("Perform", S+"22365716739865-Perform", [c("Perform Pushover Analysis(All)"), c("Perform Pushover Analysis(Select)")]),
  p("Pushover Results", S+"22365702456729-Pushover-Results", [c("Pushover Curve"), c("Pushover Hinge Status Results"), c("Pushover Graph")]),
  p("Pushover Diagram", S+"26109441678873-Pushover-Diagram", [c("Reactions", note=UNFETCHED), c("Deformations", note=UNFETCHED), c("Forces", note=UNFETCHED), c("Stresses", note=UNFETCHED)]),
  p("Pushover Tables", S+"22365694800281-Pushover-Tables", [c("Pushover Hinge Result Tables", note=UNFETCHED), c("Pushover Hinge Properties Table"), c("Pushover Hinge Table")]),
  p("Text", S+"22365727060121-Text", [c("Pushover Text")]),
]})
# ---------- Design ----------
tabs.append({"name": "Design", "sources": [S+"24182410586777-Design"], "confidence": "medium",
  "layout": "help groups Design by design type (PSC/Steel/RC/SRC/Composite + Common Parameter). Whether the ribbon shows these as fixed groups or as a mode selector (like Load) is NOT verified.",
  "panels": [
  p("PSC Design", S+"40714019321497-PSC-Design", [c("Design Position", note=UNFETCHED), c("PSC Design Material"), c("PSC Result Diagram"), c("Perform Design")], note="replaces the classic separate PSC tab"),
  p("Common Parameter", S+"24182519451161-Common-Parameter", [c("General Design Table", note=UNFETCHED)] + [c(x) for x in ["Definition of Frame","Load Contribution for Non Linear Load Case","Short/Long Term Load Case","Unbraced Length (L,Lb)","Effective Length Factor (K)","Limiting Slenderness Ratio","Equivalent Moment correction Factor (Cm)","Moment Magnifier(B1|Delta_b,B2|Delta_s)","Modify Member Type"]]),
  p("Steel Design", S+"24182569953817-Steel-Design", [c("Steel Design Table", note=UNFETCHED)] + [c(x) for x in ["Design Code","Strength Reduction/Design Resistance/Partial Safety Factors","Modify Steel Material","Serviceability Parameters","Bending Coefficient /Equivalent Moment Factor","Shear Coefficient (Cv)","Specify Allowable Stress","Residual Stress Type","Transverse Stiffener of Section","Steel Code Check","Steel Design Result","Steel/SRC Optimal Design"]]),
  p("RC Design", S+"24182588371609-RC-Design", [c("Concrete Code Design", note=UNFETCHED), c("Concrete Code Check", note=UNFETCHED), c("Meshed Design", note=UNFETCHED)] + [c(x) for x in ["Response Modification Factor (R)","Design Code","Strength Reduction Factor/ Resistance / Partial Safety Factors","Modify Concrete Materials","Limiting Maximum Rebar Ratio","Scale Up Factor for Column","Special Provision 2.35.2(e)","Beam Section Data for Design","Column Section Data for Design","Beam Section Data for Checking","Column Section Data for Checking","Column General Section Data for Checking","Plate Beam Data for Design","Rebar Input for Plate Beam","Plate Beam Data for Checking","Plate Column Data for Design","Rebar Input for Plate Column","Plate Column Data for Checking"]]),
  p("SRC Design", S+"24182557843353-SRC-Design", [c("SRC Design Tables", note=UNFETCHED)] + [c(x) for x in ["Design Code","Modify SRC Material","Modify SRC Section Data","SRC Code Check","SRC Optimal Design","SRC Design Result"]]),
  p("Composite Design", S+"24182776162713-Composite-Design", [c(x) for x in ["Design Parameters","Design Material","Load Combination Type","Longitudinal Reinforcement","Define Flange & Web","Longitudinal Stiffener","Unbraced Length","Design Position","Position for Design Output","Shear Connector","Transverse Stiffener","Transverse Stiffener of End Support","Types of Load Application","Lateral Torsional Buckling Data","Damage Equivalence Factor","Fatigue Parameter","Curved Bridge Info.","Deck Overhang Loads","Print Result/Excel Report","Design Result Tables"]]),
  p("Batch / Section", CAT, [c("Perform Batch Design"), c("Section for Design")], note="listed as top-level Design articles; group name is a placeholder", inferred_grouping=True),
]})
# ---------- Rating ----------
tabs.append({"name": "Rating", "sources": [CAT], "confidence": "medium", "panels": [
  p("Common Parameters", S+"22365895717401-Common-Parameters", [c("General Design Tables", note=UNFETCHED), c("Definition of Frame"), c("Member Assignment"), c("Unbraced Length(L,Lb)"), c("Effective Length Factor (K)"), c("Limiting Slenderness Ratio")]),
  p("Steel Bridge", S+"24476322499225-Steel-Bridge", [c("AASHTO", note=UNFETCHED), c("CS454/20", note=UNFETCHED)], note="per-code rating menus (AASHTO LRFR / UK CS454/20)"),
  p("PSC Bridge", S+"24476406717337-PSC-Bridge", [c("AASHTO", note=UNFETCHED), c("CS454/20", note=UNFETCHED)]),
]})
# ---------- Apps ----------
tabs.append({"name": "Apps", "sources": [S+"22210419290521-Apps"], "confidence": "medium",
  "note": "NX replaces the classic Tools tab with Apps; help lists items flat, ribbon grouping not verified",
  "panels": [p("Apps (grouping not verified)", S+"22210419290521-Apps", [c(x) for x in ["MCT Command Shell","General Section Designer","Sectional Property Calculator","Tendon Profile Generator","Dynamic Report","Seismic Data Generator","Convert Meta Files to DXF Files","Text Editor","Graphic Editor","Customize","API Settings","Connect","Plug-in"]], inferred_grouping=True)]}) 

file_menu = [c(x) for x in ["New Project","Open Project","Close Project","Save","Save As","Save Current Stage As"]] + [
  c("Import", note="sub-items not retrieved"),
  c("Export", sub=["Gen MGT File","MXT File (for FEA/GTS)","AutoCAD DXF File","Frame Section for Solid","Frame Section for Plate","IFC File"], note="sub-items from midas Gen 2020 (820) manual, NOT verified for Civil NX", sub_sources=[GEN_EXPORT], sub_confidence="low"),
  c("Merge data file")] + [c(x) for x in ["Print","Print Preview","Print Setup","Graphic Files","Print Meta Files"]]

panes = [
 {"name": "Model Window", "notes": "Main working view; multiple Model Windows allowed, each can have its own coordinate system, all share one database.", "sources": [FW], "confidence": "high"},
 {"name": "Main Menu (ribbon)", "notes": "Tabbed ribbon holding all commands and shortcut keys. Tutorials write paths as 'Main Menu > [Tab] Tab > [Group] Group > Command'.", "sources": [FW, T_ML], "confidence": "high"},
 {"name": "Tree Menu", "notes": "Docked (left by default). Lists the work process modelling->analysis->design->report; double-click opens dialog. Tabs per the Gen NX Tree Menu article: Menu Tree, Tables Tree (sub-categories Structure / Result / Design / Query Table; no context menu), Group Tree (Structure, Boundary, Load, Tendon groups; selection with Shift/Ctrl, rename/delete/move, active/inactive context menu), Works Tree (real-time tree of model input, loads, boundaries; select/modify/activate; drag & drop property assignment). Classic Civil also had a Report tab (Dynamic Report) - Civil NX tab set not separately verified.", "sources": [FW, TREE, BLOG_TREE, "https://resource.midasuser.com/en/blog/bridge/tipstutorials/midas-civil-gui-techniques-for-beginners"], "confidence": "medium"},
 {"name": "Tree Menu 2", "notes": "Second tree used together with the Tree Menu to view Works tree and Group info, and to host element/boundary input dialogs alongside the Works tree.", "sources": [FW], "confidence": "high"},
 {"name": "Stage Step dropdown", "notes": "Drop-down to choose the current Construction Stage (Base / CS1...) for checking model and results per stage.", "sources": [FW, "https://resource.midasuser.com/en/blog/bridge/tipstutorials/midas-civil-gui-techniques-for-beginners"], "confidence": "high"},
 {"name": "View Navigation", "notes": "On-screen view manipulation control (view cube-like navigator); exact widgets only visible in image, not text-verified.", "sources": [FW], "confidence": "medium"},
 {"name": "Toolbar / Icon Menu", "notes": "Icon Menu for frequently used functions, grouped by tabs (Tabbed Toolbar); user-customizable. Exact icon set not verified.", "sources": [FW], "confidence": "medium"},
 {"name": "Task Pane", "notes": "Shows work sequence, required and optional input items per analysis type as a tree with descriptions; for advanced analyses. Has its own help article (Task Pane) not fetched.", "sources": [FW, CAT], "confidence": "high"},
 {"name": "Context Menu", "notes": "Right-click in Model Window or Works Tree; contents depend on work situation, selection and click location.", "sources": [FW], "confidence": "high"},
 {"name": "Table Window", "notes": "Excel-like spreadsheet for input data and results; edit/add/search/sort, graph plotting, copy/paste with Excel. Records Activation dialog for result tables. Help article 'Usage of Table Tool' exists (not fetched).", "sources": [FW, TREE, CAT], "confidence": "high"},
 {"name": "Message Window", "notes": "Information, warning and error messages for modelling and analysis.", "sources": [FW], "confidence": "high"},
 {"name": "Docking behaviour", "notes": "Tree Menu, Task Pane and Message Window can float anywhere and be Auto Hide / Hide.", "sources": [TREE, CLASSIC_FW], "confidence": "medium"},
 {"name": "Properties window / Query-Info window", "notes": "NOT found in NX sources. Query is via Node/Element > Query (Query Nodes / Query Elements). Element/boundary input dialogs can dock in Tree Menu 2.", "sources": [], "confidence": "low"},
]
status_bar = {"sources": [FW], "confidence": "high", "items": [
  {"name": "Status", "note": "system status"},
  {"name": "Selected Node/Element Number", "note": "number of node/element under the cursor (hovered)"},
  {"name": "UCS Information", "note": "coordinates of selected node/element in UCS"},
  {"name": "GCS Information", "note": "coordinates in GCS"},
  {"name": "Number of selected nodes and elements"},
  {"name": "Unit Change", "note": "set/change unit system; tutorials: units changeable by clicking the status bar (Length e.g. m, Force(Mass) e.g. kN(ton))", "sources": [FW, T_CS]},
  {"name": "View Controller", "note": "opacity, font size, label size or whole view scale"},
  {"name": "Scale Slider"},
  {"name": "Scale Level Box", "note": "numeric scale value"}],
  "not_found": "Snap toggles and selection filters in the status bar are not mentioned in NX sources (Snap is in View > Grid / Snap)"}
quick_access = {"confidence": "low", "sources": [], "note": "No NX source text describing the Quick Access Toolbar was retrieved; items below are inferred from common practice only.",
  "items": [c("New Project", inferred=True), c("Open Project", inferred=True), c("Save", inferred=True), c("Undo", inferred=True), c("Redo", inferred=True)]}
other_ui = {"select_toolbar": {"confidence": "medium", "sources": [S+"22217238459161-Select"], "note": "NX help has only Select and Unselect entries under View > Select; the individual selection modes (window, polygon, intersect, by plane, by number, previous, all...) were not text-verified for NX."},
  "view_toolbar": {"confidence": "medium", "sources": [S+"25505821345433-View", S+"22217256889753-Display"], "note": "View group commands (Initial/Previous View, Redraw, View Point, Pan, Zoom, Rotate, Named View/Plane, Capture) and Display group (Hidden, Shrink, Perspective, Transparency, Rendering Option) — see View tab."},
  "keyboard_shortcuts": {"confidence": "low", "sources": [CAT], "note": "Appendix article 'List of Keyboard Shortcuts' exists but was not fetched."}}

source_notes = ("Primary source: MIDAS Support 'Online Help_CIVIL NX' category (Zendesk help center, crawled 2026-12-08), whose section tree mirrors the ribbon: level-1 = ribbon tab, level-2 = ribbon group (or, for Load/Results, a Load Type/Result Type mode), level-3 = dropdown button or group. "
 "Group names and paths cross-checked against official CIVIL NX tutorials on support.midasuser.com ('Main Menu > [Tab] Tab > [Group] Group > Command'). Command names are the help article titles; on the real ribbon labels are often shorter (e.g. 'Moving Load' for 'Moving Load Analysis Control', 'Influ. Lines'). "
 "Tab order follows the help category order: File(app menu), Project, View, Structure, Node/Element, Properties, Boundary, Load, Analysis, Results, Pushover, Design, Rating, Apps (order on the actual ribbon not image-verified). "
 "Civil NX has no separate PSC, Query or Tools tab in the help: PSC design is a Design group, Query is a Node/Element group, Tools became Apps, Structure Type/Unit System/Groups moved to the new Project tab. "
 "Fields: inferred=true -> item not in sources; inferred_grouping=true -> item is sourced but its group/button placement is a guess; note containing 'not retrieved' -> a dropdown exists but its items were not fetched because support.midasuser.com returned HTTP 429 (hard stop). "
 "Load and Results tabs carry a 'modes' array: each mode has its own panels that replace the tab's groups when selected.")

out = {"source_notes": source_notes, "product": "midas Civil NX", "retrieved": "2026-12-08",
  "tab_order": ["File"] + [t["name"] for t in tabs], "tabs": tabs, "file_menu": {"sources": [S+"22208008139673-File"], "confidence": "high", "items": file_menu},
  "panes": panes, "status_bar": status_bar, "quick_access": quick_access, "other_ui": other_ui}
json.dump(out, open("civil_nx_ribbon.json", "w"), ensure_ascii=False, indent=1)

# stats
def count_cmds(panels):
    n = 0; s = 0
    for pp in panels:
        for cc in pp["commands"]:
            n += 1; s += len(cc.get("sub", []))
    return n, s
rows = []
tot_p = tot_c = tot_s = 0
for t in tabs:
    panels = list(t["panels"])
    for m in t.get("modes", []): panels += m["panels"]
    n, s = count_cmds(panels)
    rows.append((t["name"], len(panels), n, s, t["confidence"], len(t.get("modes", []))))
    tot_p += len(panels); tot_c += n; tot_s += s
json.dump({"rows": rows, "tot": [tot_p, tot_c, tot_s], "file": len(file_menu)}, open("/tmp/civil_stats.json", "w"))
print(rows, tot_p, tot_c, tot_s, len(file_menu))
