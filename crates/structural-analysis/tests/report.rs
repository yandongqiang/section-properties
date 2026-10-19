//! Plain-text result and design report tests.

#![allow(non_snake_case)]

use structural_analysis::{
    ConcreteMaterial, ContourField, DesignCode, Dof3D, FrameModel3D, FrameSection3D, LoadSource,
    MemberDesignSpec, RcDesignCode, RcMemberDesignSpec, RcSection, RebarMaterial, Report,
    SteelMaterial, SteelSection, check_rc_members, check_steel_members, contour_report_text,
    frame3d_summary_report, rc_design_report_text, steel_design_report_text, write_text_report,
};

fn frame_section() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-2, 1e-4, 2e-4, 3e-4).unwrap()
}

// ---------------------------------------------------------------------------
// Report builder
// ---------------------------------------------------------------------------

#[test]
fn report_builder_formats_lines() {
    let mut r = Report::new();
    r.title("Title");
    r.heading("Section");
    r.key_value("Key", 42);
    r.line("plain");
    r.blank();
    let text = r.render();
    assert!(text.starts_with("Title\n=====\n"));
    assert!(text.contains("Section\n-------\n"));
    assert!(text.contains("  Key: 42\n"));
    assert!(text.contains("plain\n"));
}

// ---------------------------------------------------------------------------
// Frame summary
// ---------------------------------------------------------------------------

#[test]
fn frame3d_summary_report_contents() {
    let l = 2.0;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    for d in [Dof3D::Uy, Dof3D::Uz, Dof3D::Rx, Dof3D::Ry, Dof3D::Rz] {
        m.fix_dof(n1, d, 0.0).unwrap();
    }
    m.add_nodal_load(n1, 0.0, -1000.0, 0.0, 0.0, 0.0, 0.0)
        .unwrap();
    let r = m.solve().unwrap();

    let text = frame3d_summary_report(&m, &r, &LoadSource::ModelLoads).unwrap();
    assert!(text.contains("Structural Analysis Report"));
    assert!(text.contains("  Nodes: 2"));
    assert!(text.contains("  Members: 1"));
    assert!(text.contains("Max translation"));
    assert!(text.contains("Total reaction"));
}

// ---------------------------------------------------------------------------
// Design reports
// ---------------------------------------------------------------------------

#[test]
fn steel_design_report_text_lists_members() {
    let l = 2.0;
    let p = 1.0e6;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    for d in [Dof3D::Uy, Dof3D::Uz, Dof3D::Rx, Dof3D::Ry, Dof3D::Rz] {
        m.fix_dof(n1, d, 0.0).unwrap();
    }
    m.add_nodal_load(n1, p, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();
    let r = m.solve().unwrap();

    let spec = MemberDesignSpec {
        member_idx: 0,
        code: DesignCode::Aisc360Lrfd,
        material: SteelMaterial::new(355e6, 200e9).unwrap(),
        section: SteelSection::rectangle(0.1, 0.2).unwrap(),
        k_y: 1.0,
        k_z: 1.0,
        l_y: l,
        l_z: l,
    };
    let rep = check_steel_members(&m, &r, &[spec]).unwrap();

    let text = steel_design_report_text(&rep);
    assert!(text.contains("Steel Member Design Report"));
    assert!(text.contains("Members checked: 1"));
    assert!(text.contains("Member   0"));
}

#[test]
fn rc_design_report_text_lists_members() {
    let l = 2.0;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    for d in [Dof3D::Uy, Dof3D::Uz, Dof3D::Rx, Dof3D::Ry, Dof3D::Rz] {
        m.fix_dof(n1, d, 0.0).unwrap();
    }
    m.add_nodal_load(n1, 0.0, -5000.0, 0.0, 0.0, 0.0, 0.0)
        .unwrap();
    let r = m.solve().unwrap();

    let spec = RcMemberDesignSpec {
        member_idx: 0,
        concrete: ConcreteMaterial::new(30e6).unwrap(),
        rebar: RebarMaterial::new(420e6, 200e9).unwrap(),
        section: RcSection::new(0.3, 0.5, 0.44, 0.06, 1500e-6, 0.0, 142e-6, 0.2).unwrap(),
        moment_axis: Dof3D::Rz,
        code: RcDesignCode::Aci318,
    };
    let rep = check_rc_members(&m, &r, &[spec]).unwrap();

    let text = rc_design_report_text(&rep);
    assert!(text.contains("Reinforced-Concrete Member Design Report"));
    assert!(text.contains("Members checked: 1"));
    assert!(text.contains("Member   0"));
}

// ---------------------------------------------------------------------------
// Contour report
// ---------------------------------------------------------------------------

#[test]
fn contour_report_text_includes_range_and_levels() {
    let field = ContourField::from_values(vec![0.0, 5.0, 10.0]);
    let text = contour_report_text("von Mises stress (Pa)", &field);
    assert!(text.contains("Contour Field"));
    assert!(text.contains("Nodes: 3"));
    assert!(text.contains("Min"));
    assert!(text.contains("Max"));
    assert!(text.contains("Levels"));
}

// ---------------------------------------------------------------------------
// File export
// ---------------------------------------------------------------------------

#[test]
fn report_write_to_round_trips() {
    let mut r = Report::new();
    r.title("Exported");
    r.key_value("Nodes", 2);

    let path = std::env::temp_dir().join("sp_report_write_to.txt");
    r.write_to(&path).unwrap();
    let read = std::fs::read_to_string(&path).unwrap();
    assert_eq!(read, r.render());
    assert!(read.contains("Exported"));
    let _ = std::fs::remove_file(&path);
}

#[test]
fn write_text_report_round_trips() {
    let path = std::env::temp_dir().join("sp_write_text_report.txt");
    write_text_report(&path, "hello report\n").unwrap();
    assert_eq!(std::fs::read_to_string(&path).unwrap(), "hello report\n");
    let _ = std::fs::remove_file(&path);
}

#[test]
fn contour_field_to_csv_lists_populated_nodes() {
    let field = ContourField::from_values(vec![1.0, 2.0]);
    let csv = field.to_csv();
    let lines: Vec<&str> = csv.lines().collect();
    assert_eq!(lines[0], "node,value");
    assert!(lines[1].starts_with("0,1.00000000e0"));
    assert!(lines[2].starts_with("1,2.00000000e0"));
}
