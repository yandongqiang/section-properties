//! Y-up → Z-up rotation of a whole model (see [`crate::zup`]).

use super::{EditModel, SupportSpec};
use crate::dynamics::AnalysisDim;
use crate::loads::LoadDir;
use crate::plate::PressureDir;
use crate::zup::{perm6, rot, rot_comp, rot_node_angles, rot6, rot6_opt, rot66};

impl EditModel {
    /// Rotate a model read from a Y-up file (format ≤ 4) into the Z-up
    /// convention: `(x, y, z) → (x, −z, y)` for everything stored in global
    /// coordinates.  Results of the rotated model are the old results
    /// rotated (displacements / reactions) or identical (element forces).
    pub(crate) fn rotate_y_up_to_z_up(&mut self) {
        let framed: std::collections::HashSet<u32> =
            self.boundary.node_axes.iter().map(|a| a.node).collect();
        for n in &mut self.nodes {
            let [x, y, z] = rot([n.x, n.y, n.z]);
            (n.x, n.y, n.z) = (x, y, z);
        }
        for m in &mut self.members {
            m.ref_vec = rot(m.ref_vec);
        }
        for (id, s) in &mut self.supports {
            if !framed.contains(&id.0) {
                *s = SupportSpec::custom(rot6_opt(s.dofs()));
            }
        }
        for (id, l, _) in &mut self.nodal_loads {
            if !framed.contains(&id.0) {
                let v = rot6([l.fx, l.fy, l.fz, l.mx, l.my, l.mz]);
                (l.fx, l.fy, l.fz, l.mx, l.my, l.mz) = (v[0], v[1], v[2], v[3], v[4], v[5]);
            }
        }
        // Boundary.
        let b = &mut self.boundary;
        for s in &mut b.point_springs {
            if !framed.contains(&s.node) {
                s.k = perm6(s.k);
            }
        }
        for s in &mut b.general_springs {
            if !framed.contains(&s.node) {
                s.k = rot66(s.k);
            }
        }
        for l in &mut b.elastic_links {
            l.ref_vec = rot(l.ref_vec);
        }
        for r in &mut b.rigid_links {
            r.dofs = perm6(r.dofs);
        }
        for o in &mut b.end_offsets {
            if o.coord == crate::boundary::OffsetCoord::Global {
                o.i = rot(o.i);
                o.j = rot(o.j);
            }
        }
        for a in &mut b.node_axes {
            a.angles_deg = rot_node_angles(a.angles_deg);
        }
        // Loads.
        let l = &mut self.loads;
        let rot_dir = |d: LoadDir| match d {
            LoadDir::GlobalY => (LoadDir::GlobalZ, 1.0),
            LoadDir::GlobalZ => (LoadDir::GlobalY, -1.0),
            d => (d, 1.0),
        };
        for t in &mut l.trapezoids {
            let (d, s) = rot_dir(t.dir);
            t.dir = d;
            t.q1 *= s;
            t.q2 *= s;
        }
        for s in &mut l.settlements {
            if !framed.contains(&s.node) {
                s.disp = rot6_opt(s.disp);
            }
        }
        for m in &mut l.masses {
            m.m = perm6(m.m);
        }
        let st = &mut l.analysis.structure;
        st.dim = match st.dim {
            // Old vertical X–Y frame → X–Z; old horizontal X–Z → X–Y; old
            // Z–Y (loaded through the serde alias) is the Y–Z frame.
            AnalysisDim::PlaneXY => AnalysisDim::PlaneXZ,
            AnalysisDim::PlaneXZ => AnalysisDim::PlaneXY,
            d => d,
        };
        for r in &mut l.analysis.rs_cases {
            r.dirs = [r.dirs[0], r.dirs[2], r.dirs[1]];
        }
        for u in &mut l.cable.ulf {
            for c in &mut u.constraints {
                // Displacement / reaction components are global.
                if c.kind == 0 || c.kind == 2 {
                    let (n, s) = rot_comp(c.comp as usize);
                    c.comp = n as u8;
                    if s < 0.0 {
                        // Value negates: = v → = −v; ≤ v → ≥ −v; ≥ v → ≤ −v;
                        // range [a, b] → [−b, −a].
                        if c.bound == 3 {
                            (c.v1, c.v2) = (-c.v2, -c.v1);
                        } else {
                            c.v1 = -c.v1;
                            c.bound = match c.bound {
                                1 => 2,
                                2 => 1,
                                b => b,
                            };
                        }
                    }
                }
            }
        }
        for a in &mut l.stage.cable_install.adjust_loads {
            a.force = rot(a.force);
        }
        for p in &mut self.plates.pressures {
            match p.dir {
                PressureDir::GlobalY => p.dir = PressureDir::GlobalZ,
                PressureDir::GlobalZ => {
                    p.dir = PressureDir::GlobalY;
                    p.p = -p.p;
                }
                _ => {}
            }
        }
        // UCS (display setting; origin and axes are global).
        let u = &mut self.settings.ucs;
        u.origin = rot(u.origin);
        u.x_axis = rot(u.x_axis);
        u.y_axis = rot(u.y_axis);
        self.bump_revision();
    }
}
