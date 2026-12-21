//! Civil NX P3 property library on [`EditModel`]: materials, sections,
//! tapered section groups and their assignment to elements.
//!
//! Members keep their solver values (`E`, `G`, `A`, `Iy`, `Iz`, `J`,
//! density) in [`EditMember::section`] / [`EditMember::density`]; the
//! optional [`EditMember::material`] / [`EditMember::section_id`] links say
//! where they came from.  Editing a library entry re-applies it to every
//! linked member; a direct value edit on a member clears the link.  Every
//! mutation bumps the revision once, so the GUI commits it as one undo step.

use super::{EditError, EditMember, EditModel, MemberId};
use crate::project::{length, sub};
use crate::properties::{
    self, JMethod, MaterialId, MaterialProp, SectionId, SectionProp, SectionShape, TaperedGroup,
    Variation, translate_civil_error,
};
use structural_analysis::FrameSection3D;

fn op(msg: impl Into<String>) -> EditError {
    EditError::InvalidOperation(msg.into())
}

impl EditModel {
    // ── accessors ──────────────────────────────────────────────────────

    pub fn materials(&self) -> &[MaterialProp] {
        &self.materials
    }

    pub fn sections(&self) -> &[SectionProp] {
        &self.sections
    }

    pub fn tapered_groups(&self) -> &[TaperedGroup] {
        &self.tapered_groups
    }

    pub fn material(&self, id: MaterialId) -> Option<&MaterialProp> {
        self.materials.iter().find(|m| m.id == id)
    }

    pub fn section_prop(&self, id: SectionId) -> Option<&SectionProp> {
        self.sections.iter().find(|s| s.id == id)
    }

    /// Next free material number (Civil NX numbers from 1).
    pub fn next_material_id(&self) -> MaterialId {
        MaterialId(self.materials.iter().map(|m| m.id.0).max().unwrap_or(0) + 1)
    }

    /// Next free section number (from 1).
    pub fn next_section_id(&self) -> SectionId {
        SectionId(self.sections.iter().map(|s| s.id.0).max().unwrap_or(0) + 1)
    }

    /// Members linked to a material.
    pub fn members_with_material(&self, id: MaterialId) -> Vec<MemberId> {
        self.members
            .iter()
            .filter(|m| m.material == Some(id))
            .map(|m| m.id)
            .collect()
    }

    /// Members linked to a section.
    pub fn members_with_section(&self, id: SectionId) -> Vec<MemberId> {
        self.members
            .iter()
            .filter(|m| m.section_id == Some(id))
            .map(|m| m.id)
            .collect()
    }

    /// Restore the library (deserialization).  No revision bump.
    pub fn set_property_parts(
        &mut self,
        materials: Vec<MaterialProp>,
        sections: Vec<SectionProp>,
        groups: Vec<TaperedGroup>,
    ) {
        self.materials = materials;
        self.sections = sections;
        self.tapered_groups = groups;
    }

    // ── application to members ─────────────────────────────────────────

    /// Re-derive one member's solver values from its links.
    pub(super) fn sync_member(
        m: &mut EditMember,
        mats: &[MaterialProp],
        secs: &[SectionProp],
    ) -> Result<(), EditError> {
        let s = m.section;
        let (mut e, mut g, mut a, mut iy, mut iz, mut j) =
            (s.E(), s.G(), s.area(), s.iy(), s.iz(), s.j());
        if let Some(mid) = m.material {
            let mat = mats
                .iter()
                .find(|x| x.id == mid)
                .ok_or_else(|| op(format!("material {} not found", mid.0)))?;
            e = mat.e;
            g = mat.g;
            m.density = mat.density;
        }
        if let Some(sid) = m.section_id {
            let sec = secs
                .iter()
                .find(|x| x.id == sid)
                .ok_or_else(|| op(format!("section {} not found", sid.0)))?;
            a = sec.values.area;
            iy = sec.values.iy;
            iz = sec.values.iz;
            j = sec.values.j;
        }
        m.section = FrameSection3D::new(e, g, a, iy, iz, j)
            .map_err(|err| EditError::InvalidSection(format!("{err:?}")))?;
        Ok(())
    }

    /// Re-apply the library to every linked member.
    fn sync_all(&mut self) -> Result<(), EditError> {
        let (mats, secs) = (&self.materials, &self.sections);
        for m in self
            .members
            .iter_mut()
            .filter(|m| m.material.is_some() || m.section_id.is_some())
        {
            Self::sync_member(m, mats, secs)?;
        }
        Ok(())
    }

    /// *Assign* a material and / or section to elements.  `None` leaves that
    /// link unchanged; use [`EditModel::detach_properties`] to clear.
    pub fn assign_properties(
        &mut self,
        ids: &[MemberId],
        material: Option<MaterialId>,
        section: Option<SectionId>,
    ) -> Result<(), EditError> {
        if ids.is_empty() {
            return Err(op("no elements selected"));
        }
        if material.is_none() && section.is_none() {
            return Err(op("choose a material or a section to assign"));
        }
        if let Some(mid) = material {
            self.material(mid)
                .ok_or_else(|| op(format!("material {} not found", mid.0)))?;
        }
        if let Some(sid) = section {
            self.section_prop(sid)
                .ok_or_else(|| op(format!("section {} not found", sid.0)))?;
        }
        for &id in ids {
            self.member(id).ok_or(EditError::MemberNotFound(id))?;
        }
        let (mats, secs) = (&self.materials, &self.sections);
        for m in self.members.iter_mut().filter(|m| ids.contains(&m.id)) {
            if material.is_some() {
                m.material = material;
            }
            if section.is_some() {
                m.section_id = section;
            }
            Self::sync_member(m, mats, secs)?;
        }
        self.bump_revision();
        Ok(())
    }

    /// Clear the material / section links of elements (values stay).
    pub fn detach_properties(
        &mut self,
        ids: &[MemberId],
        material: bool,
        section: bool,
    ) -> Result<(), EditError> {
        for &id in ids {
            let m = self
                .members
                .iter_mut()
                .find(|m| m.id == id)
                .ok_or(EditError::MemberNotFound(id))?;
            if material {
                m.material = None;
            }
            if section {
                m.section_id = None;
            }
        }
        self.bump_revision();
        Ok(())
    }

    // ── materials ──────────────────────────────────────────────────────

    /// Add a material; a zero or taken ID gets the next free number.
    pub fn add_material(&mut self, mut mat: MaterialProp) -> Result<MaterialId, EditError> {
        mat.validate().map_err(op)?;
        if mat.id.0 == 0 || self.material(mat.id).is_some() {
            mat.id = self.next_material_id();
        }
        let id = mat.id;
        self.materials.push(mat);
        self.materials.sort_by_key(|m| m.id);
        self.bump_revision();
        Ok(id)
    }

    /// Replace a material (same ID) and re-apply it to its members.
    pub fn update_material(&mut self, mat: MaterialProp) -> Result<(), EditError> {
        mat.validate().map_err(op)?;
        let slot = self
            .materials
            .iter_mut()
            .find(|m| m.id == mat.id)
            .ok_or_else(|| op(format!("material {} not found", mat.id.0)))?;
        if *slot == mat {
            return Ok(());
        }
        *slot = mat;
        self.sync_all()?;
        self.bump_revision();
        Ok(())
    }

    /// Delete an unused material (refused while elements use it).
    pub fn delete_material(&mut self, id: MaterialId) -> Result<(), EditError> {
        self.material(id)
            .ok_or_else(|| op(format!("material {} not found", id.0)))?;
        let used = self.members_with_material(id);
        if !used.is_empty() {
            return Err(op(format!(
                "material {} is used by {} element(s); assign another material first",
                id.0,
                used.len()
            )));
        }
        self.materials.retain(|m| m.id != id);
        self.bump_revision();
        Ok(())
    }

    // ── sections ───────────────────────────────────────────────────────

    /// Add a section (computed now).  Returns its number.
    pub fn add_section(&mut self, name: &str, shape: SectionShape) -> Result<SectionId, EditError> {
        let id = self.next_section_id();
        let s = SectionProp::new(id, name, shape).map_err(op)?;
        self.sections.push(s);
        self.bump_revision();
        Ok(id)
    }

    /// Replace a section's name / shape; recomputes and re-applies.
    pub fn update_section(
        &mut self,
        id: SectionId,
        name: &str,
        shape: SectionShape,
    ) -> Result<(), EditError> {
        let slot = self
            .sections
            .iter_mut()
            .find(|s| s.id == id)
            .ok_or_else(|| op(format!("section {} not found", id.0)))?;
        if slot.name == name && slot.shape == shape {
            return Ok(());
        }
        let keep_fem = slot.shape == shape && slot.values.j_method == JMethod::Fem;
        let mut values = properties::compute(&shape).map_err(|e| op(translate_civil_error(&e)))?;
        if keep_fem {
            let o = slot.values;
            values.j = o.j;
            values.j_method = JMethod::Fem;
            (values.iw, values.sc_y, values.sc_z) = (o.iw, o.sc_y, o.sc_z);
            if o.asy > 0.0 || o.asz > 0.0 {
                (values.asy, values.asz) = (o.asy, o.asz);
            }
        }
        let shear = slot.shear;
        *slot = SectionProp {
            id,
            name: name.to_string(),
            shape,
            values,
            shear,
        };
        self.sync_all()?;
        self.bump_revision();
        Ok(())
    }

    /// Store the warping-FEM results (*Refine*): `J`, `Iw`, shear centre and
    /// the energy-equivalent shear areas.
    pub fn set_section_fem(
        &mut self,
        id: SectionId,
        f: &crate::properties::FemSectionProps,
    ) -> Result<(), EditError> {
        let vals = [f.j, f.iw, f.sc_y, f.sc_z, f.asy, f.asz];
        if vals.iter().any(|v| !v.is_finite())
            || f.j <= 0.0
            || f.iw < 0.0
            || f.asy < 0.0
            || f.asz < 0.0
        {
            return Err(EditError::InvalidSection(
                "warping FEM returned invalid properties".into(),
            ));
        }
        let slot = self
            .sections
            .iter_mut()
            .find(|s| s.id == id)
            .ok_or_else(|| op(format!("section {} not found", id.0)))?;
        let v = &mut slot.values;
        (v.j, v.iw, v.sc_y, v.sc_z, v.asy, v.asz) = (f.j, f.iw, f.sc_y, f.sc_z, f.asy, f.asz);
        v.j_method = JMethod::Fem;
        self.sync_all()?;
        self.bump_revision();
        Ok(())
    }

    /// Set a section's effective-shear-area mode (Timoshenko beam).
    pub fn set_section_shear(
        &mut self,
        id: SectionId,
        mode: crate::properties::ShearAreaMode,
    ) -> Result<(), EditError> {
        if let crate::properties::ShearAreaMode::User { asy, asz } = mode
            && !(asy.is_finite() && asz.is_finite() && asy >= 0.0 && asz >= 0.0)
        {
            return Err(EditError::InvalidSection(
                "shear areas must be finite and ≥ 0".into(),
            ));
        }
        let slot = self
            .sections
            .iter_mut()
            .find(|s| s.id == id)
            .ok_or_else(|| op(format!("section {} not found", id.0)))?;
        if slot.shear == mode {
            return Ok(());
        }
        slot.shear = mode;
        self.bump_revision();
        Ok(())
    }

    /// Effective shear areas `(Asy, Asz)` of a member for the analysis:
    /// zero unless *Consider shear deformation* is on and the member is
    /// linked to a library section (direct value sections have none).
    pub fn member_shear_areas(&self, member: &EditMember) -> [f64; 2] {
        if !self.loads().analysis.structure.shear_deformation {
            return [0.0; 2];
        }
        let Some(sec) = member
            .section_id
            .and_then(|sid| self.sections.iter().find(|s| s.id == sid))
        else {
            return [0.0; 2];
        };
        sec.shear_areas()
    }

    /// Store a refined torsion constant (from the warping FEM).
    pub fn set_section_j(
        &mut self,
        id: SectionId,
        j: f64,
        method: JMethod,
    ) -> Result<(), EditError> {
        if !j.is_finite() || j <= 0.0 {
            return Err(EditError::InvalidSection("J must be positive".into()));
        }
        let slot = self
            .sections
            .iter_mut()
            .find(|s| s.id == id)
            .ok_or_else(|| op(format!("section {} not found", id.0)))?;
        slot.values.j = j;
        slot.values.j_method = method;
        self.sync_all()?;
        self.bump_revision();
        Ok(())
    }

    /// Delete an unused section (refused while elements or a tapered group
    /// use it).
    pub fn delete_section(&mut self, id: SectionId) -> Result<(), EditError> {
        self.section_prop(id)
            .ok_or_else(|| op(format!("section {} not found", id.0)))?;
        let used = self.members_with_section(id);
        if !used.is_empty() {
            return Err(op(format!(
                "section {} is used by {} element(s); assign another section first",
                id.0,
                used.len()
            )));
        }
        if let Some(g) = self
            .tapered_groups
            .iter()
            .find(|g| g.sections.contains(&id))
        {
            return Err(op(format!(
                "section {} belongs to tapered group '{}'",
                id.0, g.name
            )));
        }
        self.sections.retain(|s| s.id != id);
        self.bump_revision();
        Ok(())
    }

    // ── tapered section groups ─────────────────────────────────────────

    /// Order `ids` into a connected chain (i → j).  Errors when the
    /// elements do not form one simple path.
    pub fn member_chain(&self, ids: &[MemberId]) -> Result<Vec<(MemberId, bool)>, EditError> {
        use std::collections::HashMap;
        if ids.is_empty() {
            return Err(op("no elements selected"));
        }
        let mut deg: HashMap<u32, usize> = HashMap::new();
        for &id in ids {
            let m = self.member(id).ok_or(EditError::MemberNotFound(id))?;
            *deg.entry(m.node_i.0).or_default() += 1;
            *deg.entry(m.node_j.0).or_default() += 1;
        }
        if deg.values().any(|&d| d > 2) {
            return Err(op("elements branch: a tapered group must be one chain"));
        }
        let mut ends: Vec<u32> = deg
            .iter()
            .filter(|(_, d)| **d == 1)
            .map(|(n, _)| *n)
            .collect();
        ends.sort_unstable();
        if ends.len() != 2 {
            return Err(op("elements do not form an open chain"));
        }
        // Start at the end that is an i-node of its element when possible.
        let start = ends
            .iter()
            .copied()
            .find(|n| {
                ids.iter()
                    .any(|&id| self.member(id).unwrap().node_i.0 == *n)
            })
            .unwrap_or(ends[0]);
        let mut chain = Vec::new();
        let mut used = vec![false; ids.len()];
        let mut at = start;
        while chain.len() < ids.len() {
            let Some((k, &id)) = ids.iter().enumerate().find(|(k, id)| {
                let m = self.member(**id).unwrap();
                !used[*k] && (m.node_i.0 == at || m.node_j.0 == at)
            }) else {
                return Err(op("elements are not connected"));
            };
            used[k] = true;
            let m = self.member(id).unwrap();
            let forward = m.node_i.0 == at;
            at = if forward { m.node_j.0 } else { m.node_i.0 };
            chain.push((id, forward));
        }
        Ok(chain)
    }

    /// Create a *Tapered Section Group*: one tapered section per element of
    /// the chain, interpolated from `i` to `j` by chain length with
    /// `t^exponent` (optionally symmetric), assigned to the elements.
    #[allow(clippy::too_many_arguments)]
    pub fn create_tapered_group(
        &mut self,
        name: &str,
        ids: &[MemberId],
        i: SectionShape,
        j: SectionShape,
        exponent: f64,
        symmetric: bool,
        y_var: Variation,
        z_var: Variation,
    ) -> Result<Vec<SectionId>, EditError> {
        let name = name.trim();
        if name.is_empty() {
            return Err(op("group name is empty"));
        }
        if self.tapered_groups.iter().any(|g| g.name == name) {
            return Err(op(format!("a tapered group named '{name}' already exists")));
        }
        if !(exponent.is_finite() && exponent > 0.0) {
            return Err(op("exponent must be positive"));
        }
        let chain = self.member_chain(ids)?;
        let lengths: Vec<f64> = chain
            .iter()
            .map(|(id, _)| {
                let m = self.member(*id).unwrap();
                let a = self.node_xyz(m.node_i);
                let b = self.node_xyz(m.node_j);
                length(sub(b, a))
            })
            .collect();
        let t = properties::group_parameters(&lengths, exponent, symmetric);
        // Validate both ends before creating anything.
        properties::interpolate_shape(&i, &j, 0.0).map_err(|e| op(translate_civil_error(&e)))?;
        properties::compute(&i).map_err(|e| op(translate_civil_error(&e)))?;
        properties::compute(&j).map_err(|e| op(translate_civil_error(&e)))?;
        let mut created = Vec::new();
        for (k, (id, forward)) in chain.iter().enumerate() {
            let a = properties::interpolate_shape(&i, &j, t[k])
                .map_err(|e| op(translate_civil_error(&e)))?;
            let b = properties::interpolate_shape(&i, &j, t[k + 1])
                .map_err(|e| op(translate_civil_error(&e)))?;
            // The section's i-end must sit at the element's node i.
            let (si, sj) = if *forward { (a, b) } else { (b, a) };
            let shape = SectionShape::Tapered {
                i: Box::new(si),
                j: Box::new(sj),
                y_var,
                z_var,
            };
            let sid = self.add_section(&format!("{name}-{}", k + 1), shape)?;
            self.members
                .iter_mut()
                .find(|m| m.id == *id)
                .unwrap()
                .section_id = Some(sid);
            created.push(sid);
        }
        self.sync_all()?;
        self.tapered_groups.push(TaperedGroup {
            name: name.to_string(),
            members: chain.iter().map(|(id, _)| id.0).collect(),
            i,
            j,
            exponent,
            symmetric,
            sections: created.clone(),
        });
        self.bump_revision();
        Ok(created)
    }

    /// Delete a tapered group; its sections are removed once no element
    /// uses them any more (elements keep their current values, unlinked).
    pub fn delete_tapered_group(&mut self, name: &str) -> Result<(), EditError> {
        let pos = self
            .tapered_groups
            .iter()
            .position(|g| g.name == name)
            .ok_or_else(|| op(format!("tapered group '{name}' not found")))?;
        let g = self.tapered_groups.remove(pos);
        for m in self.members.iter_mut() {
            if m.section_id.is_some_and(|s| g.sections.contains(&s)) {
                m.section_id = None;
            }
        }
        self.sections.retain(|s| !g.sections.contains(&s.id));
        self.bump_revision();
        Ok(())
    }

    fn node_xyz(&self, id: super::NodeId) -> [f64; 3] {
        self.node(id).map(|n| [n.x, n.y, n.z]).unwrap_or([0.0; 3])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::properties::{MaterialType, PscKind, PscParams, UserShape, material_db_lookup};

    fn frame() -> EditModel {
        let mut m = EditModel::new();
        let n: Vec<_> = (0..4)
            .map(|k| m.add_node(k as f64 * 5.0, 0.0, 0.0).unwrap())
            .collect();
        for w in n.windows(2) {
            m.add_member(w[0], w[1]).unwrap();
        }
        m
    }

    #[test]
    fn assign_material_and_section_drives_member_values() {
        let mut m = frame();
        let mat = m
            .add_material(MaterialProp::from_db(
                MaterialId(0),
                material_db_lookup("JTG 3362-2018", "C50").unwrap(),
            ))
            .unwrap();
        assert_eq!(mat, MaterialId(1));
        let sec = m
            .add_section(
                "Box",
                SectionShape::Psc(PscParams::default_of(PscKind::OneCell)),
            )
            .unwrap();
        assert_eq!(sec, SectionId(1));
        let ids: Vec<MemberId> = m.members().iter().map(|x| x.id).collect();
        m.assign_properties(&ids[..2], Some(mat), Some(sec))
            .unwrap();
        let v = m.section_prop(sec).unwrap().values;
        let mm = m.member(ids[0]).unwrap();
        assert_eq!(mm.section.E(), 3.45e10);
        assert_eq!(mm.section.area(), v.area);
        assert_eq!(mm.density, 2500.0);
        assert_eq!(m.members_with_section(sec).len(), 2);

        // Editing the section re-applies it; deleting a used one is refused.
        let mut p = PscParams::default_of(PscKind::OneCell);
        p.h = 3.0;
        m.update_section(sec, "Box", SectionShape::Psc(p)).unwrap();
        assert!(m.member(ids[1]).unwrap().section.iy() > v.iy);
        assert!(m.delete_section(sec).is_err());
        assert!(m.delete_material(mat).is_err());
        let mut mat2 = m.material(mat).unwrap().clone();
        mat2.e = 3.0e10;
        m.update_material(mat2).unwrap();
        assert_eq!(m.member(ids[0]).unwrap().section.E(), 3.0e10);

        // A direct edit detaches.
        m.set_member_section(ids[0], 2e11, 8e10, 0.01, 1e-4, 1e-4, 1e-5)
            .unwrap();
        assert_eq!(m.member(ids[0]).unwrap().section_id, None);
        assert_eq!(m.members_with_section(sec), vec![ids[1]]);
    }

    #[test]
    fn copies_and_divisions_keep_links() {
        let mut m = frame();
        let sec = m
            .add_section("I", SectionShape::User(UserShape::default_of(4)))
            .unwrap();
        let id = m.members()[0].id;
        m.assign_properties(&[id], None, Some(sec)).unwrap();
        m.divide_members(&[id], 2).unwrap();
        assert_eq!(m.members_with_section(sec).len(), 2);
    }

    #[test]
    fn tapered_group_over_a_chain() {
        let mut m = frame();
        let ids: Vec<MemberId> = m.members().iter().map(|x| x.id).collect();
        let i = SectionShape::User(UserShape::I {
            h: 0.9,
            b: 0.3,
            tw: 0.012,
            tf: 0.02,
        });
        let j = SectionShape::User(UserShape::I {
            h: 0.5,
            b: 0.3,
            tw: 0.012,
            tf: 0.02,
        });
        let secs = m
            .create_tapered_group(
                "TG1",
                &[ids[2], ids[0], ids[1]],
                i,
                j,
                1.0,
                false,
                Variation::Cubic,
                Variation::Linear,
            )
            .unwrap();
        assert_eq!(secs.len(), 3);
        // Stiffness decreases monotonically along the chain.
        let iy: Vec<f64> = ids
            .iter()
            .map(|id| m.member(*id).unwrap().section.iy())
            .collect();
        assert!(iy[0] > iy[1] && iy[1] > iy[2], "{iy:?}");
        assert!(
            m.create_tapered_group(
                "TG1",
                &ids,
                SectionShape::User(UserShape::default_of(4)),
                SectionShape::User(UserShape::default_of(4)),
                1.0,
                false,
                Variation::Linear,
                Variation::Linear
            )
            .is_err()
        );
        m.delete_tapered_group("TG1").unwrap();
        assert!(m.sections().is_empty());
        assert!(m.members().iter().all(|x| x.section_id.is_none()));
        let _ = MaterialType::Steel;
    }

    #[test]
    fn chain_rejects_branches() {
        let mut m = frame();
        let a = m.nodes()[1].id;
        let b = m.add_node(5.0, 5.0, 0.0).unwrap();
        let extra = m.add_member(a, b).unwrap();
        let mut ids: Vec<MemberId> = m.members().iter().map(|x| x.id).collect();
        assert!(m.member_chain(&ids).is_err());
        ids.retain(|x| *x != extra);
        assert_eq!(m.member_chain(&ids).unwrap().len(), 3);
    }

    #[test]
    fn persistence_round_trip_and_backward_compat() {
        use crate::persistence::{deserialize_project, serialize_project};
        let mut m = frame();
        let mat = m
            .add_material(MaterialProp::from_db(
                MaterialId(0),
                material_db_lookup("EN 1993-1-1", "S355").unwrap(),
            ))
            .unwrap();
        let sec = m
            .add_section(
                "HEB300",
                SectionShape::Db {
                    family: crate::properties::DbFamily::EnI,
                    designation: "HEB300".into(),
                },
            )
            .unwrap();
        let ids: Vec<MemberId> = m.members().iter().map(|x| x.id).collect();
        m.assign_properties(&ids, Some(mat), Some(sec)).unwrap();
        m.create_tapered_group(
            "H",
            &ids[1..],
            SectionShape::Psc(PscParams::default_of(PscKind::TwoCell)),
            SectionShape::Psc(PscParams {
                h: 4.0,
                ..PscParams::default_of(PscKind::TwoCell)
            }),
            2.0,
            true,
            Variation::Parabolic,
            Variation::Linear,
        )
        .unwrap();
        let text = serialize_project(&m).unwrap();
        let back = deserialize_project(&text).unwrap();
        assert_eq!(back.materials(), m.materials());
        assert_eq!(back.sections(), m.sections());
        assert_eq!(back.tapered_groups(), m.tapered_groups());
        for (a, b) in back.members().iter().zip(m.members()) {
            assert_eq!(
                (a.material, a.section_id, a.density),
                (b.material, b.section_id, b.density)
            );
        }
        assert_eq!(back.fingerprint(), m.fingerprint());
        assert_eq!(back.member(ids[0]).unwrap().section_id, Some(sec));

        // A P2-era file (no property fields) still loads, without links.
        let old = serialize_project(&frame()).unwrap();
        assert!(!old.contains("materials") && !old.contains("section_id"));
        let loaded = deserialize_project(&old).unwrap();
        assert!(loaded.materials().is_empty() && loaded.sections().is_empty());

        // A dangling link is rejected.
        let bad = text.replacen("\"section_id\": 1\n", "\"section_id\": 99\n", 1);
        assert!(bad != text, "replacement did not apply");
        assert!(deserialize_project(&bad).is_err());
    }
}
