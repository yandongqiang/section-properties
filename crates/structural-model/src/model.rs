//! The engineering model, id allocation, mutators and revision tracking.
//!
//! # Revision policy
//!
//! Every successful mutator (`add_*`, `insert_*`, `edit_*`, `remove_*`) bumps
//! [`Model::revision`] exactly once. Read-only accessors, `validate`,
//! serialisation and deserialisation never change it. A failed `insert_*`
//! (duplicate id) or a no-op `remove_*` does not bump it. The revision is
//! serialised with the model and restored verbatim.
//!
//! # Removal semantics
//!
//! Removal **cascades** and is documented per method:
//!
//! * removing a node removes every member incident to it, its nodal loads and
//!   the member loads of those incident members;
//! * removing a section or material removes every member that references it
//!   and those members' loads;
//! * removing a member removes its member loads;
//! * removing a story sets `Node::story` to `None` (nodes and loads are kept);
//! * removing a load case removes its nodal and member loads and its terms
//!   from every combination (the combination itself is kept, possibly with no
//!   terms);
//! * removing a load combination does not touch any load.
//!
//! Identifiers of removed entities are retired: counters only move forward.

use crate::element::Member;
use crate::ids::{
    LoadCaseId, LoadCombinationId, LoadId, MaterialId, MemberId, NodeId, SectionId, StoryId,
};
use crate::load::{CombinationKind, LoadCase, LoadCombination};
use crate::loads::{Loads, MemberLoad, MemberLoadKind, NodalLoad};
use crate::material::Material;
use crate::node::{Node, Story};
use crate::section::{Section, SectionShape};
use crate::validation::{EntityKind, ModelError};
use serde::{Deserialize, Serialize};

/// Monotonic id counters stored in the model.
///
/// They survive serialisation, so reopening a file never reuses an id that was
/// retired before saving. Explicit `insert_*` calls advance the relevant
/// counter past the inserted id.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct IdCounters {
    #[serde(default)]
    next_story: u64,
    #[serde(default)]
    next_node: u64,
    #[serde(default)]
    next_material: u64,
    #[serde(default)]
    next_section: u64,
    #[serde(default)]
    next_member: u64,
    #[serde(default)]
    next_load_case: u64,
    #[serde(default)]
    next_load_combination: u64,
    #[serde(default)]
    next_load: u64,
}

impl Default for IdCounters {
    fn default() -> Self {
        Self {
            next_story: 1,
            next_node: 1,
            next_material: 1,
            next_section: 1,
            next_member: 1,
            next_load_case: 1,
            next_load_combination: 1,
            next_load: 1,
        }
    }
}

fn next_free(current: &mut u64, is_taken: impl Fn(u64) -> bool) -> u64 {
    let mut candidate = (*current).max(1);
    while is_taken(candidate) {
        candidate += 1;
    }
    *current = candidate + 1;
    candidate
}

fn observe_id(counter: &mut u64, id: u64) {
    if *counter <= id {
        *counter = id.saturating_add(1);
    }
}

/// The complete UI-agnostic structural engineering model.
///
/// Collections are private: all mutation goes through methods that maintain
/// revision and id-counter invariants. Use the read accessors (`nodes()`,
/// `member(id)`, …) to inspect the model.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Model {
    #[serde(default)]
    stories: Vec<Story>,
    #[serde(default)]
    nodes: Vec<Node>,
    #[serde(default)]
    materials: Vec<Material>,
    #[serde(default)]
    sections: Vec<Section>,
    #[serde(default)]
    members: Vec<Member>,
    #[serde(default)]
    load_cases: Vec<LoadCase>,
    #[serde(default)]
    load_combinations: Vec<LoadCombination>,
    #[serde(default)]
    loads: Loads,
    #[serde(default)]
    revision: u64,
    #[serde(default)]
    next_ids: IdCounters,
}

impl Default for Model {
    fn default() -> Self {
        Self::new()
    }
}

impl Model {
    /// Creates an empty model at revision 0.
    pub fn new() -> Self {
        Self {
            stories: Vec::new(),
            nodes: Vec::new(),
            materials: Vec::new(),
            sections: Vec::new(),
            members: Vec::new(),
            load_cases: Vec::new(),
            load_combinations: Vec::new(),
            loads: Loads::new(),
            revision: 0,
            next_ids: IdCounters::default(),
        }
    }

    /// Current model revision.
    pub fn revision(&self) -> u64 {
        self.revision
    }

    fn touch(&mut self) {
        self.revision = self.revision.saturating_add(1);
    }

    // ---------------------------------------------------------------------
    // Read accessors
    // ---------------------------------------------------------------------

    /// All stories, in insertion order.
    pub fn stories(&self) -> &[Story] {
        &self.stories
    }

    /// Finds a story by id.
    pub fn story(&self, id: StoryId) -> Option<&Story> {
        self.stories.iter().find(|story| story.id == id)
    }

    /// All nodes, in insertion order.
    pub fn nodes(&self) -> &[Node] {
        &self.nodes
    }

    /// Finds a node by id.
    pub fn node(&self, id: NodeId) -> Option<&Node> {
        self.nodes.iter().find(|node| node.id == id)
    }

    /// All materials, in insertion order.
    pub fn materials(&self) -> &[Material] {
        &self.materials
    }

    /// Finds a material by id.
    pub fn material(&self, id: MaterialId) -> Option<&Material> {
        self.materials.iter().find(|material| material.id == id)
    }

    /// All sections, in insertion order.
    pub fn sections(&self) -> &[Section] {
        &self.sections
    }

    /// Finds a section by id.
    pub fn section(&self, id: SectionId) -> Option<&Section> {
        self.sections.iter().find(|section| section.id == id)
    }

    /// All members, in insertion order.
    pub fn members(&self) -> &[Member] {
        &self.members
    }

    /// Finds a member by id.
    pub fn member(&self, id: MemberId) -> Option<&Member> {
        self.members.iter().find(|member| member.id == id)
    }

    /// All load cases, in insertion order.
    pub fn load_cases(&self) -> &[LoadCase] {
        &self.load_cases
    }

    /// Finds a load case by id.
    pub fn load_case(&self, id: LoadCaseId) -> Option<&LoadCase> {
        self.load_cases.iter().find(|case| case.id == id)
    }

    /// All load combinations, in insertion order.
    pub fn load_combinations(&self) -> &[LoadCombination] {
        &self.load_combinations
    }

    /// Finds a load combination by id.
    pub fn load_combination(&self, id: LoadCombinationId) -> Option<&LoadCombination> {
        self.load_combinations
            .iter()
            .find(|combination| combination.id == id)
    }

    /// All loads (nodal and member), grouped by target kind.
    pub fn loads(&self) -> &Loads {
        &self.loads
    }

    /// All nodal loads, in insertion order.
    pub fn nodal_loads(&self) -> &[NodalLoad] {
        self.loads.nodal()
    }

    /// All member loads, in insertion order.
    pub fn member_loads(&self) -> &[MemberLoad] {
        self.loads.member()
    }

    /// Finds a nodal load by id.
    pub fn nodal_load(&self, id: LoadId) -> Option<&NodalLoad> {
        self.loads.nodal_load(id)
    }

    /// Finds a member load by id.
    pub fn member_load(&self, id: LoadId) -> Option<&MemberLoad> {
        self.loads.member_load(id)
    }

    /// Nodal loads belonging to `case`.
    pub fn nodal_loads_for_case(&self, case: LoadCaseId) -> impl Iterator<Item = &NodalLoad> {
        self.loads
            .nodal()
            .iter()
            .filter(move |load| load.case == case)
    }

    /// Member loads belonging to `case`.
    pub fn member_loads_for_case(&self, case: LoadCaseId) -> impl Iterator<Item = &MemberLoad> {
        self.loads
            .member()
            .iter()
            .filter(move |load| load.case == case)
    }

    /// Nodal loads applied to `node`.
    pub fn nodal_loads_on_node(&self, node: NodeId) -> impl Iterator<Item = &NodalLoad> {
        self.loads
            .nodal()
            .iter()
            .filter(move |load| load.node == node)
    }

    /// Member loads applied to `member`.
    pub fn member_loads_on_member(&self, member: MemberId) -> impl Iterator<Item = &MemberLoad> {
        self.loads
            .member()
            .iter()
            .filter(move |load| load.member == member)
    }

    // ---------------------------------------------------------------------
    // Add (automatic ids)
    // ---------------------------------------------------------------------

    /// Adds a story and returns its new id.
    pub fn add_story(&mut self, name: impl Into<String>, elevation: f64) -> StoryId {
        let mut candidate = self.next_ids.next_story.max(1);
        while self.stories.iter().any(|story| story.id.0 == candidate) {
            candidate += 1;
        }
        self.next_ids.next_story = candidate + 1;
        let id = StoryId::new(candidate);
        self.stories.push(Story::new(id, name, elevation));
        self.touch();
        id
    }

    /// Adds a node at `(x, y, z)` in metres and returns its new id.
    pub fn add_node(&mut self, x: f64, y: f64, z: f64) -> NodeId {
        let id = NodeId::new(next_free(&mut self.next_ids.next_node, |candidate| {
            self.nodes.iter().any(|node| node.id.0 == candidate)
        }));
        self.nodes.push(Node::new(id, x, y, z));
        self.touch();
        id
    }

    /// Adds a material and returns its new id.
    ///
    /// Use [`Model::edit_material`] to set an explicit `G` or thermal expansion.
    pub fn add_material(
        &mut self,
        name: impl Into<String>,
        e: f64,
        nu: f64,
        rho: f64,
    ) -> MaterialId {
        let id = MaterialId::new(next_free(&mut self.next_ids.next_material, |candidate| {
            self.materials
                .iter()
                .any(|material| material.id.0 == candidate)
        }));
        self.materials.push(Material::new(id, name, e, nu, rho));
        self.touch();
        id
    }

    /// Adds a section and returns its new id.
    pub fn add_section(&mut self, name: impl Into<String>, shape: SectionShape) -> SectionId {
        let id = SectionId::new(next_free(&mut self.next_ids.next_section, |candidate| {
            self.sections
                .iter()
                .any(|section| section.id.0 == candidate)
        }));
        self.sections.push(Section::new(id, name, shape));
        self.touch();
        id
    }

    /// Adds a frame member and returns its new id.
    ///
    /// The member starts with beta = 0, no releases and no offsets; use
    /// [`Model::edit_member`] to set those. References are not checked here:
    /// building/importing may temporarily leave the model invalid, and
    /// [`Model::validate`] is the integrity boundary.
    pub fn add_member(
        &mut self,
        start: NodeId,
        end: NodeId,
        section: SectionId,
        material: MaterialId,
    ) -> MemberId {
        let id = MemberId::new(next_free(&mut self.next_ids.next_member, |candidate| {
            self.members.iter().any(|member| member.id.0 == candidate)
        }));
        self.members
            .push(Member::new(id, start, end, section, material));
        self.touch();
        id
    }

    /// Adds a load case with self weight excluded and returns its new id.
    pub fn add_load_case(
        &mut self,
        name: impl Into<String>,
        kind: crate::load::LoadCaseKind,
    ) -> LoadCaseId {
        let id = LoadCaseId::new(next_free(&mut self.next_ids.next_load_case, |candidate| {
            self.load_cases.iter().any(|case| case.id.0 == candidate)
        }));
        self.load_cases.push(LoadCase::new(id, name, kind));
        self.touch();
        id
    }

    /// Adds a load combination and returns its new id.
    pub fn add_combination(
        &mut self,
        name: impl Into<String>,
        kind: CombinationKind,
        terms: Vec<(LoadCaseId, f64)>,
    ) -> LoadCombinationId {
        let id = LoadCombinationId::new(next_free(
            &mut self.next_ids.next_load_combination,
            |candidate| {
                self.load_combinations
                    .iter()
                    .any(|combination| combination.id.0 == candidate)
            },
        ));
        self.load_combinations
            .push(LoadCombination::new(id, name, kind, terms));
        self.touch();
        id
    }

    /// Adds a nodal load and returns its new id.
    ///
    /// `values` is `[Fx, Fy, Fz, Mx, My, Mz]` in global axes, N and N·m.
    /// References are not checked here; [`Model::validate`] is the integrity
    /// boundary.
    pub fn add_nodal_load(&mut self, node: NodeId, case: LoadCaseId, values: [f64; 6]) -> LoadId {
        let id = LoadId::new(next_free(&mut self.next_ids.next_load, |candidate| {
            self.loads.contains_id(LoadId::new(candidate))
        }));
        self.loads
            .push_nodal(NodalLoad::new(id, node, case, values));
        self.touch();
        id
    }

    /// Adds a member load and returns its new id.
    ///
    /// References are not checked here; [`Model::validate`] is the integrity
    /// boundary.
    pub fn add_member_load(
        &mut self,
        member: MemberId,
        case: LoadCaseId,
        kind: MemberLoadKind,
    ) -> LoadId {
        let id = LoadId::new(next_free(&mut self.next_ids.next_load, |candidate| {
            self.loads.contains_id(LoadId::new(candidate))
        }));
        self.loads
            .push_member(MemberLoad::new(id, member, case, kind));
        self.touch();
        id
    }

    // ---------------------------------------------------------------------
    // Insert (explicit ids, for import/migration/tests)
    // ---------------------------------------------------------------------

    /// Inserts a story with an explicit id.
    pub fn insert_story(&mut self, story: Story) -> Result<(), ModelError> {
        if self.story(story.id).is_some() {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::Story,
                id: story.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_story, story.id.0);
        self.stories.push(story);
        self.touch();
        Ok(())
    }

    /// Inserts a node with an explicit id.
    pub fn insert_node(&mut self, node: Node) -> Result<(), ModelError> {
        if self.node(node.id).is_some() {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::Node,
                id: node.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_node, node.id.0);
        self.nodes.push(node);
        self.touch();
        Ok(())
    }

    /// Inserts a material with an explicit id.
    pub fn insert_material(&mut self, material: Material) -> Result<(), ModelError> {
        if self.material(material.id).is_some() {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::Material,
                id: material.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_material, material.id.0);
        self.materials.push(material);
        self.touch();
        Ok(())
    }

    /// Inserts a section with an explicit id.
    pub fn insert_section(&mut self, section: Section) -> Result<(), ModelError> {
        if self.section(section.id).is_some() {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::Section,
                id: section.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_section, section.id.0);
        self.sections.push(section);
        self.touch();
        Ok(())
    }

    /// Inserts a member with an explicit id.
    pub fn insert_member(&mut self, member: Member) -> Result<(), ModelError> {
        if self.member(member.id).is_some() {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::Member,
                id: member.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_member, member.id.0);
        self.members.push(member);
        self.touch();
        Ok(())
    }

    /// Inserts a load case with an explicit id.
    pub fn insert_load_case(&mut self, case: LoadCase) -> Result<(), ModelError> {
        if self.load_case(case.id).is_some() {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::LoadCase,
                id: case.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_load_case, case.id.0);
        self.load_cases.push(case);
        self.touch();
        Ok(())
    }

    /// Inserts a load combination with an explicit id.
    pub fn insert_combination(&mut self, combination: LoadCombination) -> Result<(), ModelError> {
        if self.load_combination(combination.id).is_some() {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::LoadCombination,
                id: combination.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_load_combination, combination.id.0);
        self.load_combinations.push(combination);
        self.touch();
        Ok(())
    }

    /// Inserts a nodal load with an explicit id.
    ///
    /// Fails if the id is already used by a nodal **or** member load, because
    /// both kinds share one [`LoadId`] namespace.
    pub fn insert_nodal_load(&mut self, load: NodalLoad) -> Result<(), ModelError> {
        if self.loads.contains_id(load.id) {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::Load,
                id: load.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_load, load.id.0);
        self.loads.push_nodal(load);
        self.touch();
        Ok(())
    }

    /// Inserts a member load with an explicit id.
    ///
    /// Fails if the id is already used by a nodal **or** member load, because
    /// both kinds share one [`LoadId`] namespace.
    pub fn insert_member_load(&mut self, load: MemberLoad) -> Result<(), ModelError> {
        if self.loads.contains_id(load.id) {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::Load,
                id: load.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_load, load.id.0);
        self.loads.push_member(load);
        self.touch();
        Ok(())
    }

    // ---------------------------------------------------------------------
    // Edit (bump revision if the entity exists)
    // ---------------------------------------------------------------------

    /// Edits a story in place. Returns `false` if the id does not exist.
    ///
    /// The revision is bumped whenever the entity exists (a no-op closure is
    /// indistinguishable from a real edit).
    pub fn edit_story(&mut self, id: StoryId, edit: impl FnOnce(&mut Story)) -> bool {
        let Some(story) = self.stories.iter_mut().find(|story| story.id == id) else {
            return false;
        };
        edit(story);
        self.touch();
        true
    }

    /// Edits a node in place. Returns `false` if the id does not exist.
    pub fn edit_node(&mut self, id: NodeId, edit: impl FnOnce(&mut Node)) -> bool {
        let Some(node) = self.nodes.iter_mut().find(|node| node.id == id) else {
            return false;
        };
        edit(node);
        self.touch();
        true
    }

    /// Edits a material in place. Returns `false` if the id does not exist.
    pub fn edit_material(&mut self, id: MaterialId, edit: impl FnOnce(&mut Material)) -> bool {
        let Some(material) = self.materials.iter_mut().find(|material| material.id == id) else {
            return false;
        };
        edit(material);
        self.touch();
        true
    }

    /// Edits a section in place. Returns `false` if the id does not exist.
    pub fn edit_section(&mut self, id: SectionId, edit: impl FnOnce(&mut Section)) -> bool {
        let Some(section) = self.sections.iter_mut().find(|section| section.id == id) else {
            return false;
        };
        edit(section);
        self.touch();
        true
    }

    /// Edits a member in place. Returns `false` if the id does not exist.
    pub fn edit_member(&mut self, id: MemberId, edit: impl FnOnce(&mut Member)) -> bool {
        let Some(member) = self.members.iter_mut().find(|member| member.id == id) else {
            return false;
        };
        edit(member);
        self.touch();
        true
    }

    /// Edits a load case in place. Returns `false` if the id does not exist.
    pub fn edit_load_case(&mut self, id: LoadCaseId, edit: impl FnOnce(&mut LoadCase)) -> bool {
        let Some(case) = self.load_cases.iter_mut().find(|case| case.id == id) else {
            return false;
        };
        edit(case);
        self.touch();
        true
    }

    /// Edits a load combination in place. Returns `false` if the id does not exist.
    pub fn edit_combination(
        &mut self,
        id: LoadCombinationId,
        edit: impl FnOnce(&mut LoadCombination),
    ) -> bool {
        let Some(combination) = self
            .load_combinations
            .iter_mut()
            .find(|combination| combination.id == id)
        else {
            return false;
        };
        edit(combination);
        self.touch();
        true
    }

    /// Edits a nodal load in place. Returns `false` if the id does not exist.
    ///
    /// The revision is bumped whenever the load exists (a no-op closure is
    /// indistinguishable from a real edit). References are not re-checked;
    /// call [`Model::validate`] after editing.
    pub fn edit_nodal_load(&mut self, id: LoadId, edit: impl FnOnce(&mut NodalLoad)) -> bool {
        if !self.loads.edit_nodal(id, edit) {
            return false;
        }
        self.touch();
        true
    }

    /// Edits a member load in place. Returns `false` if the id does not exist.
    ///
    /// The revision is bumped whenever the load exists. References and
    /// magnitudes are not re-checked; call [`Model::validate`] after editing.
    pub fn edit_member_load(&mut self, id: LoadId, edit: impl FnOnce(&mut MemberLoad)) -> bool {
        if !self.loads.edit_member(id, edit) {
            return false;
        }
        self.touch();
        true
    }

    // ---------------------------------------------------------------------
    // Remove (cascading)
    // ---------------------------------------------------------------------

    /// Removes a story and detaches it from every node.
    ///
    /// Nodes are kept; their `story` becomes `None`. Returns `false` if the id
    /// does not exist (and does not bump the revision).
    pub fn remove_story(&mut self, id: StoryId) -> bool {
        let Some(index) = self.stories.iter().position(|story| story.id == id) else {
            return false;
        };
        self.stories.remove(index);
        for node in &mut self.nodes {
            if node.story == Some(id) {
                node.story = None;
            }
        }
        self.touch();
        true
    }

    /// Removes a node, its nodal loads, and every member incident to it
    /// together with those members' loads.
    pub fn remove_node(&mut self, id: NodeId) -> bool {
        let Some(index) = self.nodes.iter().position(|node| node.id == id) else {
            return false;
        };
        let removed_members: Vec<MemberId> = self
            .members
            .iter()
            .filter(|member| member.start == id || member.end == id)
            .map(|member| member.id)
            .collect();
        self.nodes.remove(index);
        self.members
            .retain(|member| member.start != id && member.end != id);
        self.loads.remove_nodal_on_node(id);
        self.prune_member_loads(&removed_members);
        self.touch();
        true
    }

    /// Removes a material, every member that references it, and those
    /// members' loads.
    pub fn remove_material(&mut self, id: MaterialId) -> bool {
        let Some(index) = self.materials.iter().position(|material| material.id == id) else {
            return false;
        };
        let removed_members: Vec<MemberId> = self
            .members
            .iter()
            .filter(|member| member.material == id)
            .map(|member| member.id)
            .collect();
        self.materials.remove(index);
        self.members.retain(|member| member.material != id);
        self.prune_member_loads(&removed_members);
        self.touch();
        true
    }

    /// Removes a section, every member that references it, and those members'
    /// loads.
    pub fn remove_section(&mut self, id: SectionId) -> bool {
        let Some(index) = self.sections.iter().position(|section| section.id == id) else {
            return false;
        };
        let removed_members: Vec<MemberId> = self
            .members
            .iter()
            .filter(|member| member.section == id)
            .map(|member| member.id)
            .collect();
        self.sections.remove(index);
        self.members.retain(|member| member.section != id);
        self.prune_member_loads(&removed_members);
        self.touch();
        true
    }

    /// Removes a member and its member loads.
    pub fn remove_member(&mut self, id: MemberId) -> bool {
        let Some(index) = self.members.iter().position(|member| member.id == id) else {
            return false;
        };
        self.members.remove(index);
        self.prune_member_loads(&[id]);
        self.touch();
        true
    }

    /// Removes a load case, its nodal and member loads, and its terms from
    /// every combination.
    ///
    /// Combinations are kept even if they end up with no terms. Call
    /// [`Model::validate_report`] to see unused-case warnings.
    pub fn remove_load_case(&mut self, id: LoadCaseId) -> bool {
        let Some(index) = self.load_cases.iter().position(|case| case.id == id) else {
            return false;
        };
        self.load_cases.remove(index);
        for combination in &mut self.load_combinations {
            combination.terms.retain(|(case, _)| *case != id);
        }
        self.loads.remove_for_case(id);
        self.touch();
        true
    }

    /// Removes a load combination. Loads are not affected.
    pub fn remove_combination(&mut self, id: LoadCombinationId) -> bool {
        let Some(index) = self
            .load_combinations
            .iter()
            .position(|combination| combination.id == id)
        else {
            return false;
        };
        self.load_combinations.remove(index);
        self.touch();
        true
    }

    /// Removes a nodal load. Returns `false` if the id does not exist.
    pub fn remove_nodal_load(&mut self, id: LoadId) -> bool {
        if !self.loads.remove_nodal(id) {
            return false;
        }
        self.touch();
        true
    }

    /// Removes a member load. Returns `false` if the id does not exist.
    pub fn remove_member_load(&mut self, id: LoadId) -> bool {
        if !self.loads.remove_member(id) {
            return false;
        }
        self.touch();
        true
    }

    /// Drops member loads attached to the removed members (cascade helper).
    fn prune_member_loads(&mut self, removed: &[MemberId]) {
        if removed.is_empty() {
            return;
        }
        self.loads
            .retain_member_loads(|load| !removed.contains(&load.member));
    }
}
