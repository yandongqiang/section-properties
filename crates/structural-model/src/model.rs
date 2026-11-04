//! The engineering model, id allocation, mutators and revision tracking.
//!
//! # Revision policy
//!
//! Every successful mutator (`add_*`, `insert_*`, `edit_*`, `remove_*`) bumps
//! [`Model::revision`] exactly once. Read-only accessors, `validate`,
//! serialisation and deserialisation never change it. A failed `insert_*`
//! (duplicate id) or a no-op `remove_*` does not bump it. The revision is
//! serialised with the model and restored verbatim. [`Model::set_next_ids`]
//! changes bookkeeping only and never bumps the revision.
//!
//! # Removal semantics
//!
//! Removal **cascades** and is documented per method:
//!
//! * removing a node removes every member, connector and shell incident to
//!   it, its nodal loads, its support (including all grounded springs), every
//!   solid element referencing it, the member loads of those incident
//!   members, the pressure loads of those incident shells and the body loads
//!   of those solids;
//! * removing a grounded spring removes only that spring
//!   ([`Model::remove_node_spring`]);
//! * removing a section or material removes every member that references it
//!   and those members' loads; removing a material also removes every shell
//!   and every solid that references it, and those shells' pressure loads and
//!   those solids' body loads;
//! * removing a member removes its member loads;
//! * removing a shell removes its pressure loads;
//! * removing a solid (either kind) removes its body loads;
//! * removing a connector removes only the connector;
//! * removing a story sets `Node::story` to `None` (nodes and loads are kept);
//! * removing a load case removes its nodal, member, shell and solid loads and
//!   its terms from every combination (the combination itself is kept, possibly
//!   with no terms);
//! * removing a load combination does not touch any load.
//!
//! Identifiers of removed entities are retired: counters only move forward.

use crate::connector::Connector;
use crate::element::Member;
use crate::ids::{
    ConnectorId, ConstructionStageId, LoadCaseId, LoadCombinationId, LoadId, MaterialId, MemberId,
    NodeId, SectionId, ShellId, SolidId, SpringId, StoryId,
};
use crate::load::{CombinationKind, EnvelopeSource, LoadCase, LoadCombination};
use crate::loads::{Loads, MemberLoad, MemberLoadKind, NodalLoad, ShellLoad, SolidLoad};
use crate::material::Material;
use crate::node::{Dof, Node, NodeSpring, Story};
use crate::rigid_link::RigidLink;
use crate::section::{Section, SectionShape};
use crate::shell::Shell;
use crate::solid::{SolidHex8, SolidTet4};
use crate::validation::{EntityKind, ModelError};
use serde::{Deserialize, Serialize};

/// Monotonic id counters stored in the model.
///
/// They survive serialisation, so reopening a file never reuses an id that was
/// retired before saving. Explicit `insert_*` calls advance the relevant
/// counter past the inserted id.
///
/// The fields are public so an application that owns its own id space (the
/// viewport bridge) can round-trip its counters through [`Model::next_ids`] /
/// [`Model::set_next_ids`]. See [`Model::set_next_ids`] for the revision and
/// floor policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct IdCounters {
    #[serde(default)]
    pub next_story: u64,
    #[serde(default)]
    pub next_node: u64,
    #[serde(default)]
    pub next_material: u64,
    #[serde(default)]
    pub next_section: u64,
    #[serde(default)]
    pub next_member: u64,
    #[serde(default)]
    pub next_shell: u64,
    #[serde(default)]
    pub next_solid: u64,
    #[serde(default)]
    pub next_connector: u64,
    #[serde(default)]
    pub next_rigid_link: u64,
    #[serde(default)]
    pub next_load_case: u64,
    #[serde(default)]
    pub next_load_combination: u64,
    #[serde(default)]
    pub next_load: u64,
    #[serde(default)]
    pub next_spring: u64,
    #[serde(default)]
    pub next_construction_stage: u64,
}

impl Default for IdCounters {
    fn default() -> Self {
        Self {
            next_story: 1,
            next_node: 1,
            next_material: 1,
            next_section: 1,
            next_member: 1,
            next_shell: 1,
            next_solid: 1,
            next_connector: 1,
            next_rigid_link: 1,
            next_load_case: 1,
            next_load_combination: 1,
            next_load: 1,
            next_spring: 1,
            next_construction_stage: 1,
        }
    }
}

/// One past the largest id in `ids`, or `fallback` when the collection is
/// empty.
fn counter_floor(ids: impl Iterator<Item = u64>, fallback: u64) -> u64 {
    ids.max().map(|id| id.saturating_add(1)).unwrap_or(fallback)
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

/// One construction stage in a staged-construction analysis.
///
/// `active_members` is **cumulative**: it lists every member that exists at
/// this stage (including members built in earlier stages).  `load_cases` are
/// the load cases solved with this stage's stiffness; their incremental
/// displacements are accumulated into the total.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ConstructionStage {
    pub id: ConstructionStageId,
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub active_members: Vec<MemberId>,
    #[serde(default)]
    pub load_cases: Vec<LoadCaseId>,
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
    shells: Vec<Shell>,
    #[serde(default)]
    solid_tet4: Vec<SolidTet4>,
    #[serde(default)]
    solid_hex8: Vec<SolidHex8>,
    #[serde(default)]
    connectors: Vec<Connector>,
    #[serde(default)]
    rigid_links: Vec<RigidLink>,
    #[serde(default)]
    load_cases: Vec<LoadCase>,
    #[serde(default)]
    load_combinations: Vec<LoadCombination>,
    #[serde(default)]
    loads: Loads,
    #[serde(default)]
    construction_stages: Vec<ConstructionStage>,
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
            shells: Vec::new(),
            solid_tet4: Vec::new(),
            solid_hex8: Vec::new(),
            connectors: Vec::new(),
            rigid_links: Vec::new(),
            load_cases: Vec::new(),
            load_combinations: Vec::new(),
            loads: Loads::new(),
            construction_stages: Vec::new(),
            revision: 0,
            next_ids: IdCounters::default(),
        }
    }

    /// Current model revision.
    pub fn revision(&self) -> u64 {
        self.revision
    }

    /// The id-allocation counters, including retired ids.
    ///
    /// The counters are bookkeeping, not engineering data: reading them never
    /// bumps the revision.
    pub fn next_ids(&self) -> &IdCounters {
        &self.next_ids
    }

    /// Replaces the id-allocation counters.
    ///
    /// # Revision policy
    ///
    /// This is **bookkeeping**, not an engineering edit, so the revision is
    /// **not** bumped. The counters are serialised with the model, so an
    /// external owner (for example the viewport's bridge) can round-trip its
    /// own allocator through [`Model::next_ids`] / `set_next_ids`.
    ///
    /// # Floor policy
    ///
    /// Each counter is clamped to at least `max(id) + 1` for the entities
    /// currently in the model, so a stale or zero counter can never make
    /// [`Model::add_*`] hand out an id that is already taken. Empty
    /// collections accept the supplied value unchanged (the application's
    /// counters legitimately start at `0`). Counters may be set *higher* than
    /// the floor to preserve ids retired before the model was built.
    ///
    /// Deserialisation restores the serialised counters verbatim; allocation
    /// still skips taken ids, so the no-reuse guarantee does not depend on
    /// this clamp.
    pub fn set_next_ids(&mut self, mut counters: IdCounters) {
        counters.next_story = counters.next_story.max(counter_floor(
            self.stories.iter().map(|story| story.id.0),
            0,
        ));
        counters.next_node = counters
            .next_node
            .max(counter_floor(self.nodes.iter().map(|node| node.id.0), 0));
        counters.next_material = counters.next_material.max(counter_floor(
            self.materials.iter().map(|material| material.id.0),
            0,
        ));
        counters.next_section = counters.next_section.max(counter_floor(
            self.sections.iter().map(|section| section.id.0),
            0,
        ));
        counters.next_member = counters.next_member.max(counter_floor(
            self.members.iter().map(|member| member.id.0),
            0,
        ));
        counters.next_shell = counters
            .next_shell
            .max(counter_floor(self.shells.iter().map(|shell| shell.id.0), 0));
        // Both solid kinds share one id space, so the floor is the maximum
        // over both collections.
        counters.next_solid = counters.next_solid.max(counter_floor(
            self.solid_tet4
                .iter()
                .map(|solid| solid.id.0)
                .chain(self.solid_hex8.iter().map(|solid| solid.id.0)),
            0,
        ));
        counters.next_connector = counters.next_connector.max(counter_floor(
            self.connectors.iter().map(|connector| connector.id.0),
            0,
        ));
        counters.next_load_case = counters.next_load_case.max(counter_floor(
            self.load_cases.iter().map(|case| case.id.0),
            0,
        ));
        counters.next_load_combination = counters.next_load_combination.max(counter_floor(
            self.load_combinations
                .iter()
                .map(|combination| combination.id.0),
            0,
        ));
        counters.next_load = counters
            .next_load
            .max(counter_floor(self.loads.ids().map(|id| id.0), 0));
        counters.next_spring = counters.next_spring.max(counter_floor(
            self.nodes
                .iter()
                .flat_map(|node| node.support.springs.iter().map(|spring| spring.id.0)),
            0,
        ));
        self.next_ids = counters;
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

    /// All flat shell elements, in insertion order.
    pub fn shells(&self) -> &[Shell] {
        &self.shells
    }

    /// Finds a shell by id.
    pub fn shell(&self, id: ShellId) -> Option<&Shell> {
        self.shells.iter().find(|shell| shell.id == id)
    }

    /// All `Tet4` solid elements, in insertion order.
    pub fn solid_tet4s(&self) -> &[SolidTet4] {
        &self.solid_tet4
    }

    /// Finds a `Tet4` solid by id.
    pub fn solid_tet4(&self, id: SolidId) -> Option<&SolidTet4> {
        self.solid_tet4.iter().find(|solid| solid.id == id)
    }

    /// All `Hex8` solid elements, in insertion order.
    pub fn solid_hex8s(&self) -> &[SolidHex8] {
        &self.solid_hex8
    }

    /// Finds a `Hex8` solid by id.
    pub fn solid_hex8(&self, id: SolidId) -> Option<&SolidHex8> {
        self.solid_hex8.iter().find(|solid| solid.id == id)
    }

    /// True when any solid element (of either kind) carries `id`.
    pub fn has_solid(&self, id: SolidId) -> bool {
        self.solid_tet4(id).is_some() || self.solid_hex8(id).is_some()
    }

    /// All two-node elastic connectors, in insertion order.
    pub fn connectors(&self) -> &[Connector] {
        &self.connectors
    }

    /// Finds a connector by id.
    pub fn connector(&self, id: ConnectorId) -> Option<&Connector> {
        self.connectors.iter().find(|connector| connector.id == id)
    }

    /// All rigid master–slave links, in insertion order.
    pub fn rigid_links(&self) -> &[RigidLink] {
        &self.rigid_links
    }

    /// Finds a rigid link by id.
    pub fn rigid_link(&self, id: ConnectorId) -> Option<&RigidLink> {
        self.rigid_links.iter().find(|rl| rl.id == id)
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

    /// All construction-stage definitions, in stage order.
    pub fn construction_stages(&self) -> &[ConstructionStage] {
        &self.construction_stages
    }

    /// Replace all construction stages (used by the model bridge during
    /// deserialisation).  Does not bump the revision — the caller controls
    /// when the revision changes.
    pub fn set_construction_stages(&mut self, stages: Vec<ConstructionStage>) {
        self.construction_stages = stages;
    }

    /// Upgrades the pre-`envelope_sources` envelope shape in place.
    ///
    /// Schema v5 envelopes used to store their unweighted case list as
    /// factor-1 `terms` (v5 had no envelope source field). Reading such a
    /// document converts that legacy list into [`EnvelopeSource::Case`]s when
    /// no sources are present, so the model meets the current invariant
    /// ("envelope ⇒ `terms` empty"). Linear combinations are never touched,
    /// and neither is an envelope that already has sources.
    ///
    /// This is a **read-time** adaptation only: it is not part of
    /// [`Model::validate`] and does not bump the revision. Callers are
    /// [`crate::ModelFile::from_json`] and
    /// [`crate::migrate::migrate_to_current`].
    pub(crate) fn upgrade_legacy_envelope_sources(&mut self) {
        for combination in &mut self.load_combinations {
            if combination.kind == CombinationKind::Envelope
                && combination.envelope_sources.is_empty()
                && !combination.terms.is_empty()
            {
                combination.envelope_sources = combination
                    .terms
                    .iter()
                    .map(|(case, _)| EnvelopeSource::Case(*case))
                    .collect();
                combination.terms.clear();
            }
        }
    }

    /// All loads (nodal, member, shell and solid), grouped by target kind.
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

    /// All shell pressure loads, in insertion order.
    pub fn shell_loads(&self) -> &[ShellLoad] {
        self.loads.shell()
    }

    /// Finds a nodal load by id.
    pub fn nodal_load(&self, id: LoadId) -> Option<&NodalLoad> {
        self.loads.nodal_load(id)
    }

    /// Finds a member load by id.
    pub fn member_load(&self, id: LoadId) -> Option<&MemberLoad> {
        self.loads.member_load(id)
    }

    /// Finds a shell pressure load by id.
    pub fn shell_load(&self, id: LoadId) -> Option<&ShellLoad> {
        self.loads.shell_load(id)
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

    /// Shell pressure loads belonging to `case`.
    pub fn shell_loads_for_case(&self, case: LoadCaseId) -> impl Iterator<Item = &ShellLoad> {
        self.loads
            .shell()
            .iter()
            .filter(move |load| load.case == case)
    }

    /// Shell pressure loads applied to `shell`.
    pub fn shell_loads_on_shell(&self, shell: ShellId) -> impl Iterator<Item = &ShellLoad> {
        self.loads
            .shell()
            .iter()
            .filter(move |load| load.shell == shell)
    }

    /// All solid body loads, in insertion order.
    pub fn solid_loads(&self) -> &[SolidLoad] {
        self.loads.solid()
    }

    /// Finds a solid body load by id.
    pub fn solid_load(&self, id: LoadId) -> Option<&SolidLoad> {
        self.loads.solid_load(id)
    }

    /// Solid body loads belonging to `case`.
    pub fn solid_loads_for_case(&self, case: LoadCaseId) -> impl Iterator<Item = &SolidLoad> {
        self.loads
            .solid()
            .iter()
            .filter(move |load| load.case == case)
    }

    /// Solid body loads applied to `solid`.
    pub fn solid_loads_on_solid(&self, solid: SolidId) -> impl Iterator<Item = &SolidLoad> {
        self.loads
            .solid()
            .iter()
            .filter(move |load| load.solid == solid)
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

    /// Adds a grounded spring on `dof` of an existing node and returns its new
    /// id, or `None` if the node does not exist.
    ///
    /// Ids come from the model-wide `next_spring` counter: they are never
    /// reused after [`Model::remove_node_spring`] or [`Model::remove_node`].
    /// Stiffness is not checked here (building may temporarily leave the model
    /// invalid); [`Model::validate`] rejects non-positive or non-finite values.
    /// Several springs may share one DOF.
    pub fn add_node_spring(
        &mut self,
        node: NodeId,
        dof: Dof,
        stiffness: f64,
        name: Option<String>,
    ) -> Option<SpringId> {
        let index = self
            .nodes
            .iter()
            .position(|candidate| candidate.id == node)?;
        let id = SpringId::new(next_free(&mut self.next_ids.next_spring, |candidate| {
            self.nodes.iter().any(|node| {
                node.support
                    .springs
                    .iter()
                    .any(|spring| spring.id.0 == candidate)
            })
        }));
        self.nodes[index].support.springs.push(NodeSpring {
            id,
            dof,
            stiffness,
            name,
        });
        self.touch();
        Some(id)
    }

    /// Removes one grounded spring from a node.
    ///
    /// Returns `false` (and does not bump the revision) if the node or the
    /// spring id does not exist.  Other springs on the same node and DOF are
    /// untouched, and the removed id is retired permanently.
    pub fn remove_node_spring(&mut self, node: NodeId, spring: SpringId) -> bool {
        let Some(node) = self.nodes.iter_mut().find(|candidate| candidate.id == node) else {
            return false;
        };
        let before = node.support.springs.len();
        node.support
            .springs
            .retain(|candidate| candidate.id != spring);
        if node.support.springs.len() == before {
            return false;
        }
        self.touch();
        true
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

    /// Adds a flat four-node shell and returns its new id.
    ///
    /// `nodes` is counter-clockwise seen from the element's positive normal;
    /// the shell starts with the default shear correction factor (`5/6`) and no
    /// name — use [`Model::edit_shell`] to set either.  References and geometry
    /// are not checked here: building/importing may temporarily leave the model
    /// invalid, and [`Model::validate`] is the integrity boundary.
    pub fn add_shell(
        &mut self,
        nodes: [NodeId; 4],
        material: MaterialId,
        thickness: f64,
    ) -> ShellId {
        let id = ShellId::new(next_free(&mut self.next_ids.next_shell, |candidate| {
            self.shells.iter().any(|shell| shell.id.0 == candidate)
        }));
        self.shells.push(Shell::new(id, nodes, material, thickness));
        self.touch();
        id
    }

    /// Adds a four-node tetrahedron (`Tet4`) solid and returns its new id.
    ///
    /// `nodes` is counter-clockwise seen from node 3 (positive volume); the
    /// solid starts unnamed — use [`Model::edit_solid_tet4`] to set a name.
    /// Ids come from the shared `next_solid` counter, so a `Tet4` and a
    /// `Hex8` never share an id.  References and geometry are not checked
    /// here: building/importing may temporarily leave the model invalid, and
    /// [`Model::validate`] is the integrity boundary.
    pub fn add_solid_tet4(&mut self, nodes: [NodeId; 4], material: MaterialId) -> SolidId {
        let id = SolidId::new(next_free(&mut self.next_ids.next_solid, |candidate| {
            self.solid_tet4.iter().any(|solid| solid.id.0 == candidate)
                || self.solid_hex8.iter().any(|solid| solid.id.0 == candidate)
        }));
        self.solid_tet4.push(SolidTet4::new(id, nodes, material));
        self.touch();
        id
    }

    /// Adds an eight-node hexahedron (`Hex8`) solid and returns its new id.
    ///
    /// `nodes` is the bottom face counter-clockwise followed by the top face
    /// in the same order; the solid starts unnamed — use
    /// [`Model::edit_solid_hex8`] to set a name.  Ids, references and geometry
    /// follow [`Model::add_solid_tet4`].
    pub fn add_solid_hex8(&mut self, nodes: [NodeId; 8], material: MaterialId) -> SolidId {
        let id = SolidId::new(next_free(&mut self.next_ids.next_solid, |candidate| {
            self.solid_tet4.iter().any(|solid| solid.id.0 == candidate)
                || self.solid_hex8.iter().any(|solid| solid.id.0 == candidate)
        }));
        self.solid_hex8.push(SolidHex8::new(id, nodes, material));
        self.touch();
        id
    }

    /// Adds a two-node elastic connector and returns its new id.
    ///
    /// `stiffness` is `[axial, shear_y, shear_z, torsion, bending_y,
    /// bending_z]` in the connector's local axes. The reference vector
    /// defaults to global `+Z`; use [`Model::edit_connector`] to set it.
    /// References and stiffness are not checked here: building/importing may
    /// temporarily leave the model invalid, and [`Model::validate`] is the
    /// integrity boundary.
    pub fn add_connector(
        &mut self,
        start: NodeId,
        end: NodeId,
        stiffness: [f64; 6],
    ) -> ConnectorId {
        let id = ConnectorId::new(next_free(&mut self.next_ids.next_connector, |candidate| {
            self.connectors
                .iter()
                .any(|connector| connector.id.0 == candidate)
        }));
        self.connectors
            .push(Connector::new(id, start, end, stiffness));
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

    /// Adds a uniform pressure load (N/m²) on a shell and returns its new id.
    ///
    /// The pressure acts along the shell's positive local normal (see
    /// [`crate::Shell`]) on its flat reference surface.  References and
    /// magnitudes are not checked here; [`Model::validate`] is the integrity
    /// boundary.
    pub fn add_shell_pressure(
        &mut self,
        shell: ShellId,
        case: LoadCaseId,
        pressure: f64,
    ) -> LoadId {
        let id = LoadId::new(next_free(&mut self.next_ids.next_load, |candidate| {
            self.loads.contains_id(LoadId::new(candidate))
        }));
        self.loads
            .push_shell(ShellLoad::new(id, shell, case, pressure));
        self.touch();
        id
    }

    /// Adds a uniform body load (N, total force) on a solid element and
    /// returns its new id.
    ///
    /// `direction` is **normalised** on add (a zero or non-finite vector is
    /// stored as given and rejected by [`Model::validate`]); `magnitude` is
    /// the total force in newtons, signed along the unit direction.  The
    /// analysis bridge distributes it over the element as an equivalent force
    /// per unit volume.  References and magnitudes are not checked here;
    /// [`Model::validate`] is the integrity boundary.
    pub fn add_solid_load(
        &mut self,
        solid: SolidId,
        case: LoadCaseId,
        direction: [f64; 3],
        magnitude: f64,
    ) -> LoadId {
        let id = LoadId::new(next_free(&mut self.next_ids.next_load, |candidate| {
            self.loads.contains_id(LoadId::new(candidate))
        }));
        self.loads
            .push_solid(SolidLoad::new(id, solid, case, direction, magnitude));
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
        for spring in &node.support.springs {
            observe_id(&mut self.next_ids.next_spring, spring.id.0);
        }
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

    /// Inserts a shell with an explicit id.
    pub fn insert_shell(&mut self, shell: Shell) -> Result<(), ModelError> {
        if self.shell(shell.id).is_some() {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::Shell,
                id: shell.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_shell, shell.id.0);
        self.shells.push(shell);
        self.touch();
        Ok(())
    }

    /// Inserts a `Tet4` solid with an explicit id.
    ///
    /// Fails if the id is already used by a solid of **either** kind, because
    /// both kinds share one [`SolidId`] space.
    pub fn insert_solid_tet4(&mut self, solid: SolidTet4) -> Result<(), ModelError> {
        if self.has_solid(solid.id) {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::Solid,
                id: solid.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_solid, solid.id.0);
        self.solid_tet4.push(solid);
        self.touch();
        Ok(())
    }

    /// Inserts a `Hex8` solid with an explicit id.
    ///
    /// Fails if the id is already used by a solid of **either** kind, because
    /// both kinds share one [`SolidId`] space.
    pub fn insert_solid_hex8(&mut self, solid: SolidHex8) -> Result<(), ModelError> {
        if self.has_solid(solid.id) {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::Solid,
                id: solid.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_solid, solid.id.0);
        self.solid_hex8.push(solid);
        self.touch();
        Ok(())
    }

    /// Inserts a two-node elastic connector with an explicit id.
    pub fn insert_connector(&mut self, connector: Connector) -> Result<(), ModelError> {
        if self.connector(connector.id).is_some() {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::Connector,
                id: connector.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_connector, connector.id.0);
        self.connectors.push(connector);
        self.touch();
        Ok(())
    }

    /// Inserts a rigid master–slave link with an explicit id.
    pub fn insert_rigid_link(&mut self, link: RigidLink) -> Result<(), ModelError> {
        if self.rigid_link(link.id).is_some() {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::Connector,
                id: link.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_rigid_link, link.id.0);
        self.rigid_links.push(link);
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

    /// Inserts a shell pressure load with an explicit id.
    ///
    /// Fails if the id is already used by any other load kind, because all
    /// kinds share one [`LoadId`] namespace.
    pub fn insert_shell_load(&mut self, load: ShellLoad) -> Result<(), ModelError> {
        if self.loads.contains_id(load.id) {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::Load,
                id: load.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_load, load.id.0);
        self.loads.push_shell(load);
        self.touch();
        Ok(())
    }

    /// Inserts a solid body load with an explicit id.
    ///
    /// Fails if the id is already used by any other load kind, because all
    /// kinds share one [`LoadId`] namespace.
    pub fn insert_solid_load(&mut self, load: SolidLoad) -> Result<(), ModelError> {
        if self.loads.contains_id(load.id) {
            return Err(ModelError::DuplicateId {
                entity: EntityKind::Load,
                id: load.id.0,
            });
        }
        observe_id(&mut self.next_ids.next_load, load.id.0);
        self.loads.push_solid(load);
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

    /// Edits a shell in place. Returns `false` if the id does not exist.
    ///
    /// The revision is bumped whenever the shell exists (a no-op closure is
    /// indistinguishable from a real edit). References and geometry are not
    /// re-checked; call [`Model::validate`] after editing.
    pub fn edit_shell(&mut self, id: ShellId, edit: impl FnOnce(&mut Shell)) -> bool {
        let Some(shell) = self.shells.iter_mut().find(|shell| shell.id == id) else {
            return false;
        };
        edit(shell);
        self.touch();
        true
    }

    /// Edits a `Tet4` solid in place. Returns `false` if the id does not
    /// exist.
    ///
    /// The revision is bumped whenever the solid exists (a no-op closure is
    /// indistinguishable from a real edit). References and geometry are not
    /// re-checked; call [`Model::validate`] after editing.
    pub fn edit_solid_tet4(&mut self, id: SolidId, edit: impl FnOnce(&mut SolidTet4)) -> bool {
        let Some(solid) = self.solid_tet4.iter_mut().find(|solid| solid.id == id) else {
            return false;
        };
        edit(solid);
        self.touch();
        true
    }

    /// Edits a `Hex8` solid in place. Returns `false` if the id does not
    /// exist.
    ///
    /// The revision is bumped whenever the solid exists (a no-op closure is
    /// indistinguishable from a real edit). References and geometry are not
    /// re-checked; call [`Model::validate`] after editing.
    pub fn edit_solid_hex8(&mut self, id: SolidId, edit: impl FnOnce(&mut SolidHex8)) -> bool {
        let Some(solid) = self.solid_hex8.iter_mut().find(|solid| solid.id == id) else {
            return false;
        };
        edit(solid);
        self.touch();
        true
    }

    /// Edits a connector in place. Returns `false` if the id does not exist.
    ///
    /// The revision is bumped whenever the connector exists (a no-op closure is
    /// indistinguishable from a real edit). References and stiffness are not
    /// re-checked; call [`Model::validate`] after editing.
    pub fn edit_connector(&mut self, id: ConnectorId, edit: impl FnOnce(&mut Connector)) -> bool {
        let Some(connector) = self
            .connectors
            .iter_mut()
            .find(|connector| connector.id == id)
        else {
            return false;
        };
        edit(connector);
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

    /// Edits a shell pressure load in place. Returns `false` if the id does not
    /// exist.
    ///
    /// The revision is bumped whenever the load exists. References and
    /// magnitudes are not re-checked; call [`Model::validate`] after editing.
    pub fn edit_shell_load(&mut self, id: LoadId, edit: impl FnOnce(&mut ShellLoad)) -> bool {
        if !self.loads.edit_shell(id, edit) {
            return false;
        }
        self.touch();
        true
    }

    /// Edits a solid body load in place. Returns `false` if the id does not
    /// exist.
    ///
    /// The revision is bumped whenever the load exists. References and
    /// magnitudes are not re-checked; call [`Model::validate`] after editing.
    pub fn edit_solid_load(&mut self, id: LoadId, edit: impl FnOnce(&mut SolidLoad)) -> bool {
        if !self.loads.edit_solid(id, edit) {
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

    /// Removes a node, its nodal loads, its support (including every grounded
    /// spring), every member, connector and shell incident to it, every solid
    /// element that references it, the removed members' loads, the removed
    /// shells' pressure loads and the removed solids' body loads.
    ///
    /// The revision is bumped once, regardless of how many entities cascade.
    /// The node's grounded-spring ids are retired: later springs get fresh
    /// ids from `next_spring`.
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
        let removed_shells: Vec<ShellId> = self
            .shells
            .iter()
            .filter(|shell| shell.nodes.contains(&id))
            .map(|shell| shell.id)
            .collect();
        let removed_solids: Vec<SolidId> = self
            .solid_tet4
            .iter()
            .filter(|solid| solid.nodes.contains(&id))
            .map(|solid| solid.id)
            .chain(
                self.solid_hex8
                    .iter()
                    .filter(|solid| solid.nodes.contains(&id))
                    .map(|solid| solid.id),
            )
            .collect();
        self.nodes.remove(index);
        self.members
            .retain(|member| member.start != id && member.end != id);
        self.shells.retain(|shell| !shell.nodes.contains(&id));
        self.solid_tet4.retain(|solid| !solid.nodes.contains(&id));
        self.solid_hex8.retain(|solid| !solid.nodes.contains(&id));
        self.connectors
            .retain(|connector| connector.start != id && connector.end != id);
        self.loads.remove_nodal_on_node(id);
        self.prune_member_loads(&removed_members);
        self.prune_shell_loads(&removed_shells);
        self.prune_solid_loads(&removed_solids);
        self.touch();
        true
    }

    /// Removes a material, every member that references it (and those members'
    /// loads), every shell that references it (and those shells' pressure
    /// loads), and every solid element that references it (and those solids'
    /// body loads).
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
        let removed_shells: Vec<ShellId> = self
            .shells
            .iter()
            .filter(|shell| shell.material == id)
            .map(|shell| shell.id)
            .collect();
        let removed_solids: Vec<SolidId> = self
            .solid_tet4
            .iter()
            .filter(|solid| solid.material == id)
            .map(|solid| solid.id)
            .chain(
                self.solid_hex8
                    .iter()
                    .filter(|solid| solid.material == id)
                    .map(|solid| solid.id),
            )
            .collect();
        self.materials.remove(index);
        self.members.retain(|member| member.material != id);
        self.shells.retain(|shell| shell.material != id);
        self.solid_tet4.retain(|solid| solid.material != id);
        self.solid_hex8.retain(|solid| solid.material != id);
        self.prune_member_loads(&removed_members);
        self.prune_shell_loads(&removed_shells);
        self.prune_solid_loads(&removed_solids);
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

    /// Removes a shell and its pressure loads.
    ///
    /// Returns `false` if the id does not exist (and does not bump the
    /// revision).  The shell id is retired permanently.
    pub fn remove_shell(&mut self, id: ShellId) -> bool {
        let Some(index) = self.shells.iter().position(|shell| shell.id == id) else {
            return false;
        };
        self.shells.remove(index);
        self.prune_shell_loads(&[id]);
        self.touch();
        true
    }

    /// Removes a `Tet4` solid and its body loads.
    ///
    /// Returns `false` if the id does not exist (and does not bump the
    /// revision).  The solid id is retired permanently.
    pub fn remove_solid_tet4(&mut self, id: SolidId) -> bool {
        let Some(index) = self.solid_tet4.iter().position(|solid| solid.id == id) else {
            return false;
        };
        self.solid_tet4.remove(index);
        self.prune_solid_loads(&[id]);
        self.touch();
        true
    }

    /// Removes a `Hex8` solid and its body loads.
    ///
    /// Returns `false` if the id does not exist (and does not bump the
    /// revision).  The solid id is retired permanently.
    pub fn remove_solid_hex8(&mut self, id: SolidId) -> bool {
        let Some(index) = self.solid_hex8.iter().position(|solid| solid.id == id) else {
            return false;
        };
        self.solid_hex8.remove(index);
        self.prune_solid_loads(&[id]);
        self.touch();
        true
    }

    /// Removes a two-node connector. Nothing else references it, so nothing
    /// cascades. Returns `false` if the id does not exist (and does not bump
    /// the revision).
    pub fn remove_connector(&mut self, id: ConnectorId) -> bool {
        let Some(index) = self
            .connectors
            .iter()
            .position(|connector| connector.id == id)
        else {
            return false;
        };
        self.connectors.remove(index);
        self.touch();
        true
    }

    /// Removes a load case, its nodal, member, shell and solid loads, and its
    /// references from every combination (linear `terms` and envelope
    /// [`EnvelopeSource::Case`]s).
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
            combination
                .envelope_sources
                .retain(|source| !matches!(source, EnvelopeSource::Case(case) if *case == id));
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

    /// Removes a shell pressure load. Returns `false` if the id does not exist.
    pub fn remove_shell_load(&mut self, id: LoadId) -> bool {
        if !self.loads.remove_shell(id) {
            return false;
        }
        self.touch();
        true
    }

    /// Removes a solid body load. Returns `false` if the id does not exist.
    pub fn remove_solid_load(&mut self, id: LoadId) -> bool {
        if !self.loads.remove_solid(id) {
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

    /// Drops pressure loads attached to the removed shells (cascade helper).
    fn prune_shell_loads(&mut self, removed: &[ShellId]) {
        if removed.is_empty() {
            return;
        }
        self.loads
            .retain_shell_loads(|load| !removed.contains(&load.shell));
    }

    /// Drops body loads attached to the removed solids (cascade helper).
    fn prune_solid_loads(&mut self, removed: &[SolidId]) {
        if removed.is_empty() {
            return;
        }
        self.loads
            .retain_solid_loads(|load| !removed.contains(&load.solid));
    }
}
