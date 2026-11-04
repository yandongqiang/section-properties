//! Stable, strongly typed entity identifiers.
//!
//! Identifiers are opaque `u64` newtypes. They are allocated by [`crate::Model`]
//! from monotonic counters, are never reused after an entity is removed, and are
//! serialised transparently (a node with id 7 is `"id": 7`, not `"id": {"0": 7}`).

use serde::{Deserialize, Serialize};
use std::fmt;

macro_rules! define_id {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(
            Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
        )]
        #[serde(transparent)]
        pub struct $name(pub u64);

        impl $name {
            #[doc = concat!("Creates a `", stringify!($name), "` from a raw value.")]
            pub const fn new(value: u64) -> Self {
                Self(value)
            }

            #[doc = concat!("Returns the raw value of this `", stringify!($name), "`.")]
            pub const fn get(self) -> u64 {
                self.0
            }
        }

        impl fmt::Display for $name {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                self.0.fmt(f)
            }
        }

        impl From<u64> for $name {
            fn from(value: u64) -> Self {
                Self(value)
            }
        }

        impl From<$name> for u64 {
            fn from(value: $name) -> Self {
                value.0
            }
        }
    };
}

define_id!(NodeId, "Identifier of a [`crate::Node`].");
define_id!(MemberId, "Identifier of a [`crate::Member`].");
define_id!(
    ConnectorId,
    "Identifier of a [`crate::Connector`] (a two-node elastic link)."
);
define_id!(SectionId, "Identifier of a [`crate::Section`].");
define_id!(MaterialId, "Identifier of a [`crate::Material`].");
define_id!(
    ShellId,
    "Identifier of a [`crate::Shell`] (a flat four-node shell element). Ids \
     come from their own `next_shell` counter and are never reused."
);
define_id!(
    SolidId,
    "Identifier of a solid continuum element ([`crate::SolidTet4`] or \
     [`crate::SolidHex8`]). Ids come from their own `next_solid` counter and \
     are never reused; the two element kinds share one id space."
);
define_id!(StoryId, "Identifier of a [`crate::Story`].");
define_id!(LoadCaseId, "Identifier of a [`crate::LoadCase`].");
define_id!(
    LoadCombinationId,
    "Identifier of a [`crate::LoadCombination`]."
);
define_id!(
    LoadId,
    "Identifier of a nodal, member, shell or solid load. The id space is \
     shared by all load kinds, so a `LoadId` is unique across \
     [`crate::NodalLoad`], [`crate::MemberLoad`], [`crate::ShellLoad`] and \
     [`crate::SolidLoad`]."
);
define_id!(
    SpringId,
    "Identifier of a grounded [`crate::NodeSpring`] on a [`crate::NodeSupport`]. \
     Ids come from their own `next_spring` counter and are unique across the \
     whole model, not just within one node."
);
define_id!(
    ConstructionStageId,
    "Identifier of a [`crate::ConstructionStage`] in a staged-construction \
     analysis."
);
