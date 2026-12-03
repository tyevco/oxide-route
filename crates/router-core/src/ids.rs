//! Generational arena keys for every board entity.

use serde::{Deserialize, Serialize};

slotmap::new_key_type! {
    /// A net.
    pub struct NetId;
    /// A net class (layer-aware design rules).
    pub struct NetClassId;
    /// A padstack definition.
    pub struct PadstackId;
    /// A footprint (Specctra "image") definition.
    pub struct FootprintId;
    /// A placed component.
    pub struct ComponentId;
    /// A placed pad (component pin instance).
    pub struct PadId;
    /// A track segment.
    pub struct TrackId;
    /// A via.
    pub struct ViaId;
    /// A keepout region.
    pub struct KeepoutId;
    /// A copper zone (pour / plane area).
    pub struct ZoneId;
    /// A coupled differential pair.
    pub struct DiffPairId;
}

/// A reference to any item stored in the spatial index.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum ItemRef {
    /// A component pad.
    Pad(PadId),
    /// A track segment.
    Track(TrackId),
    /// A via.
    Via(ViaId),
    /// A keepout region.
    Keepout(KeepoutId),
}

impl ItemRef {
    /// Short human-readable kind name.
    pub fn kind_name(&self) -> &'static str {
        match self {
            ItemRef::Pad(_) => "pad",
            ItemRef::Track(_) => "track",
            ItemRef::Via(_) => "via",
            ItemRef::Keepout(_) => "keepout",
        }
    }

    /// `true` for electrically conductive items (everything except keepouts).
    #[inline]
    pub fn is_copper(&self) -> bool {
        !matches!(self, ItemRef::Keepout(_))
    }
}
