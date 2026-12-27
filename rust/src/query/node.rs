/// What a nav mesh node stands for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum NodeKind {
    /// a polygon on the surface of the nav mesh
    Poly,
    OffMeshConnection,
}

const SEQUENCE_BITS: u32 = 20;
pub(crate) const MAX_SEQUENCE: u32 = (1 << SEQUENCE_BITS) - 1;

/// Identifies a node of a nav mesh. The sequence number tells apart nodes that used the same index over time, so a
/// stored reference can be checked with [`NavMesh::is_valid`](super::NavMesh::is_valid).
///
/// Bit 0 is the kind, bits 1-31 the node index, and bits 32-51 the sequence number.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct NodeRef(u64);

impl NodeRef {
    pub(crate) const INVALID: Self = Self(u64::MAX);

    #[inline(always)]
    pub fn new(kind: NodeKind, index: u32, sequence: u32) -> Self {
        let sequence = (sequence & MAX_SEQUENCE) as u64;
        Self(kind as u64 | ((index & 0x7fff_ffff) as u64) << 1 | sequence << 32)
    }

    #[inline(always)]
    pub fn kind(self) -> NodeKind {
        if self.0 & 1 == 0 { NodeKind::Poly } else { NodeKind::OffMeshConnection }
    }

    #[inline(always)]
    pub fn is_poly(self) -> bool {
        self.0 & 1 == 0
    }

    #[inline(always)]
    pub fn index(self) -> usize {
        (self.0 as u32 >> 1) as usize
    }

    #[inline(always)]
    pub fn sequence(self) -> u32 {
        (self.0 >> 32) as u32
    }

    /// The same number the TypeScript implementation uses.
    #[inline(always)]
    pub fn to_bits(self) -> u64 {
        self.0
    }

    #[inline(always)]
    pub const fn from_bits(bits: u64) -> Self {
        Self(bits)
    }
}

impl std::fmt::Debug for NodeRef {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{:?}({}, sequence {})", self.kind(), self.index(), self.sequence())
    }
}
