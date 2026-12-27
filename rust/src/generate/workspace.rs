use super::heightfield::Span;

/// The memory that a build works in: the heightfields, and what the steps need next to them.
///
/// Every heightfield owns one, and hands it to the heightfield that is made from it. A build that starts with
/// [`Heightfield::new`](super::Heightfield::new) allocates what it needs. To build without allocating, take the
/// workspace back when a build is done, with `into_workspace` of the last heightfield, and start the next build with
/// [`Heightfield::with_workspace`](super::Heightfield::with_workspace).
#[derive(Clone, Debug, Default)]
pub struct Workspace {
    // The solid spans as linked lists, as in `Heightfield`.
    pub(super) columns: Vec<u32>,
    pub(super) pool: Vec<Span>,

    // The solid spans sorted by column, as in `SpanColumns`.
    pub(super) starts: Vec<u32>,
    pub(super) mins: Vec<u16>,
    pub(super) maxs: Vec<u16>,
    pub(super) ceilings: Vec<u16>,
    pub(super) solid_areas: Vec<u8>,

    // The open spans, as in `CompactHeightfield`.
    pub(super) cells: Vec<u32>,
    pub(super) y: Vec<u16>,
    pub(super) h: Vec<u8>,
    pub(super) regions: Vec<u16>,
    pub(super) areas: Vec<u8>,
    pub(super) distances: Vec<u16>,
    pub(super) neighbours: Vec<[u32; 4]>,

    /// a bit per direction of each open span, for the outlines
    pub(super) edges: Vec<u8>,
    /// a number per open span, for any step to use
    pub(super) scratch: Vec<u16>,
    /// a number per open span, for the partitioning
    pub(super) labels: Vec<u32>,
    /// three lists of open spans, each with space for all of them
    pub(super) queue: Vec<u32>,
    /// pairs of an open span and its new label
    pub(super) changes: Vec<[u32; 2]>,
    pub(super) stack: Vec<u32>,
    /// where the spans of each level of the distance field are in `queue`
    pub(super) level_starts: Vec<u32>,
    pub(super) level_next: Vec<u32>,
    /// a number per region
    pub(super) region_counts: Vec<u32>,
    pub(super) region_starts: Vec<u32>,
    pub(super) region_ids: Vec<u16>,
}

impl Workspace {
    /// A workspace without memory. It gets as much as the builds it is used for need.
    pub fn new() -> Self {
        Self::default()
    }
}

/// Makes `buffer` hold `len` zeros.
pub(super) fn zeroed<T: Clone + Default>(buffer: &mut Vec<T>, len: usize) {
    if buffer.capacity() < len {
        // Memory that is new comes with zeros.
        *buffer = vec![T::default(); len];
    } else {
        buffer.clear();
        buffer.resize(len, T::default());
    }
}

/// Makes `buffer` at least `len` long and returns that part of it, with whatever was left in it. For memory that is
/// written before it is read.
pub(super) fn dirty<T: Clone + Default>(buffer: &mut Vec<T>, len: usize) -> &mut [T] {
    if buffer.len() < len {
        if buffer.capacity() < len {
            *buffer = vec![T::default(); len];
        } else {
            buffer.resize(len, T::default());
        }
    }
    &mut buffer[..len]
}
