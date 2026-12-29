use super::filter::DefaultQueryFilter;
use super::node::{MAX_SEQUENCE, NodeKind, NodeRef};
use super::tile::{NEI_EXTERNAL, NEI_WALL, PortalEdge, Tile};
use crate::hash::IntMap;
use crate::index_pool::IndexPool;
use crate::math::{Vec3, js_round, lerp};

/// `Link::side` of a link inside a tile.
pub const INTERNAL_LINK: u8 = 0xff;

/// A connection from one node to another.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Link {
    pub to: NodeRef,
    /// where a path crosses from one node into the other
    pub(crate) mid_point: Vec3,
    /// The polygon edge that is crossed. For off-mesh connections, 0 at the start of the connection and 1 at the end.
    pub edge: u8,
    /// the side of the tile that is crossed, or [`INTERNAL_LINK`]
    pub side: u8,
    /// the part of the edge that connects to the neighbour, from 0 to 255
    pub bmin: u8,
    pub bmax: u8,
}

impl Link {
    /// Whether the link only covers a part of the polygon edge.
    #[inline(always)]
    pub(crate) fn is_partial(&self) -> bool {
        self.side != INTERNAL_LINK && (self.bmin != 0 || self.bmax != 255)
    }

    /// A link across the edge from `a` to `b` of a polygon, with the part of the edge that it covers.
    fn between_polys(to: NodeRef, edge: u8, side: u8, bmin: u8, bmax: u8, (a, b): (Vec3, Vec3)) -> (Self, Portal) {
        let mut link = Self { to, mid_point: [0.0; 3], edge, side, bmin, bmax };
        let (mut left, mut right) = (a, b);
        if link.is_partial() {
            let s = 1.0 / 255.0;
            left = lerp(a, b, bmin as f64 * s);
            right = lerp(a, b, bmax as f64 * s);
        }
        link.mid_point = std::array::from_fn(|i| (left[i] + right[i]) * 0.5);
        (link, Portal { left, right })
    }
}

/// Where a link can be crossed: the ends of the part of the polygon edge that it covers. For the links of an off-mesh
/// connection, both are its end point.
///
/// These are next to the links instead of in them, because a path search only needs the middle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Portal {
    pub left: Vec3,
    pub right: Vec3,
}

const NONE: u32 = u32::MAX;

/// A polygon or off-mesh connection in the graph that paths are searched in.
#[derive(Clone, Debug)]
pub struct Node {
    pub node_ref: NodeRef,
    pub links: Vec<Link>,
    /// the portal of each link
    pub(crate) portals: Vec<Portal>,
    /// used by query filters
    pub flags: u32,
    /// used by query filters
    pub area: u8,
    /// the tile for a polygon, or the id of an off-mesh connection
    owner: u32,
    pub(crate) poly: u32,
}

impl Node {
    const UNUSED: Self = Self {
        node_ref: NodeRef::INVALID,
        links: Vec::new(),
        portals: Vec::new(),
        flags: 0,
        area: 0,
        owner: NONE,
        poly: NONE,
    };

    #[inline]
    fn add_link(&mut self, (link, portal): (Link, Portal)) {
        self.links.push(link);
        self.portals.push(portal);
    }

    /// The links with their portals.
    #[inline(always)]
    pub(crate) fn links_with_portals(&self) -> impl Iterator<Item = (&Link, &Portal)> {
        self.links.iter().zip(&self.portals)
    }
}

/// Removes the links that `keep` returns `false` for, and their portals.
fn retain_links(links: &mut Vec<Link>, portals: &mut Vec<Portal>, mut keep: impl FnMut(&Link) -> bool) {
    let mut kept = 0;
    for i in 0..links.len() {
        if keep(&links[i]) {
            links[kept] = links[i];
            portals[kept] = portals[i];
            kept += 1;
        }
    }
    links.truncate(kept);
    portals.truncate(kept);
}

/// A shortcut that isn't on the surface of the nav mesh, such as a jump, a ladder or a teleporter.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OffMeshConnection {
    pub start: Vec3,
    pub end: Vec3,
    /// how far the end points can be from the nav mesh
    pub radius: f64,
    /// whether agents can also go from the end to the start
    pub bidirectional: bool,
    pub flags: u32,
    pub area: u8,
}

/// The nodes an off-mesh connection is attached to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OffMeshAttachment {
    pub node: NodeRef,
    pub start_poly: NodeRef,
    pub end_poly: NodeRef,
}

#[derive(Clone, Debug)]
struct OffMeshEntry {
    connection: OffMeshConnection,
    sequence: u32,
    attachment: Option<OffMeshAttachment>,
}

/// A navigation mesh made of tiles of convex polygons.
#[derive(Clone, Debug)]
pub struct NavMesh {
    origin: Vec3,
    tile_width: f64,
    tile_height: f64,
    pub(crate) tiled_build: Option<Box<crate::blocks::TiledBuild>>,

    pub(super) nodes: Vec<Node>,
    node_indices: IndexPool,

    /// indexed by tile id
    tiles: Vec<Option<Tile>>,
    tile_ids: IndexPool,
    /// the tiles at each position
    columns: IntMap<(i32, i32), Vec<u32>>,
    /// contains every position that has a tile: `[min_x, min_y, max_x, max_y]`
    column_bounds: [i32; 4],
    tile_sequences: IntMap<(i32, i32, i32), u32>,
    /// An update can reuse a node index from a different tile, even after the entire grid changes.
    pub(crate) next_tile_sequence: u32,

    /// indexed by off-mesh connection id
    off_mesh_connections: Vec<Option<OffMeshEntry>>,
    off_mesh_ids: IndexPool,
    off_mesh_sequence: u32,
}

impl NavMesh {
    /// Creates an empty nav mesh. Tile (0, 0) starts at `origin`, and tiles are `tile_width` along x and
    /// `tile_height` along z.
    pub fn new(origin: Vec3, tile_width: f64, tile_height: f64) -> Self {
        Self {
            origin,
            tile_width,
            tile_height,
            tiled_build: None,
            nodes: Vec::new(),
            node_indices: IndexPool::default(),
            tiles: Vec::new(),
            tile_ids: IndexPool::default(),
            columns: IntMap::default(),
            column_bounds: [i32::MAX, i32::MAX, i32::MIN, i32::MIN],
            tile_sequences: IntMap::default(),
            next_tile_sequence: 0,
            off_mesh_connections: Vec::new(),
            off_mesh_ids: IndexPool::default(),
            off_mesh_sequence: 0,
        }
    }

    // --- nodes ---

    /// One more than the largest index of a node.
    #[inline]
    pub fn node_capacity(&self) -> usize {
        self.nodes.len()
    }

    /// The node at an index, if it is in use.
    #[inline]
    pub fn node_at(&self, index: usize) -> Option<&Node> {
        self.nodes.get(index).filter(|node| node.owner != NONE)
    }

    /// The node at the index of `node_ref`. This doesn't check whether the reference is out of date, see
    /// [`NavMesh::is_valid`].
    #[inline(always)]
    pub fn node(&self, node_ref: NodeRef) -> Option<&Node> {
        self.nodes.get(node_ref.index())
    }

    pub fn nodes(&self) -> impl Iterator<Item = &Node> {
        self.nodes.iter().filter(|node| node.owner != NONE)
    }

    /// Changes the flags of a node. Returns whether the node exists.
    pub fn set_flags(&mut self, node_ref: NodeRef, flags: u32) -> bool {
        self.is_valid(node_ref) && {
            self.nodes[node_ref.index()].flags = flags;
            true
        }
    }

    /// Changes the area of a node. Returns whether the node exists.
    pub fn set_area(&mut self, node_ref: NodeRef, area: u8) -> bool {
        self.is_valid(node_ref) && {
            self.nodes[node_ref.index()].area = area;
            true
        }
    }

    /// Whether the reference is to a node that is still part of the nav mesh.
    pub fn is_valid(&self, node_ref: NodeRef) -> bool {
        match node_ref.kind() {
            NodeKind::Poly => self.poly(node_ref).is_some_and(|(tile, _)| tile.sequence == node_ref.sequence()),
            NodeKind::OffMeshConnection => self
                .off_mesh_entry(node_ref)
                .is_some_and(|(id, entry)| entry.sequence == node_ref.sequence() && self.is_connected(id)),
        }
    }

    /// The tile and the index of the polygon in it, or `None` when the reference isn't to a polygon.
    #[inline(always)]
    pub fn poly(&self, node_ref: NodeRef) -> Option<(&Tile, usize)> {
        if !node_ref.is_poly() {
            return None;
        }
        let node = self.nodes.get(node_ref.index())?;
        let tile = self.tiles.get(node.owner as usize)?.as_ref()?;
        ((node.poly as usize) < tile.poly_count()).then_some((tile, node.poly as usize))
    }

    /// The first link from one node to another.
    #[inline]
    pub(crate) fn link(&self, from: NodeRef, to: NodeRef) -> Option<&Link> {
        self.node(from)?.links.iter().find(|link| link.to == to)
    }

    /// The first link from one node to another, and its portal.
    #[inline]
    pub(crate) fn link_with_portal(&self, from: NodeRef, to: NodeRef) -> Option<(&Link, &Portal)> {
        self.node(from)?.links_with_portals().find(|(link, _)| link.to == to)
    }

    fn allocate_node(&mut self, kind: NodeKind, sequence: u32) -> &mut Node {
        let index = self.node_indices.request();
        if index as usize == self.nodes.len() {
            self.nodes.push(Node::UNUSED);
        }
        let node = &mut self.nodes[index as usize];
        node.node_ref = NodeRef::new(kind, index, sequence);
        node
    }

    fn release_node(&mut self, index: u32) {
        self.nodes[index as usize] = Node::UNUSED;
        self.node_indices.release(index);
    }

    // --- tiles ---

    /// The tiles, ordered by id.
    pub fn tiles(&self) -> impl Iterator<Item = &Tile> {
        self.tiles.iter().flatten()
    }

    pub fn tile_at(&self, x: i32, y: i32, layer: i32) -> Option<&Tile> {
        self.tiles_at(x, y).find(|tile| tile.layer == layer)
    }

    /// The tiles of every layer at a position.
    #[inline]
    pub fn tiles_at(&self, x: i32, y: i32) -> impl Iterator<Item = &Tile> {
        self.columns.get(&(x, y)).into_iter().flatten().filter_map(|&id| self.tiles[id as usize].as_ref())
    }

    /// The node of a polygon of a tile.
    #[inline(always)]
    pub fn tile_node(&self, tile: &Tile, poly: usize) -> &Node {
        &self.nodes[tile.nodes[poly] as usize]
    }

    /// The position in the grid of tiles of a world position. `None` when it isn't finite.
    #[inline]
    pub fn world_to_tile(&self, x: f64, z: f64) -> Option<(i32, i32)> {
        let x = ((x - self.origin[0]) / self.tile_width).floor();
        let y = ((z - self.origin[2]) / self.tile_height).floor();
        (x.is_finite() && y.is_finite()).then_some((x as i32, y as i32))
    }

    /// The tiles at every position that a box in the xz plane touches.
    #[inline]
    pub(crate) fn tiles_in(&self, min: [f64; 2], max: [f64; 2]) -> impl Iterator<Item = &Tile> {
        let [min_x, min_y, max_x, max_y] = self.column_bounds;
        let range = self.world_to_tile(min[0], min[1]).zip(self.world_to_tile(max[0], max[1]));
        let ((x0, y0), (x1, y1)) = range.unwrap_or(((0, 0), (-1, -1)));
        let (y0, y1) = (y0.max(min_y), y1.min(max_y));
        (x0.max(min_x)..=x1.min(max_x)).flat_map(move |x| (y0..=y1).flat_map(move |y| self.tiles_at(x, y)))
    }

    /// Adds a tile, and connects it to its neighbours. Replaces the tile at the same position and layer.
    /// Returns the id of the tile.
    pub fn add_tile(&mut self, tile: Tile) -> u32 {
        let sequence = self.tile_sequences.get(&(tile.x, tile.y, tile.layer)).map_or(0, |s| (s + 1) % MAX_SEQUENCE);
        self.insert_tile(tile, sequence)
    }

    /// Continue the old mesh's sequences when an edit requires replacing the whole grid.
    pub(crate) fn continue_sequences(&mut self, previous: &Self) {
        self.next_tile_sequence = previous.next_tile_sequence;
        self.off_mesh_sequence = previous.off_mesh_sequence;
    }

    /// Every replacement in a generated batch gets the same unused sequence, regardless of its position.
    pub(crate) fn insert_tile(&mut self, mut tile: Tile, sequence: u32) -> u32 {
        let (x, y) = (tile.x, tile.y);
        self.remove_tile(x, y, tile.layer);
        self.tile_sequences.insert((x, y, tile.layer), sequence);
        if sequence == self.next_tile_sequence {
            self.next_tile_sequence = (sequence + 1) % MAX_SEQUENCE;
        }
        let id = self.tile_ids.request();
        tile.id = id;
        tile.sequence = sequence;
        tile.nodes.clear();
        tile.nodes.reserve(tile.poly_count());
        for poly in 0..tile.poly_count() {
            let node = self.allocate_node(NodeKind::Poly, tile.sequence);
            node.area = tile.area(poly);
            node.flags = tile.flags(poly);
            node.owner = id;
            node.poly = poly as u32;
            tile.nodes.push(node.node_ref.index() as u32);
        }
        tile.resolve_nodes(|node| self.nodes[node as usize].node_ref);
        self.connect_internal_links(&tile);

        if id as usize == self.tiles.len() {
            self.tiles.push(None);
        }
        self.tiles[id as usize] = Some(tile);
        let b = self.column_bounds;
        self.column_bounds = [b[0].min(x), b[1].min(y), b[2].max(x), b[3].max(y)];

        // Connect with the other layers at the same position, then with the neighbours.
        let column = self.columns.entry((x, y)).or_default();
        let others = column.clone();
        column.push(id);
        for other in others {
            self.connect_tiles(other, id, None);
            self.connect_tiles(id, other, None);
        }
        for side in SIDES {
            for other in self.neighbour_tiles(x, y, side) {
                self.connect_tiles(id, other, Some(side));
                self.connect_tiles(other, id, Some(opposite(side)));
            }
        }

        self.update_off_mesh_connections();
        id
    }

    /// Removes and returns a tile.
    pub fn remove_tile(&mut self, x: i32, y: i32, layer: i32) -> Option<Tile> {
        let id = self.tile_at(x, y, layer)?.id;
        let column = self.columns.get_mut(&(x, y))?;
        column.retain(|&other| other != id);
        let mut connected = column.clone();
        if column.is_empty() {
            self.columns.remove(&(x, y));
        }
        for side in SIDES {
            connected.extend(self.neighbour_tiles(x, y, side));
        }

        // Only polygons on the side of a tile have links to other tiles.
        for other in connected {
            let Some(other) = &self.tiles[other as usize] else { continue };
            for portal in &other.portal_edges {
                let index = other.nodes[portal.poly as usize] as usize;
                let mut links = std::mem::take(&mut self.nodes[index].links);
                let mut portals = std::mem::take(&mut self.nodes[index].portals);
                retain_links(&mut links, &mut portals, |link| {
                    !link.to.is_poly() || self.nodes[link.to.index()].owner != id
                });
                self.nodes[index].links = links;
                self.nodes[index].portals = portals;
            }
        }

        let mut tile = self.tiles[id as usize].take()?;
        for node in tile.take_nodes() {
            self.release_node(node);
        }
        self.tile_ids.release(id);

        self.update_off_mesh_connections();
        Some(tile)
    }

    fn neighbour_tiles(&self, x: i32, y: i32, side: u8) -> Vec<u32> {
        let (dx, dy) = match side {
            0 => (1, 0),
            2 => (0, 1),
            4 => (-1, 0),
            _ => (0, -1),
        };
        self.columns.get(&(x + dx, y + dy)).cloned().unwrap_or_default()
    }

    /// Connects the polygons inside a tile.
    fn connect_internal_links(&mut self, tile: &Tile) {
        for poly in 0..tile.poly_count() {
            let neighbours = tile.neighbours(poly);
            let mut links = Vec::with_capacity(neighbours.len());
            let mut portals = Vec::with_capacity(neighbours.len());
            for (edge, &to) in neighbours.iter().enumerate() {
                if to != NEI_WALL && to != NEI_EXTERNAL {
                    let (link, portal) =
                        Link::between_polys(to, edge as u8, INTERNAL_LINK, 0, 0, tile.edge(poly, edge));
                    links.push(link);
                    portals.push(portal);
                }
            }
            let node = &mut self.nodes[tile.nodes[poly] as usize];
            node.links = links;
            node.portals = portals;
        }
    }

    /// Adds links from one tile to another, across edges on `side` or any side.
    fn connect_tiles(&mut self, from: u32, to: u32, side: Option<u8>) {
        let (Some(from), Some(to)) = (&self.tiles[from as usize], &self.tiles[to as usize]) else { return };
        for portal in &from.portal_edges {
            if side.is_some_and(|side| side != portal.side) {
                continue;
            }
            let PortalEdge { a, b, slab, .. } = *portal;
            let axis = PortalEdge::axis(portal.side);
            let mut connected = NONE;
            for target in &to.portal_edges {
                if target.side != opposite(portal.side) || target.poly == connected {
                    continue;
                }
                let target_slab = &target.slab;
                if (portal.across - target.across).abs() > 0.01 || !slab.overlaps(target_slab, 0.01, to.walkable_climb)
                {
                    continue;
                }
                connected = target.poly;

                let along = |u: f64| (u - a[axis]) / (b[axis] - a[axis]);
                let t0 = along(slab.min[0].max(target_slab.min[0]));
                let t1 = along(slab.max[0].min(target_slab.max[0]));
                let quantize = |t: f64| js_round(t.clamp(0.0, 1.0) * 255.0) as u8;
                let link = Link::between_polys(
                    self.nodes[to.nodes[target.poly as usize] as usize].node_ref,
                    portal.edge,
                    portal.side,
                    quantize(t0.min(t1)),
                    quantize(t0.max(t1)),
                    (a, b),
                );
                self.nodes[from.nodes[portal.poly as usize] as usize].add_link(link);
            }
        }
    }

    // --- off-mesh connections ---

    /// Adds an off-mesh connection and returns its id. It is attached to the nav mesh when there are polygons near
    /// both ends, now or after adding tiles later.
    pub fn add_off_mesh_connection(&mut self, connection: OffMeshConnection) -> u32 {
        let id = self.off_mesh_ids.request();
        let sequence = self.off_mesh_sequence;
        self.off_mesh_sequence = (sequence + 1) % MAX_SEQUENCE;
        if id as usize == self.off_mesh_connections.len() {
            self.off_mesh_connections.push(None);
        }
        self.off_mesh_connections[id as usize] = Some(OffMeshEntry { connection, sequence, attachment: None });
        self.attach(id);
        id
    }

    /// Changes an off-mesh connection. Returns whether it is attached to the nav mesh.
    pub fn update_off_mesh_connection(&mut self, id: u32, connection: OffMeshConnection) -> bool {
        self.detach(id);
        let Some(Some(entry)) = self.off_mesh_connections.get_mut(id as usize) else { return false };
        entry.connection = connection;
        self.attach(id)
    }

    /// Removes and returns an off-mesh connection.
    pub fn remove_off_mesh_connection(&mut self, id: u32) -> Option<OffMeshConnection> {
        self.off_mesh_connection(id)?;
        self.detach(id);
        self.off_mesh_ids.release(id);
        self.off_mesh_connections[id as usize].take().map(|entry| entry.connection)
    }

    pub fn off_mesh_connection(&self, id: u32) -> Option<&OffMeshConnection> {
        self.off_mesh_connections.get(id as usize)?.as_ref().map(|entry| &entry.connection)
    }

    /// The id of the off-mesh connection that a node stands for.
    pub fn off_mesh_connection_id(&self, node_ref: NodeRef) -> Option<u32> {
        self.off_mesh_entry(node_ref).map(|(id, _)| id)
    }

    /// What an off-mesh connection is attached to, if it is.
    pub fn off_mesh_attachment(&self, id: u32) -> Option<&OffMeshAttachment> {
        self.off_mesh_connections.get(id as usize)?.as_ref()?.attachment.as_ref()
    }

    /// Whether an off-mesh connection is attached to polygons at both ends.
    pub fn is_connected(&self, id: u32) -> bool {
        self.off_mesh_attachment(id).is_some_and(|a| self.is_valid(a.start_poly) && self.is_valid(a.end_poly))
    }

    #[inline]
    fn off_mesh_entry(&self, node_ref: NodeRef) -> Option<(u32, &OffMeshEntry)> {
        if node_ref.is_poly() {
            return None;
        }
        let id = self.nodes.get(node_ref.index())?.owner;
        Some((id, self.off_mesh_connections.get(id as usize)?.as_ref()?))
    }

    /// The end points of an off-mesh connection when entering it from `from`, and the polygon it leads to.
    pub(crate) fn off_mesh_crossing(&self, from: NodeRef, connection: NodeRef) -> Option<(Vec3, Vec3, NodeRef)> {
        let (_, OffMeshEntry { connection: c, attachment, .. }) = self.off_mesh_entry(connection)?;
        let attachment = attachment.as_ref()?;
        let from_start = self.link(from, connection).is_none_or(|link| link.edge == 0);
        Some(if from_start { (c.start, c.end, attachment.end_poly) } else { (c.end, c.start, attachment.start_poly) })
    }

    fn update_off_mesh_connections(&mut self) {
        for id in 0..self.off_mesh_connections.len() as u32 {
            if self.off_mesh_connections[id as usize].is_some() && !self.is_connected(id) {
                self.detach(id);
                self.attach(id);
            }
        }
    }

    fn attach(&mut self, id: u32) -> bool {
        let Some(Some(OffMeshEntry { connection, sequence, .. })) = self.off_mesh_connections.get(id as usize) else {
            return false;
        };
        let (connection, sequence) = (*connection, *sequence);
        let nearest = |p: Vec3| self.find_nearest_poly(p, [connection.radius; 3], &DefaultQueryFilter::default());
        let (Some(start), Some(end)) = (nearest(connection.start), nearest(connection.end)) else { return false };
        let (start_poly, end_poly) = (start.node_ref, end.node_ref);

        let node = self.allocate_node(NodeKind::OffMeshConnection, sequence);
        node.area = connection.area;
        node.flags = connection.flags;
        node.owner = id;
        let node = node.node_ref;

        let mut link = |from: NodeRef, to: NodeRef, edge: u8| {
            let mid_point = if edge == 0 { connection.start } else { connection.end };
            let portal = Portal { left: mid_point, right: mid_point };
            self.nodes[from.index()].add_link((Link { to, mid_point, edge, side: 0, bmin: 0, bmax: 0 }, portal));
        };
        link(start_poly, node, 0);
        link(node, end_poly, 1);
        if connection.bidirectional {
            link(end_poly, node, 1);
            link(node, start_poly, 0);
        }

        if let Some(entry) = &mut self.off_mesh_connections[id as usize] {
            entry.attachment = Some(OffMeshAttachment { node, start_poly, end_poly });
        }
        true
    }

    fn detach(&mut self, id: u32) {
        let Some(Some(entry)) = self.off_mesh_connections.get_mut(id as usize) else { return };
        let Some(OffMeshAttachment { node, start_poly, end_poly }) = entry.attachment.take() else { return };
        for poly in [start_poly, end_poly] {
            let Node { links, portals, .. } = &mut self.nodes[poly.index()];
            retain_links(links, portals, |link| link.to != node);
        }
        self.release_node(node.index() as u32);
    }
}

/// The sides of a tile that can have neighbours: +x, +z, -x, -z.
const SIDES: [u8; 4] = [0, 2, 4, 6];

fn opposite(side: u8) -> u8 {
    (side + 4) & 0x7
}
