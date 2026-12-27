use crate::geometry::distance_pt_seg_sqr_2d;
use crate::math::Vec3;
use crate::query::{NavMesh, NavMeshQuery, NodeRef, QueryFilter, WallSegment};

const MAX_SEGMENTS: usize = 8;
const MAX_POLYS: usize = 16;

/// The walls around an agent.
#[derive(Clone, Debug, Default)]
pub struct LocalBoundary {
    center: Vec3,
    /// squared distance and wall, nearest first
    segments: Vec<(f64, WallSegment)>,
    polys: Vec<NodeRef>,
}

impl LocalBoundary {
    /// The nearest walls, nearest first.
    pub fn segments(&self) -> impl ExactSizeIterator<Item = &WallSegment> {
        self.segments.iter().map(|(_, segment)| segment)
    }

    /// The polygons whose walls were considered.
    pub fn polys(&self) -> &[NodeRef] {
        &self.polys
    }

    /// Where the agent was when the walls were collected.
    pub fn center(&self) -> Vec3 {
        self.center
    }

    /// Forgets the walls.
    pub fn reset(&mut self) {
        self.segments.clear();
        self.polys.clear();
    }

    /// Collects the walls within `range`.
    pub fn update<F: QueryFilter>(
        &mut self,
        query: &mut NavMeshQuery,
        nav_mesh: &NavMesh,
        node_ref: NodeRef,
        position: Vec3,
        range: f64,
        filter: &F,
    ) {
        self.update_with(
            query,
            &mut Vec::new(),
            &mut Vec::with_capacity(8),
            nav_mesh,
            node_ref,
            position,
            range,
            filter,
        );
    }

    /// Like [`update`](Self::update), with lists to work with that can be used again, so that they aren't allocated for
    /// every update: the polygons nearby, and the walls of one of them.
    pub fn update_with<F: QueryFilter>(
        &mut self,
        query: &mut NavMeshQuery,
        nearby: &mut Vec<NodeRef>,
        walls: &mut Vec<WallSegment>,
        nav_mesh: &NavMesh,
        node_ref: NodeRef,
        position: Vec3,
        range: f64,
        filter: &F,
    ) {
        self.reset();
        self.center = position;
        if !query.find_local_neighbourhood_into(nearby, nav_mesh, node_ref, position, range, filter) {
            return;
        }
        self.polys.extend(nearby.iter().copied().take(MAX_POLYS));

        for &node_ref in &self.polys {
            walls.clear();
            nav_mesh.wall_segments_into(node_ref, filter, false, walls);
            for wall in walls.iter() {
                let (distance, _) = distance_pt_seg_sqr_2d(position, wall.start, wall.end);
                if distance > range * range {
                    continue;
                }
                let index = self.segments.iter().position(|other| distance <= other.0).unwrap_or(self.segments.len());
                if index < MAX_SEGMENTS {
                    self.segments.truncate(MAX_SEGMENTS - 1);
                    self.segments.insert(index, (distance, *wall));
                }
            }
        }
    }

    /// Whether the polygons still exist and pass the filter.
    pub fn is_valid<F: QueryFilter>(&self, nav_mesh: &NavMesh, filter: &F) -> bool {
        let is_valid = |&node_ref: &NodeRef| nav_mesh.is_valid(node_ref) && filter.passes(nav_mesh, node_ref);
        !self.polys.is_empty() && self.polys.iter().all(is_valid)
    }
}
