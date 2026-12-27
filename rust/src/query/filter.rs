use super::nav_mesh::NavMesh;
use super::node::NodeRef;
use crate::math::{Vec3, distance};

/// Decides where a query can go, and what it costs.
pub trait QueryFilter {
    /// Whether the node can be entered.
    #[inline(always)]
    fn passes(&self, nav_mesh: &NavMesh, node_ref: NodeRef) -> bool {
        let _ = (nav_mesh, node_ref);
        true
    }

    /// The cost of moving between two points in the node `current`.
    ///
    /// A path search needs this to be at least the distance to always find the cheapest path.
    #[inline(always)]
    fn cost(
        &self,
        nav_mesh: &NavMesh,
        from: Vec3,
        to: Vec3,
        previous: Option<NodeRef>,
        current: NodeRef,
        next: Option<NodeRef>,
    ) -> f64 {
        let _ = (nav_mesh, previous, current, next);
        distance(from, to)
    }
}

impl<T: QueryFilter + ?Sized> QueryFilter for &T {
    #[inline(always)]
    fn passes(&self, nav_mesh: &NavMesh, node_ref: NodeRef) -> bool {
        (**self).passes(nav_mesh, node_ref)
    }

    #[inline(always)]
    fn cost(
        &self,
        nav_mesh: &NavMesh,
        from: Vec3,
        to: Vec3,
        previous: Option<NodeRef>,
        current: NodeRef,
        next: Option<NodeRef>,
    ) -> f64 {
        (**self).cost(nav_mesh, from, to, previous, current, next)
    }
}

/// Every node can be entered, and the cost is the distance.
#[derive(Clone, Copy, Debug, Default)]
pub struct AnyQueryFilter;

impl QueryFilter for AnyQueryFilter {}

/// Selects nodes by their flags, and the cost is the distance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DefaultQueryFilter {
    /// nodes need at least one of these flags
    pub include_flags: u32,
    /// nodes can't have any of these flags
    pub exclude_flags: u32,
}

impl Default for DefaultQueryFilter {
    fn default() -> Self {
        Self { include_flags: u32::MAX, exclude_flags: 0 }
    }
}

impl QueryFilter for DefaultQueryFilter {
    #[inline(always)]
    fn passes(&self, nav_mesh: &NavMesh, node_ref: NodeRef) -> bool {
        nav_mesh
            .node(node_ref)
            .is_some_and(|node| node.flags & self.include_flags != 0 && node.flags & self.exclude_flags == 0)
    }
}
