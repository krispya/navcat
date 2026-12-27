use crate::query::{NavMesh, NodeRef};

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FloodFill {
    /// the nodes that can be reached, nearest first, including the start and off-mesh connections
    pub reachable: Vec<NodeRef>,
    /// the polygons that can't be reached
    pub unreachable: Vec<NodeRef>,
}

/// Finds everything that can be reached by following links, for removing parts of a nav mesh that agents can't get to.
/// Starts that aren't valid are ignored.
pub fn flood_fill_nav_mesh(nav_mesh: &NavMesh, starts: &[NodeRef]) -> FloodFill {
    let mut visited = vec![false; nav_mesh.node_capacity()];
    let mut reachable = Vec::new();
    for &start in starts {
        if nav_mesh.is_valid(start) && !std::mem::replace(&mut visited[start.index()], true) {
            reachable.push(start);
        }
    }

    // The result doubles as the queue of a breadth-first search.
    let mut current = 0;
    while let Some(&node_ref) = reachable.get(current) {
        current += 1;
        for link in nav_mesh.node(node_ref).map_or(&[][..], |node| &node.links) {
            if !std::mem::replace(&mut visited[link.to.index()], true) {
                reachable.push(link.to);
            }
        }
    }

    let polys =
        nav_mesh.tiles().flat_map(|tile| (0..tile.poly_count()).map(|poly| nav_mesh.tile_node(tile, poly).node_ref));
    let unreachable = polys.filter(|node_ref| !visited[node_ref.index()]).collect();
    FloodFill { reachable, unreachable }
}
