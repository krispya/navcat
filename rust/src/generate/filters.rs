use super::common::{MAX_HEIGHT, NULL_AREA};
use super::heightfield::SpanColumns;

/// Makes spans walkable when there is a walkable span within `walkable_climb` just below, so that agents can step over
/// curbs and low obstacles.
pub fn filter_low_hanging_walkable_obstacles(columns: &mut SpanColumns, walkable_climb: i32) {
    // The state of the span below before any change, so that marks don't move up a stack of obstacles. `NULL_AREA` for
    // the first span of a column.
    let mut area_below = NULL_AREA;
    let mut floor_below = 0;
    for ((area, &floor), &ceiling) in columns.areas.iter_mut().zip(&columns.maxs).zip(&columns.ceilings) {
        let original = *area;
        let floor = floor as i32;
        let is_obstacle = original == NULL_AREA && area_below != NULL_AREA && floor - floor_below <= walkable_climb;
        *area = if is_obstacle { area_below } else { original };
        // The top span of a column has nothing above it.
        area_below = if ceiling as i32 != MAX_HEIGHT { original } else { NULL_AREA };
        floor_below = floor;
    }
}

/// Makes spans next to a drop higher than `walkable_climb` unwalkable.
pub fn filter_ledge_spans(columns: &mut SpanColumns, walkable_height: i32, walkable_climb: i32) {
    let (w, h) = (columns.width, columns.height);
    let SpanColumns { starts, mins, maxs, ceilings, areas, .. } = columns;
    for z in 0..h {
        for x in 0..w {
            let column = x + z * w;
            // Next to the edge of the heightfield counts as next to a drop.
            let is_inside = x > 0 && z > 0 && x + 1 < w && z + 1 < h;
            'spans: for i in starts[column] as usize..starts[column + 1] as usize {
                if areas[i] == NULL_AREA {
                    continue;
                }
                if !is_inside {
                    areas[i] = NULL_AREA;
                    continue;
                }
                let floor = maxs[i] as i32;
                let ceiling = ceilings[i] as i32;
                // The lowest ceiling that leaves enough space above this floor.
                let reach = floor + walkable_height;
                // Without enough space above the span there is no way to a neighbour or down.
                if ceiling < reach {
                    continue;
                }

                // The lowest and highest neighbour floors that can be stepped onto.
                let (mut lowest, mut highest) = (floor, floor);
                for other in [column - 1, column + w, column + 1, column - w] {
                    let (first, last) = (starts[other] as usize, starts[other + 1] as usize);
                    // There can be enough space to fall below the lowest span.
                    if first == last || mins[first] as i32 >= reach {
                        areas[i] = NULL_AREA;
                        continue 'spans;
                    }
                    let floors = &maxs[first..last];
                    let ceilings = &ceilings[first..last];
                    // The spans with a ceiling that is too low for this floor, which are most of the ones below it.
                    let skipped = ceilings.iter().take_while(|&&c| (c as i32) < reach).count();

                    for (&other_floor, &other_ceiling) in floors[skipped..].iter().zip(&ceilings[skipped..]) {
                        let other_floor = other_floor as i32;
                        if other_floor <= floor {
                            // There is enough space above both, because the low ceilings are skipped. Only the first
                            // span that is left can be this low.
                            if floor - other_floor > walkable_climb {
                                areas[i] = NULL_AREA;
                                continue 'spans;
                            }
                            lowest = lowest.min(other_floor);
                        } else {
                            // The spans above are even higher.
                            if other_floor - floor > walkable_climb {
                                break;
                            }
                            // There has to be enough space above the higher floor to move between the two.
                            let top = other_floor + walkable_height;
                            if top <= ceiling && top <= other_ceiling as i32 {
                                highest = highest.max(other_floor);
                            }
                        }
                    }
                }
                // Even when the neighbours can be reached, the slope between them can be too steep.
                if highest - lowest > walkable_climb {
                    areas[i] = NULL_AREA;
                }
            }
        }
    }
}

/// Makes spans with less than `walkable_height` of space above them unwalkable.
pub fn filter_walkable_low_height_spans(columns: &mut SpanColumns, walkable_height: i32) {
    for ((area, &floor), &ceiling) in columns.areas.iter_mut().zip(&columns.maxs).zip(&columns.ceilings) {
        *area = if ceiling as i32 - floor as i32 >= walkable_height { *area } else { NULL_AREA };
    }
}
