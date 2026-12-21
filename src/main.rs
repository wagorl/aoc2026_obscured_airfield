use std::{
    collections::{HashMap, HashSet, VecDeque},
    convert::TryFrom,
    fs::File,
    io::{self, BufRead, BufReader}
};

type NodeId = usize;
type Graph = HashMap<NodeId, HashSet<NodeId>>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Point {
    x: usize,
    y: usize,
}
impl Point {
    fn as_vector(&self) -> Vector {
        Vector {
            dx: self.x as i128,
            dy: self.y as i128,
        }
    }

    fn vector_to(&self, other: &Point) -> Vector {
        Vector {
            dx: other.x as i128 - self.x as i128,
            dy: other.y as i128 - self.y as i128,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Vector {
    dx: i128,
    dy: i128,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Orientation {
    Identity,
    Rotate90,
    Rotate180,
    Rotate270,
    ReflectX,      // (x, y) -> (x, -y)
    ReflectY,      // (x, y) -> (-x, y)
    SwapAxes,      // (x, y) -> (y, x)
    SwapAndNegate, // (x, y) -> (-y, -x)
}

impl Orientation {
    fn apply(self, v: Vector) -> Vector {
        let Vector { dx: x, dy: y } = v;

        match self {
            Self::Identity      => Vector { dx:  x, dy:  y },
            Self::Rotate90      => Vector { dx: -y, dy:  x },
            Self::Rotate180     => Vector { dx: -x, dy: -y },
            Self::Rotate270     => Vector { dx:  y, dy: -x },
            Self::ReflectX      => Vector { dx:  x, dy: -y },
            Self::ReflectY      => Vector { dx: -x, dy:  y },
            Self::SwapAxes      => Vector { dx:  y, dy:  x },
            Self::SwapAndNegate => Vector { dx: -y, dy: -x },
        }
    }
}

fn add_undirected_edge(graph: &mut Graph, a: NodeId, b: NodeId) {
    graph.entry(a).or_default().insert(b);
    graph.entry(b).or_default().insert(a);
}

fn parse_graph<R: BufRead>(reader: R) -> io::Result<Graph> {
    let mut graph = Graph::new();

    for line in reader.lines() {
        let line = line?;
        let line = line.trim();
        if line.is_empty() {
            continue;
        }

        let (from, neighbors) = line.split_once('-').expect("invalid line");
        let from: NodeId = from.parse().expect("invalid node ID");

        for neighbor in neighbors.split(',').map(str::trim) {
            let neighbor: NodeId = neighbor.parse().expect("invalid neighbor ID");
            add_undirected_edge(&mut graph, from, neighbor);
        }
    }

    Ok(graph)
}

fn find_corners(graph: &Graph) -> HashSet<NodeId> {
    graph
        .iter()
        .filter_map(|(&node, neighbors)| {
            // a corner of a square has only two neighbors
            (neighbors.len() == 2).then_some(node)
        })
        .collect()
}

fn bfs_distances(graph: &Graph, start: NodeId) -> HashMap<NodeId, usize> {
    let mut distances = HashMap::from([(start, 0)]);
    let mut queue = VecDeque::from([start]);

    while let Some(node) = queue.pop_front() {
        let next_distance = distances[&node] + 1;

        if let Some(neighbors) = graph.get(&node) {
            for &neighbor in neighbors {
                if let std::collections::hash_map::Entry::Vacant(entry) =
                    distances.entry(neighbor)
                {
                    entry.insert(next_distance);
                    queue.push_back(neighbor);
                }
            }
        }
    }

    distances
}

fn distances_from_corners(
    graph: &Graph,
) -> HashMap<NodeId, HashMap<NodeId, usize>> {
    find_corners(graph)
        .into_iter()
        .map(|corner| (corner, bfs_distances(graph, corner)))
        .collect()
}

fn find_center(graph: &Graph) -> Option<NodeId> {
    let corner_distances = distances_from_corners(graph);

    if corner_distances.len() != 4
        || corner_distances
            .values()
            .any(|distances| distances.len() != graph.len())
    {
        return None;
    }

    let mut candidates = graph.keys().copied().filter(|node| {
        let mut distances = corner_distances
            .values()
            .map(|from_corner| from_corner.get(node));

        match distances.next() {
            Some(Some(first)) => distances.all(|distance| distance == Some(first)),
            _ => false,
        }
    });

    let center = candidates.next()?;
    candidates.next().is_none().then_some(center)
}

fn get_distance(
    distances: &HashMap<NodeId, HashMap<NodeId, usize>>,
    from: NodeId,
    to: NodeId,
) -> Result<usize, String> {
    distances
        .get(&from)
        .and_then(|from_map| from_map.get(&to))
        .copied()
        .ok_or_else(|| format!("Missing distance from node {from} to node {to}"))
}

fn coordinates_from_corner_distances(
    corners: &[NodeId],
    node_ids: &[NodeId],
    distances: &HashMap<NodeId, HashMap<NodeId, usize>>,
) -> Result<HashMap<NodeId, Point>, String> {
    let a = corners[0];

    let farthest_distance = corners
        .iter()
        .copied()
        .filter(|&corner| corner != a)
        .map(|corner| get_distance(&distances, a, corner))
        .collect::<Result<Vec<_>, _>>()?
        .into_iter()
        .max()
        .ok_or_else(|| "Could not determine corner distances".to_string())?;

    if farthest_distance % 2 != 0 {
        return Err("Opposite-corner distance should be even".to_string());
    }
    let side_length = farthest_distance / 2;

    let mut adjacent_corners = Vec::new();

    for corner in corners.iter().copied().filter(|&corner| corner != a) {
        let distance = get_distance(&distances, a, corner)?;

        if distance == side_length {
            adjacent_corners.push(corner);
        } else if distance != farthest_distance {
            return Err("Corner distances do not match a square grid".to_string());
        }
    }

    if adjacent_corners.len() != 2 {
        return Err("Could not find the two corners adjacent to the origin".to_string());
    }

    let b = adjacent_corners[0];
    let c = adjacent_corners[1];

    let mut result = HashMap::new();

    for &node in node_ids {
        let da = get_distance(&distances, a, node)? as i128;
        let db = get_distance(&distances, b, node)? as i128;
        let dc = get_distance(&distances, c, node)? as i128;
        let l = side_length as i128;

        let x_numerator = da - db + l;
        let y_numerator = da - dc + l;

        if x_numerator < 0
            || y_numerator < 0
            || x_numerator % 2 != 0
            || y_numerator % 2 != 0
        {
            return Err(format!("Distances for node {node} do not produce integer coordinates"));
        }

        let x = (x_numerator / 2) as usize;
        let y = (y_numerator / 2) as usize;

        if x > side_length || y > side_length {
            return Err(format!("Node {node} is outside the square"));
        }

        result.insert(node, Point { x: x, y: y });
    }

    Ok(result)
}

fn canonical_coordinates(
    graph: &Graph,
    node_ids: &[NodeId]
) -> Result<HashMap<NodeId, Point>, String> {
    let corner_set = find_corners(graph);
    let mut corners: Vec<NodeId> = corner_set.into_iter().collect();

    if corners.len() != 4 {
        return Err(format!("Expected 4 corners, found {}", corners.len()));
    }

    corners.sort_unstable();

    let distances = distances_from_corners(graph);

    if distances.values().any(|from_corner| from_corner.len() != graph.len()) {
        return Err("At least one corner cannot reach every graph node".to_string());
    }

    coordinates_from_corner_distances(&corners, node_ids, &distances)
}

fn matching_orientation(
    anchor_u: Vector,
    anchor_v: Vector,
    reference_u: Vector,
    reference_v: Vector,
) -> Option<Orientation> {
    let candidates = [
        Orientation::Identity,
        Orientation::Rotate90,
        Orientation::Rotate180,
        Orientation::Rotate270,
        Orientation::ReflectX,
        Orientation::ReflectY,
        Orientation::SwapAxes,
        Orientation::SwapAndNegate,
    ];

    candidates.iter().copied().find(|&candidate| {
        candidate.apply(anchor_u) == reference_u
            && candidate.apply(anchor_v) == reference_v
    })
}

fn transform_point(
    point: &Point,
    orientation: Orientation,
    translation: Vector,
) -> Result<Point, String> {
    let transformed = orientation.apply(point.as_vector());

    let x = transformed.dx + translation.dx;
    let y = transformed.dy + translation.dy;

    Ok(Point {
        x: usize::try_from(x).map_err(|_| format!("Transformed x-coordinate is negative: {x}"))?,
        y: usize::try_from(y).map_err(|_| format!("Transformed y-coordinate is negative: {y}"))?,
    })
}

fn find_fourth_coordinate(
    canonical: &HashMap<NodeId, Point>,
    reference: &HashMap<NodeId, Point>,
    anchor_ids: [NodeId; 3],
    fourth_id: NodeId,
) -> Result<Point, String> {
    let [id1, id2, id3] = anchor_ids;

    let p1 = canonical
        .get(&id1)
        .ok_or_else(|| format!("Missing canonical coordinate for node {id1}"))?;
    let p2 = canonical
        .get(&id2)
        .ok_or_else(|| format!("Missing canonical coordinate for node {id2}"))?;
    let p3 = canonical
        .get(&id3)
        .ok_or_else(|| format!("Missing canonical coordinate for node {id3}"))?;

    let q1 = reference
        .get(&id1)
        .ok_or_else(|| format!("Missing reference coordinate for node {id1}"))?;
    let q2 = reference
        .get(&id2)
        .ok_or_else(|| format!("Missing reference coordinate for node {id2}"))?;
    let q3 = reference
        .get(&id3)
        .ok_or_else(|| format!("Missing reference coordinate for node {id3}"))?;

    // Compare the two independent vectors from anchor 1.
    let anchor_u = p1.vector_to(p2);
    let anchor_v = p1.vector_to(p3);
    let reference_u = q1.vector_to(q2);
    let reference_v = q1.vector_to(q3);

    let orientation = matching_orientation(
        anchor_u,
        anchor_v,
        reference_u,
        reference_v,
    )
    .ok_or_else(|| "No grid orientation matches the anchors".to_string())?;

    // The transformed first anchor must land on its reference point.
    let transformed_p1 = orientation.apply(p1.as_vector());
    let q1_as_vector = q1.as_vector();

    let translation = Vector {
        dx: q1_as_vector.dx - transformed_p1.dx,
        dy: q1_as_vector.dy - transformed_p1.dy,
    };

    let fourth = canonical
        .get(&fourth_id)
        .ok_or_else(|| format!("Missing canonical coordinate for node {fourth_id}"))?;

    transform_point(fourth, orientation, translation)
}

fn main() -> io::Result<()> {
    let file = File::open("input")?;
    let graph = parse_graph(BufReader::new(file))?;

    if let Some(center) = find_center(&graph) {
        println!("ID of center: {center}");
    } else {
        eprintln!("No unique center found");
    }

    let canonical = canonical_coordinates(
        &graph,
        &[1, 2, 3, 2026],
    );
    let reference = HashMap::from([
        (1, Point {x: 47, y: 30}),
        (2, Point {x: 29, y: 59}),
        (3, Point {x: 56, y: 35}),
    ]);

    match canonical {
        Ok(value) => {
            let fourth_coordinate = find_fourth_coordinate(
                &value,
                &reference,
                [1, 2, 3],
                2026,
            );

            match fourth_coordinate {
                Ok(coordinate) => {
                    let t_x = coordinate.x;
                    let t_y = coordinate.y;

                    println!("Target coordinates of node id 2026: ({t_x},{t_y})");
                },
                Err(error) => eprintln!("Cannot determine target coordinates for node id 2026: {error}"),
            }
        },
        Err(error) => eprintln!("Cannot determine canonical coordinates: {error}"),
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{HashSet, HashMap};
    use std::io::Cursor;

    #[test]
    fn add_undirected_edge_connects_both_nodes() {
        let mut graph = Graph::new();

        add_undirected_edge(&mut graph, 7, 8);

        assert!(graph[&7].contains(&8));
        assert!(graph[&8].contains(&7));
    }

    #[test]
    fn add_undirected_edge_does_not_duplicate_neighbors() {
        let mut graph = Graph::new();

        add_undirected_edge(&mut graph, 7, 8);
        add_undirected_edge(&mut graph, 7, 8);
        add_undirected_edge(&mut graph, 8, 7);

        assert_eq!(graph[&7].len(), 1);
        assert_eq!(graph[&8].len(), 1);
    }

    #[test]
    fn parse_graph_reads_neighbors_and_adds_reverse_edges() {
        let input = "7-8,5\n";
        let graph = parse_graph(Cursor::new(input)).unwrap();

        assert_eq!(graph[&7], HashSet::from([8, 5]));
        assert_eq!(graph[&8], HashSet::from([7]));
        assert_eq!(graph[&5], HashSet::from([7]));
    }

    #[test]
    fn finds_grid_corners() {
        let input = "\
    7-8
    6-9,8
    1-4,6
    5-7,6,2
    9-2,4
    3-1
    8-3
    ";
        let graph = parse_graph(Cursor::new(input)).unwrap();

        assert_eq!(find_corners(&graph), HashSet::from([2, 3, 4, 7]));
    }

    const SQUARE_3X3: &str = "\
    7-8
    6-9,8
    1-4,6
    5-7,6,2
    9-2,4
    3-1
    8-3
    ";

    #[test]
    fn bfs_distances_from_corner() {
        let graph = parse_graph(Cursor::new(SQUARE_3X3)).unwrap();
        let distances = bfs_distances(&graph, 2);

        assert_eq!(
            distances,
            HashMap::from([
                (1, 3),
                (2, 0),
                (3, 4),
                (4, 2),
                (5, 1),
                (6, 2),
                (7, 2),
                (8, 3),
                (9, 1),
            ])
        );
    }

    #[test]
    fn bfs_finds_center_distance_from_each_corner() {
        let graph = parse_graph(Cursor::new(SQUARE_3X3)).unwrap();

        for corner in find_corners(&graph) {
            let distances = bfs_distances(&graph, corner);
            assert_eq!(distances.get(&6), Some(&2));
        }
    }

    #[test]
    fn distances_from_corners_covers_each_corner_and_node() {
        let graph = parse_graph(Cursor::new(SQUARE_3X3)).unwrap();
        let distances = distances_from_corners(&graph);
        let expected_corners = HashSet::from([2, 3, 4, 7]);

        assert_eq!(
            distances.keys().copied().collect::<HashSet<_>>(),
            expected_corners
        );

        for (&corner, from_corner) in &distances {
            assert_eq!(from_corner.len(), 9);
            assert_eq!(from_corner.get(&corner), Some(&0));
            assert_eq!(from_corner.get(&6), Some(&2));
        }
    }

    #[test]
    fn finds_center_returns_none_when_multiple_nodes_are_equidistant_from_all_corners() {
        let mut graph = Graph::new();

        for leaf in 1..=4 {
            add_undirected_edge(&mut graph, 100, leaf);
            add_undirected_edge(&mut graph, 101, leaf);
        }

        assert_eq!(find_center(&graph), None);
    }

    #[test]
    fn finds_center_of_3x3_square() {
        let graph = parse_graph(Cursor::new(SQUARE_3X3)).unwrap();

        assert_eq!(find_center(&graph), Some(6));
    }

    #[test]
    fn even_square_has_no_single_equidistant_center() {
        let input = "1-2,3\n2-4\n3-4\n";
        let graph = parse_graph(Cursor::new(input)).unwrap();

        assert_eq!(find_center(&graph), None);
    }

    #[test]
    fn get_distance_returns_existing_distance() {
        let mut distances = HashMap::new();
        distances.insert(10, HashMap::from([(20, 7)]));

        assert_eq!(get_distance(&distances, 10, 20), Ok(7));
    }

    #[test]
    fn get_distance_errors_when_source_is_missing() {
        let distances = HashMap::new();

        let error = get_distance(&distances, 10, 20).unwrap_err();

        assert_eq!(error, "Missing distance from node 10 to node 20");
    }

    #[test]
    fn get_distance_errors_when_destination_is_missing() {
        let mut distances = HashMap::new();
        distances.insert(10, HashMap::new());

        let error = get_distance(&distances, 10, 20).unwrap_err();

        assert_eq!(error, "Missing distance from node 10 to node 20");
    }

    const A: NodeId = 10;
    const B: NodeId = 20;
    const C: NodeId = 30;
    const D: NodeId = 40;
    const TARGET: NodeId = 99;

    fn make_distances(
        entries: &[(NodeId, NodeId, usize)],
    ) -> HashMap<NodeId, HashMap<NodeId, usize>> {
        let mut distances = HashMap::new();

        for &(from, to, distance) in entries {
            distances
                .entry(from)
                .or_insert_with(HashMap::new)
                .insert(to, distance);
        }

        distances
    }

    // A valid side-length-2 corner layout:
    // A is adjacent to B and C, and opposite D.
    fn square_distances(
        target_distances: Option<(usize, usize, usize)>,
    ) -> HashMap<NodeId, HashMap<NodeId, usize>> {
        let mut entries = vec![
            (A, B, 2),
            (A, C, 2),
            (A, D, 4),
        ];

        if let Some((da, db, dc)) = target_distances {
            entries.extend([
                (A, TARGET, da),
                (B, TARGET, db),
                (C, TARGET, dc),
            ]);
        }

        make_distances(&entries)
    }

    fn assert_error(
        corners: &[NodeId],
        distances: &HashMap<NodeId, HashMap<NodeId, usize>>,
        expected_text: &str,
    ) {
        let error = match coordinates_from_corner_distances(corners, &[TARGET], distances) {
            Ok(_) => panic!("Expected an error, but got coordinates"),
            Err(error) => error,
        };

        assert!(
            error.contains(expected_text),
            "Expected error containing {expected_text:?}, got {error:?}"
        );
    }

    #[test]
    fn calculates_center_coordinates() {
        let corners = [A, B, C, D];
        let distances = square_distances(Some((2, 2, 2)));

        let result =
            coordinates_from_corner_distances(&corners, &[TARGET], &distances).unwrap();

        assert_eq!(result[&TARGET].x, 1);
        assert_eq!(result[&TARGET].y, 1);
    }

    #[test]
    fn coordinates_errors_if_a_corner_distance_is_missing() {
        // A -> D is deliberately absent.
        let distances = make_distances(&[(A, B, 2), (A, C, 2)]);

        assert_error(&[A, B, C, D], &distances, "Missing distance");
    }

    #[test]
    fn coordinates_errors_if_opposite_corner_distance_is_odd() {
        let distances = make_distances(&[
            (A, B, 1),
            (A, C, 2),
            (A, D, 3),
        ]);

        assert_error(&[A, B, C, D], &distances, "should be even");
    }

    #[test]
    fn coordinates_errors_if_corner_distances_do_not_match_a_square() {
        // Maximum is 4, so side length is 2; distance 3 fits neither category.
        let distances = make_distances(&[
            (A, B, 2),
            (A, C, 3),
            (A, D, 4),
        ]);

        assert_error(&[A, B, C, D], &distances, "do not match a square");
    }

    #[test]
    fn coordinates_errors_if_it_cannot_find_two_adjacent_corners() {
        // Maximum is 2, so side length is 1. Only B is at distance 1 from A.
        let distances = make_distances(&[
            (A, B, 1),
            (A, C, 2),
            (A, D, 2),
        ]);

        assert_error(&[A, B, C, D], &distances, "two corners adjacent");
    }

    #[test]
    fn coordinates_errors_if_a_target_distance_is_missing() {
        // The corner distances are valid, but the target is absent.
        let distances = square_distances(None);

        assert_error(&[A, B, C, D], &distances, "Missing distance");
    }

    #[test]
    fn coordinates_errors_if_distances_produce_non_integer_coordinates() {
        // y's numerator is odd: 2 - 1 + 2 = 3.
        let distances = square_distances(Some((2, 2, 1)));

        assert_error(&[A, B, C, D], &distances, "integer coordinates");
    }

    #[test]
    fn coordinates_errors_if_distances_produce_negative_coordinates() {
        // x's numerator is negative: 0 - 4 + 2 = -2.
        let distances = square_distances(Some((0, 4, 2)));

        assert_error(&[A, B, C, D], &distances, "integer coordinates");
    }

    #[test]
    fn coordinates_errors_if_coordinates_are_outside_the_square() {
        // x = (4 - 0 + 2) / 2 = 3, outside a side-length-2 square.
        let distances = square_distances(Some((4, 0, 4)));

        assert_error(&[A, B, C, D], &distances, "outside the square");
    }

    #[test]
    fn canonical_coordinates_errors_if_there_are_not_four_corners() {
        let graph: Graph = HashMap::new();

        let error = match canonical_coordinates(&graph, &[TARGET]) {
            Ok(_) => panic!("Expected an error, but got coordinates"),
            Err(error) => error,
        };
        let expected_text = "4 corners";

        assert!(
            error.contains(expected_text),
            "Expected error containing {expected_text:?}, got {error:?}"
        );
    }

    #[test]
    fn canonical_coordinates_maps_square_3x3() {
        let graph = parse_graph(Cursor::new(SQUARE_3X3)).unwrap();
        let node_ids = [1, 2, 3, 4, 5, 6, 7, 8, 9];

        let coordinates = canonical_coordinates(&graph, &node_ids).unwrap();

        assert_eq!(
            coordinates,
            HashMap::from([
                (1, Point { x: 2, y: 1 }),
                (2, Point { x: 0, y: 0 }),
                (3, Point { x: 2, y: 2 }),
                (4, Point { x: 2, y: 0 }),
                (5, Point { x: 0, y: 1 }),
                (6, Point { x: 1, y: 1 }),
                (7, Point { x: 0, y: 2 }),
                (8, Point { x: 1, y: 2 }),
                (9, Point { x: 1, y: 0 }),
            ])
        );
    }

    #[test]
    fn canonical_coordinates_maps_square_3x3_returning_only_requested_nodes() {
        let graph = parse_graph(Cursor::new(SQUARE_3X3)).unwrap();
        let node_ids = [2, 8, 9];

        let coordinates = canonical_coordinates(&graph, &node_ids).unwrap();

        assert_eq!(
            coordinates,
            HashMap::from([
                (2, Point { x: 0, y: 0 }),
                (8, Point { x: 1, y: 2 }),
                (9, Point { x: 1, y: 0 }),
            ])
        );
    }

    #[test]
    fn canonical_coordinates_maps_square_3x3_returning_only_requested_nodes_reordered() {
        let graph = parse_graph(Cursor::new(SQUARE_3X3)).unwrap();
        let node_ids = [8, 9, 2];

        let coordinates = canonical_coordinates(&graph, &node_ids).unwrap();

        assert_eq!(
            coordinates,
            HashMap::from([
                (2, Point { x: 0, y: 0 }),
                (8, Point { x: 1, y: 2 }),
                (9, Point { x: 1, y: 0 }),
            ])
        );
    }

    #[test]
    fn matching_orientation_recognizes_all_eight_orientations() {
        let anchor_u = Vector { dx: 1, dy: 0 };
        let anchor_v = Vector { dx: 0, dy: 1 };

        let cases = [
            (Orientation::Identity,      Vector { dx:  1, dy:  0 }, Vector { dx:  0, dy:  1 }),
            (Orientation::Rotate90,      Vector { dx:  0, dy:  1 }, Vector { dx: -1, dy:  0 }),
            (Orientation::Rotate180,     Vector { dx: -1, dy:  0 }, Vector { dx:  0, dy: -1 }),
            (Orientation::Rotate270,     Vector { dx:  0, dy: -1 }, Vector { dx:  1, dy:  0 }),
            (Orientation::ReflectX,      Vector { dx:  1, dy:  0 }, Vector { dx:  0, dy: -1 }),
            (Orientation::ReflectY,      Vector { dx: -1, dy:  0 }, Vector { dx:  0, dy:  1 }),
            (Orientation::SwapAxes,      Vector { dx:  0, dy:  1 }, Vector { dx:  1, dy:  0 }),
            (Orientation::SwapAndNegate, Vector { dx:  0, dy: -1 }, Vector { dx: -1, dy:  0 }),
        ];

        for (expected, reference_u, reference_v) in cases {
            assert_eq!(
                matching_orientation(anchor_u, anchor_v, reference_u, reference_v),
                Some(expected),
                "failed to match {expected:?}"
            );
        }
    }

    #[test]
    fn matching_orientation_returns_none_for_incompatible_anchors() {
        let anchor_u = Vector { dx: 1, dy: 0 };
        let anchor_v = Vector { dx: 2, dy: 0 };

        let reference_u = Vector { dx: 1, dy: 0 };
        let reference_v = Vector { dx: 0, dy: 1 };

        assert_eq!(
            matching_orientation(anchor_u, anchor_v, reference_u, reference_v),
            None
        );
    }

    #[test]
    fn find_fourth_coordinate_handles_all_eight_orientations() {
        let canonical = HashMap::from([
            (1, Point { x: 2, y: 2 }),
            (2, Point { x: 3, y: 2 }),
            (3, Point { x: 2, y: 3 }),
            (TARGET, Point { x: 4, y: 5 }),
        ]);
        let translation = Vector { dx: 10, dy: 10 };

        let orientations = [
            Orientation::Identity,
            Orientation::Rotate90,
            Orientation::Rotate180,
            Orientation::Rotate270,
            Orientation::ReflectX,
            Orientation::ReflectY,
            Orientation::SwapAxes,
            Orientation::SwapAndNegate,
        ];

        for orientation in orientations {
            let reference = HashMap::from([
                (
                    1,
                    transform_point(&canonical[&1], orientation, translation).unwrap(),
                ),
                (
                    2,
                    transform_point(&canonical[&2], orientation, translation).unwrap(),
                ),
                (
                    3,
                    transform_point(&canonical[&3], orientation, translation).unwrap(),
                ),
            ]);

            let expected =
                transform_point(&canonical[&TARGET], orientation, translation).unwrap();

            assert_eq!(
                find_fourth_coordinate(&canonical, &reference, [1, 2, 3], TARGET),
                Ok(expected),
                "failed for {orientation:?}"
            );
        }
    }


    #[test]
    fn find_fourth_coordinate_errors_if_canonical_anchor_is_missing() {
        let canonical = HashMap::from([
            (1, Point { x: 0, y: 0 }),
            (3, Point { x: 0, y: 1 }),
            (TARGET, Point { x: 1, y: 1 }),
        ]);
        let reference = HashMap::from([
            (1, Point { x: 10, y: 10 }),
            (2, Point { x: 11, y: 10 }),
            (3, Point { x: 10, y: 11 }),
        ]);

        assert_eq!(
            find_fourth_coordinate(&canonical, &reference, [1, 2, 3], TARGET),
            Err("Missing canonical coordinate for node 2".to_string())
        );
    }

    #[test]
    fn find_fourth_coordinate_errors_if_reference_anchor_is_missing() {
        let canonical = HashMap::from([
            (1, Point { x: 0, y: 0 }),
            (2, Point { x: 1, y: 0 }),
            (3, Point { x: 0, y: 1 }),
            (TARGET, Point { x: 1, y: 1 }),
        ]);
        let reference = HashMap::from([
            (1, Point { x: 10, y: 10 }),
            (3, Point { x: 10, y: 11 }),
        ]);

        assert_eq!(
            find_fourth_coordinate(&canonical, &reference, [1, 2, 3], TARGET),
            Err("Missing reference coordinate for node 2".to_string())
        );
    }

    #[test]
    fn find_fourth_coordinate_errors_if_target_coordinate_is_missing() {
        let canonical = HashMap::from([
            (1, Point { x: 0, y: 0 }),
            (2, Point { x: 1, y: 0 }),
            (3, Point { x: 0, y: 1 }),
        ]);
        let reference = HashMap::from([
            (1, Point { x: 10, y: 10 }),
            (2, Point { x: 11, y: 10 }),
            (3, Point { x: 10, y: 11 }),
        ]);

        assert_eq!(
            find_fourth_coordinate(&canonical, &reference, [1, 2, 3], TARGET),
            Err(format!("Missing canonical coordinate for node {TARGET}"))
        );
    }

    #[test]
    fn find_fourth_coordinate_errors_if_anchor_vectors_do_not_match() {
        let canonical = HashMap::from([
            (1, Point { x: 0, y: 0 }),
            (2, Point { x: 1, y: 0 }),
            (3, Point { x: 2, y: 0 }),
            (TARGET, Point { x: 1, y: 1 }),
        ]);
        let reference = HashMap::from([
            (1, Point { x: 10, y: 10 }),
            (2, Point { x: 11, y: 10 }),
            (3, Point { x: 10, y: 11 }),
        ]);

        assert_eq!(
            find_fourth_coordinate(&canonical, &reference, [1, 2, 3], TARGET),
            Err("No grid orientation matches the anchors".to_string())
        );
    }

    #[test]
    fn transform_point_applies_orientation_and_translation() {
        let point = Point { x: 2, y: 3 };
        let translation = Vector { dx: 5, dy: 7 };

        assert_eq!(
            transform_point(&point, Orientation::Rotate90, translation),
            Ok(Point { x: 2, y: 9 })
        );
    }

    #[test]
    fn transform_point_errors_if_transformed_x_is_negative() {
        let point = Point { x: 2, y: 3 };
        let translation = Vector { dx: 1, dy: 2 };

        assert_eq!(
            transform_point(&point, Orientation::Rotate180, translation),
            Err("Transformed x-coordinate is negative: -1".to_string())
        );
    }

    #[test]
    fn transform_point_errors_if_transformed_y_is_negative() {
        let point = Point { x: 3, y: 4 };
        let translation = Vector { dx: 0, dy: 2 };

        assert_eq!(
            transform_point(&point, Orientation::ReflectX, translation),
            Err("Transformed y-coordinate is negative: -2".to_string())
        );
    }
}