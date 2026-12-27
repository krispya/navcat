//! Scenes shared by the tests and benchmarks.
#![allow(dead_code)]

use navcat::math::Vec3;

/// The same random numbers as mulberry32 in TypeScript.
pub struct Random(u32);

impl Random {
    pub fn new(seed: u32) -> Self {
        Self(seed)
    }

    pub fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x6d2b_79f5);
        let mut t = (self.0 ^ (self.0 >> 15)).wrapping_mul(self.0 | 1);
        t ^= t.wrapping_add((t ^ (t >> 7)).wrapping_mul(t | 61));
        (t ^ (t >> 14)) as f64 / 4294967296.0
    }
}

pub struct Scene {
    pub positions: Vec<f32>,
    pub indices: Vec<u32>,
}

/// Reads the mesh used by the TypeScript benchmarks.
pub fn load_nav_test() -> Scene {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../bench/fixtures/nav-test.json");
    let json = std::fs::read_to_string(path).expect("the nav-test fixture");
    Scene {
        positions: number_array(&json, "positions").map(|v| v as f32).collect(),
        indices: number_array(&json, "indices").map(|v| v as u32).collect(),
    }
}

/// The numbers of a flat array in a JSON object.
fn number_array<'a>(json: &'a str, key: &str) -> impl Iterator<Item = f64> + 'a {
    let key = format!("\"{key}\"");
    let rest = &json[json.find(&key).expect("the key") + key.len()..];
    let start = rest.find('[').expect("an array") + 1;
    let end = rest.find(']').expect("the end of the array");
    rest[start..end].split(',').map(|v| v.trim().parse().expect("a number"))
}

/// A floor of 2 `size` with randomly placed, tilted boxes. See `createBoxes` in `parity/scenes.ts`.
pub fn create_boxes(seed: u32, count: u32, size: f64) -> Scene {
    let mut rand = Random::new(seed);
    let mut scene = Scene { positions: Vec::new(), indices: Vec::new() };
    let rotation = |t: f64| ((1.0 - t * t) / (1.0 + t * t), (2.0 * t) / (1.0 + t * t));
    let mut add_box = |center: Vec3, half: Vec3, yaw: f64, pitch: f64| {
        let (cy, sy) = rotation(yaw);
        let (cp, sp) = rotation(pitch);
        let base = scene.positions.len() as u32 / 3;
        for i in 0..8 {
            let side = |bit: usize, half: f64| if i & bit != 0 { half } else { -half };
            let (x, y, z) = (side(1, half[0]), side(2, half[1]), side(4, half[2]));
            let px = cp * x - sp * y;
            let py = sp * x + cp * y;
            let p = [center[0] + cy * px + sy * z, center[1] + py, center[2] - sy * px + cy * z];
            scene.positions.extend(p.map(|v| v as f32));
        }
        for [a, b, c, d] in [[2, 6, 7, 3], [0, 1, 5, 4], [0, 2, 3, 1], [4, 5, 7, 6], [0, 4, 6, 2], [1, 3, 7, 5]] {
            scene.indices.extend([a, b, c, a, c, d].map(|i| base + i));
        }
    };
    add_box([0.0, -0.5, 0.0], [size, 0.5, size], 0.0, 0.0);
    for _ in 0..count {
        let center = [rand.next() * 2.0 * size - size, rand.next() * 3.0, rand.next() * 2.0 * size - size];
        let half = [0.3 + rand.next() * 2.5, 0.1 + rand.next() * 0.6, 0.3 + rand.next() * 2.5];
        let yaw = rand.next();
        let pitch = if rand.next() < 0.5 { 0.0 } else { rand.next() * 0.3 - 0.15 };
        add_box(center, half, yaw, pitch);
    }
    scene
}
