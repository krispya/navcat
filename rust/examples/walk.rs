//! The same calculations as `koota/bench/walk.ts`, which compares ways to walk over columns in V8.
//!
//! `cargo run --release --example walk [agents]`

use std::hint::black_box;
use std::time::Instant;

type Loop = fn(&[i32], &[f64], &mut [f64], &mut [f64], &[f64], f64);

#[inline(never)]
fn iterators(
    state: &[i32],
    max_acceleration: &[f64],
    position: &mut [f64],
    velocity: &mut [f64],
    new_velocity: &[f64],
    dt: f64,
) {
    let positions = position.as_chunks_mut::<3>().0;
    let velocities = velocity.as_chunks_mut::<3>().0;
    let new_velocities = new_velocity.as_chunks::<3>().0;
    let limits = state.iter().zip(max_acceleration);
    for ((((state, max_acceleration), p), v), n) in limits.zip(positions).zip(velocities).zip(new_velocities) {
        if *state != 1 {
            continue;
        }
        let max_change = max_acceleration * dt;
        let (x, y, z) = (n[0] - v[0], n[1] - v[1], n[2] - v[2]);
        let change = (x * x + y * y + z * z).sqrt();
        let scale = if change > max_change { max_change / change } else { 1.0 };
        *v = [v[0] + x * scale, v[1] + y * scale, v[2] + z * scale];
        p[0] += v[0] * dt;
        p[1] += v[1] * dt;
        p[2] += v[2] * dt;
    }
}

#[inline(never)]
fn indices(
    state: &[i32],
    max_acceleration: &[f64],
    position: &mut [f64],
    velocity: &mut [f64],
    new_velocity: &[f64],
    dt: f64,
) {
    for row in 0..state.len() {
        if state[row] != 1 {
            continue;
        }
        let i = row * 3;
        let max_change = max_acceleration[row] * dt;
        let v = [velocity[i], velocity[i + 1], velocity[i + 2]];
        let (x, y, z) = (new_velocity[i] - v[0], new_velocity[i + 1] - v[1], new_velocity[i + 2] - v[2]);
        let change = (x * x + y * y + z * z).sqrt();
        let scale = if change > max_change { max_change / change } else { 1.0 };
        let v = [v[0] + x * scale, v[1] + y * scale, v[2] + z * scale];
        position[i] += v[0] * dt;
        position[i + 1] += v[1] * dt;
        position[i + 2] += v[2] * dt;
        velocity[i] = v[0];
        velocity[i + 1] = v[1];
        velocity[i + 2] = v[2];
    }
}

fn main() {
    let count: usize = std::env::args().nth(1).map_or(1000, |count| count.parse().expect("a number of agents"));
    let shapes: [(&str, Loop); 2] = [("indices", indices), ("iterators", iterators)];
    for (name, run) in shapes {
        let state = vec![1; count];
        let max_acceleration = vec![8.0; count];
        let mut position = vec![0.0; count * 3];
        let mut velocity: Vec<f64> = (0..count).flat_map(|i| [(i as f64).sin(), 0.0, (i as f64).cos()]).collect();
        let new_velocity: Vec<f64> =
            (0..count).flat_map(|i| [(i as f64 * 3.0).cos(), 0.0, (i as f64 * 3.0).sin()]).collect();
        let steps = 2_000_000usize.div_ceil(count);
        let mut times: Vec<f64> = (0..40)
            .map(|_| {
                let start = Instant::now();
                for _ in 0..steps {
                    let dt = black_box(1.0 / 60.0);
                    run(black_box(&state), &max_acceleration, &mut position, &mut velocity, &new_velocity, dt);
                }
                start.elapsed().as_nanos() as f64 / (steps * count) as f64
            })
            .collect();
        times.sort_by(f64::total_cmp);
        println!("{name:<12} {:.2} ns per agent   check {:.6}", times[20], position.iter().sum::<f64>());
    }
}
