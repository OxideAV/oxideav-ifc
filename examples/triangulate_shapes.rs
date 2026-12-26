//! Time the polygon triangulator on generated loops.
//!
//! ```text
//! cargo run --release --no-default-features --example triangulate_shapes -- comb 200000
//! cargo run --release --no-default-features --example triangulate_shapes -- all 1000 16000 64000
//! ```
//!
//! Prints one row per (shape, size): vertex count, triangle count, the
//! expected count `n − 2 + 2·holes`, the relative area error against the
//! shoelace area, and the wall time. Run one row per process under
//! `/usr/bin/time -l` to read the peak resident set.

#[path = "support/loops.rs"]
#[allow(dead_code)]
mod loops;

use std::time::Instant;

use oxideav_ifc::kernel::triangulate_polygon;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (name, sizes) = match args.split_first() {
        Some((name, rest)) if !rest.is_empty() => (name.as_str(), rest),
        _ => {
            eprintln!(
                "usage: triangulate_shapes <shape|all> <n>...   shapes: {:?}",
                loops::SHAPES
            );
            std::process::exit(2);
        }
    };
    let names: Vec<&str> = if name == "all" {
        loops::SHAPES.to_vec()
    } else {
        vec![name]
    };
    println!(
        "{:<15} {:>8} {:>9} {:>9} {:>10} {:>11}",
        "shape", "vertices", "triangles", "expected", "area err", "seconds"
    );
    for name in names {
        for size in sizes {
            let n: usize = size.parse().expect("vertex count");
            let Some(shape) = loops::shape(name, n) else {
                eprintln!("unknown shape {name}");
                std::process::exit(2);
            };
            let vertices = loops::vertex_count(&shape);
            let expected = vertices - 2 + 2 * shape.1.len();
            let want = loops::region_area(&shape);
            let all: Vec<[f64; 2]> = shape
                .0
                .iter()
                .chain(shape.1.iter().flatten())
                .copied()
                .collect();
            let start = Instant::now();
            let result = triangulate_polygon(&shape.0, &shape.1);
            let seconds = start.elapsed().as_secs_f64();
            match result {
                Ok(tris) => {
                    let got: f64 = tris
                        .iter()
                        .map(|t| {
                            let (a, b, c) =
                                (all[t[0] as usize], all[t[1] as usize], all[t[2] as usize]);
                            0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
                        })
                        .sum();
                    println!(
                        "{:<15} {:>8} {:>9} {:>9} {:>10.2e} {:>11.4}",
                        name,
                        vertices,
                        tris.len(),
                        expected,
                        ((got - want) / want).abs(),
                        seconds
                    );
                }
                Err(e) => println!("{name:<15} {vertices:>8} error: {e:?} after {seconds:.4} s"),
            }
        }
    }
}
