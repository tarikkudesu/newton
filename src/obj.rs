use glam::Vec3;
use std::fs::File;
use std::io::{self, BufRead, BufReader};
use std::path::Path;
use std::str::SplitWhitespace;

pub fn load_obj_vertices(path: impl AsRef<Path>) -> Result<Vec<Vec3>, io::Error> {
    let file = File::open(path)?;
    parse_obj_vertices(BufReader::new(file))
}

fn parse_obj_vertices(reader: impl BufRead) -> Result<Vec<Vec3>, io::Error> {
    let mut vertices = Vec::new();

    for (index, line) in reader.lines().enumerate() {
        let line = line?;
        let mut fields = line.split_whitespace();

        if fields.next() != Some("v") {
            continue;
        }

        match parse_xyz(fields) {
            Some(vertex) => vertices.push(vertex),
            None => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("invalid OBJ vertex on line {}", index + 1),
                ));
            }
        }
    }

    Ok(vertices)
}

fn parse_xyz(mut fields: SplitWhitespace) -> Option<Vec3> {
    let x: f32 = fields.next()?.parse().ok()?;
    let y: f32 = fields.next()?.parse().ok()?;
    let z: f32 = fields.next()?.parse().ok()?;

    if x.is_finite() && y.is_finite() && z.is_finite() {
        Some(Vec3::new(x, y, z))
    } else {
        None
    }
}
