//! The `/world/truth` JSON: every free object's pose, straight from MuJoCo.
//!
//! `{"sim_time_ns": <u64>, "objects": {"<name>": {"pos": [x, y, z], "quat": [w, x, y, z]}}}`,
//! compact, objects sorted by name. Numbers are written as JSON numbers (the
//! shortest form that reads back to the same `f64`); a non-finite value, which
//! only a diverged simulation produces, is written as `null`.

use crate::proto::TruthFrame;

/// The order to list `objects` in: their indices, sorted by name.
pub fn sorted_order(objects: &[String]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..objects.len()).collect();
    order.sort_by(|&a, &b| objects[a].cmp(&objects[b]));
    order
}

/// Write the truth JSON for `frame` into `out`, replacing what it held.
///
/// `objects` are the names in worker order and `order` comes from
/// [`sorted_order`]; `frame` carries one pose per object.
pub fn write_truth_json(
    out: &mut Vec<u8>,
    objects: &[String],
    order: &[usize],
    frame: &TruthFrame,
) {
    debug_assert_eq!(objects.len(), frame.len());
    out.clear();
    out.extend_from_slice(b"{\"sim_time_ns\":");
    number(out, frame.sim_time_ns);
    out.extend_from_slice(b",\"objects\":{");
    for (k, &i) in order.iter().enumerate() {
        if k > 0 {
            out.push(b',');
        }
        // A `&str` and an `f64` always serialize; writing into a Vec cannot fail.
        serde_json::to_writer(&mut *out, objects[i].as_str()).expect("a str serializes");
        let pose = frame.pose(i);
        out.extend_from_slice(b":{\"pos\":");
        floats(out, &pose.pos);
        out.extend_from_slice(b",\"quat\":");
        floats(out, &pose.quat);
        out.push(b'}');
    }
    out.extend_from_slice(b"}}");
}

fn number(out: &mut Vec<u8>, v: u64) {
    serde_json::to_writer(&mut *out, &v).expect("a u64 serializes");
}

fn floats(out: &mut Vec<u8>, values: &[f64]) {
    out.push(b'[');
    for (k, v) in values.iter().enumerate() {
        if k > 0 {
            out.push(b',');
        }
        serde_json::to_writer(&mut *out, v).expect("an f64 serializes");
    }
    out.push(b']');
}
