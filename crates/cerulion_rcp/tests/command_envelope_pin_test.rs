// SPDX-License-Identifier: AGPL-3.0-only
//! Pins that every [`cerulion_rcp::Command`] variant encodes as a top-level JSON
//! object carrying `"tool"` and `"args"`, which plain `cerulion bag play` uses
//! to detect and refuse recorded RCP command channels.

use cerulion_rcp::{Command, CommandFrame, IndexMap, JointTarget};

fn all_commands() -> Vec<Command> {
    let mut targets = IndexMap::new();
    targets.insert(
        "shoulder_pan".to_string(),
        JointTarget {
            position: 0.5,
            speed: 1.0,
        },
    );
    vec![
        Command::MoveJoints {
            targets,
            stop_generation: 0,
        },
        Command::Hold { stop_generation: 1 },
        Command::Estop {
            reason: "operator".to_string(),
            stop_generation: Some(1),
        },
        Command::Estop {
            reason: "legacy".to_string(),
            stop_generation: None,
        },
        Command::EstopClear {
            reason: "resume".to_string(),
            stop_generation: 1,
        },
    ]
}

#[test]
fn every_command_variant_encodes_top_level_tool_and_args_keys() {
    let mut covered_move_joints = false;
    let mut covered_hold = false;
    let mut covered_estop = false;
    let mut covered_estop_clear = false;

    for (idx, cmd) in all_commands().into_iter().enumerate() {
        // Exhaustive match so adding a new Command variant fails to compile
        // until it is added to `all_commands()` and verified here.
        match &cmd {
            Command::MoveJoints { .. } => covered_move_joints = true,
            Command::Hold { .. } => covered_hold = true,
            Command::Estop { .. } => covered_estop = true,
            Command::EstopClear { .. } => covered_estop_clear = true,
        }

        let frame = CommandFrame {
            call_id: (idx as u64) + 1,
            command: cmd,
        };
        let encoded = frame.to_json().expect("encode command frame");
        let parsed: serde_json::Value = serde_json::from_str(&encoded).expect("valid json");
        let obj = parsed.as_object().expect("top-level JSON object");
        assert!(
            obj.contains_key("tool"),
            "encoded CommandFrame must carry top-level `tool` key: {encoded}"
        );
        assert!(
            obj.contains_key("args"),
            "encoded CommandFrame must carry top-level `args` key: {encoded}"
        );
    }

    assert!(covered_move_joints);
    assert!(covered_hold);
    assert!(covered_estop);
    assert!(covered_estop_clear);
}
