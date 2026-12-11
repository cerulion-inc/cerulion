// SPDX-License-Identifier: AGPL-3.0-only
#![cfg_attr(not(test), deny(clippy::print_stdout, clippy::print_stderr))]

use cerulion_core::prelude::*;
use native_ros2_messages::std_msgs::Int32;

#[cerulion_node]
struct Increment {
    #[input(trigger)]
    value: Int32,
    #[output]
    next: Int32,
}

#[cerulion_node_impl]
impl Increment {
    fn tick(&mut self) -> Result<(), NodeError> {
        self.next.data = self.value.data.wrapping_add(1);
        Ok(())
    }
}
