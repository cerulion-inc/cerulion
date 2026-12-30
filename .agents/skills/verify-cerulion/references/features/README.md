# Cerulion feature map

Start with the [exact commit build and doctor](../../SKILL.md). Choose the journeys that touch the changed behavior.

| User journey | Proof |
| --- | --- |
| [Create and validate a workspace](workspace.md) | Generated files, a clean graph report, and refusal of an undeclared launch argument |
| [Run a graph and read a topic](live-graph.md) | Subscriber values reflect the launch argument and the topic leaves after shutdown |
| [Record and replay a run](record-replay.md) | A finalized MCAP has the expected channel and the rebuilt graph matches its frames |

The timer uses a generated counter as input. It needs no account, robot, ROS 2, or network transport. A local timer pass qualifies only the paths it drives. For the simulator harness, use [verify-harness](../../../../../.claude/skills/verify-harness/SKILL.md) with the exact commit's CLI and harness. Use the affected product guide for ROS 2, network, and device runs and report missing prerequisites.
