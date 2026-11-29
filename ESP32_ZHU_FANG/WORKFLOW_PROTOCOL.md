# Main robot workflow

The master accepts the slave's 10-byte ESP-NOW v2 packet:
`magic=0x5242`, `version=2`, `type`, `sequence`, `position`, `color`.
Colors are RED=0, GREEN=1, BLUE=2, GRAY=3.

| Direction | Type | Meaning |
| --- | --- | --- |
| Slave -> master | `0x20 CAL` | Original arm performs its existing HOME/software-zero initialization. |
| Master -> slave | `0xA0 CAL_DONE` | Sent after initialization completes with `position=1`, `color=0`. |
| Slave -> master | `0x21 PICK` | Pick the conveyor block and place it at `position` 1..4. |
| Master -> slave | `0xA1 PICK_DONE` | Sent only after successful placement; echoes position/color. |
| Slave -> master | `0x22 RECOVER` | Sort occupied positions into their color bins. |
| Master -> slave | `0xA2 RECOVER_DONE` | Sent after all stored objects are sorted. |

`RECOVER_DONE (0xA2)` is the explicit recovery completion command selected for
this project. Update the slave to recognize it before integration testing.

Incoming `CAL`, `PICK`, and `RECOVER` commands are deduplicated by their v2
sequence and fields. A completed duplicate only causes its completion event to
be sent again; the mechanical action is not repeated.

Teach and save these poses through the existing terminal commands: one fixed
`conveyor_above/conveyor_pick`, four `posN_above/posN_place`, and four color
bin pairs (`red_bin_*`, `green_bin_*`, `blue_bin_*`, `gray_bin_*`).
