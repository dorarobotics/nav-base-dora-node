# nav-base-dora-node

Mobile-base navigation adapter conforming to `SPEC-VENDOR-NODE-V1`. It lets octos drive a robot that
runs [Dora Nav](https://github.com/dora-rs/DORA_NAV): octos calls SPEC verbs, and nav-base turns them
into requests on Dora Nav's **navigation interface v1**.

## Architecture

```
octos ──HTTP── octos-dora-bridge ──dora── nav_base             octos' dataflow, its own dora version
                                             │
                                             │  JSON over UDP, 127.0.0.1:9999 (navigation interface v1)
                                             ▼
                                   Dora Nav: nav_command        Dora Nav's dataflow, its own dora version
                                             │
                         planner → safety gate → chassis adapter → robot
```

nav-base and Dora Nav share no dataflow and no dora topics. Dora Nav serves its navigation interface
on a loopback UDP port of the robot's computer (`nav_command`'s application port, 9999), and nav-base
is a client of it, the way a Nav2 application is a client of Nav2's action interface. Each side keeps
its own dora version. The contract is Dora Nav's `docs/NAV_API.md`.

The application port takes goals, cancel, e-stop, status and initial pose. It never arms the robot or
releases an e-stop: a person at the robot does that with Dora Nav's own tools. So a goal sent while Dora
Nav is not armed is refused (`not_armed`), and after `robot.estop` the robot stays stopped until it is
released at the robot.

## Verbs

| Verb | Dora Nav | Behaviour |
|---|---|---|
| `vendor.dora_nav.base.go_to_pose` `{"pose": {"position": [x,y,z], "orientation": [x,y,z,w]}}` | `goal` (x, y, yaw) | OK = Dora Nav accepted the goal (`data.goal_id`). Refused → `VENDOR_ERROR` with `data.dora_nav_result` (`not_armed`, `estop_active`, `gate_unknown`, `unreachable`, ...). Completion: watch `state.nav_status`. |
| `vendor.dora_nav.base.go_to_named` `{"name": "..."}` | `goal` | the pose comes from `WAYPOINTS_PATH` (the SPEC pose shape, or a flat `{x, y, theta}`) |
| `vendor.dora_nav.base.stop` | `cancel` | the goal ends `CANCELED`, the base stops, Dora Nav stays armed; works during estop |
| `robot.estop` `{"reason": "..."}` | `estop` | nav-base latches its estop; Dora Nav stops and disarms until released at the robot |
| `vendor.dora_nav.localization.get_pose` | status `pose` | `{"x", "y", "theta", "frame", "age_s"}`; an error when Dora Nav's pose is stale or Dora Nav does not answer |
| `vendor.dora_nav.localization.set_initial_pose` `{"pose": ...}` | `initialpose` | relocalization |
| `robot.heartbeat`, `robot.release_control`, `robot.get_capabilities` | — | as in the SPEC |

A goal is a motion: it holds the controller slot (`control_source`) and arms the heartbeat watchdog
until Dora Nav reports that it ended (SUCCEEDED, ABORTED, CANCELED, or replaced by another goal). If the
heartbeats stop during a goal, nav-base latches estop (`heartbeat_timeout`) and cancels the Dora Nav goal
(a controlled stop; Dora Nav stays armed).

Not in the navigation interface v1, so no longer advertised since 0.2.0: `base.set_velocity` (manual
driving goes through the robot vendor's own direct-control node) and `map.get_obstacles`.

## State stream

`state` at 5 Hz: `robot_id`, `pose`, `nav_status` (Dora Nav's goal state: `ACTIVE`, `SUCCEEDED`,
`ABORTED`, `CANCELED`, or null before the first goal), `estopped` / `estop_reason` (nav-base's latch, or
an e-stop on Dora Nav's side as `dora_nav:<reason>`), `controller_holder`, `seq`, and `dora_nav`
(`connected`, `armed`, `estop`, `goal`, `localization`, `stale`, `error`). When Dora Nav does not answer,
`pose` and `nav_status` are null and `dora_nav.error` says why. An e-stop raised at the robot also emits a
`safety_event` (`kind: estop`, `source: dora_nav`).

## Configuration (env)

| Variable | Default | |
|---|---|---|
| `ROBOT_ID` | required | the SPEC target id |
| `DORA_NAV_API` | `127.0.0.1:9999` | Dora Nav's application port; nav-base runs on the robot's computer |
| `DORA_NAV_TIMEOUT_S` | `1.0` | reply timeout per request |
| `WAYPOINTS_PATH` | `load_path.yml` | named poses for `go_to_named` |
| `HEARTBEAT_TIMEOUT_MS` | `1000` | `0` disables the deadman |

## Quick start (no robot)

```bash
pip install -e .
dora up
dora start examples/dataflow-standalone.yml
```

`examples/fake_dora_nav.py` stands in for Dora Nav: a toy navigation interface v1 with a point robot
(`nav_base_node/fake_dora_nav.py`, also used by the tests). `cmd_driver.py` plays a short octos script
(go_to_pose, go_to_named, stop, estop) and `printer.py` prints what nav-base answers.

On a robot, drop `fake_dora_nav`: run Dora Nav in its own dataflow, arm it at the robot, and point
`DORA_NAV_API` at its application port. nav-base off the robot is not covered yet: Dora Nav's Zenoh
gateway for the same interface is the planned transport.

## License

Apache-2.0 — see LICENSE.
