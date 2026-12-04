# robp_interfaces

Unchanged copy of the message package of the organizers' robot software, so that
`base_driver` (`edgeai_robot_bringup`) builds and is tested without the robot:

- source: https://github.com/KTH-CAS-UAV/robp_interfaces, commit 5fe7f98 (branch vt26,
  the submodule pinned by https://github.com/KTH-CAS-UAV/robp_robot vt26)
- licence: MIT, see `LICENSE`
- left out: `pixi.toml` (pixi-build manifest; this workspace builds with colcon) and the
  lint tests (`ament_lint_auto` is not in this environment); the messages are unchanged

`DutyCycles` goes to the motor node of `robp_phidgets`, `Encoders` comes from its encoder
node. The definitions must stay identical to the ones installed on the robots, otherwise
the two sides cannot exchange these messages.
