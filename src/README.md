# ROS 2 workspace

The seven ROS package identifiers retain their original API names. The
[architecture guide](docs/architecture/ros.md) describes the packages and
the desktop and integration runtime graphs. Workspace scripts are in
`scripts/`. Build output, logs, and the installed overlay are ignored under
`src/.workspace/`.

`planar_scara_test` installs the desktop bring-up and diagnostics launches
and diagnostic RViz configuration. The hardware supervisor and its launcher
are under `scara_hardware_bridge`. The [integration guide](docs/integration.md)
covers commissioning and the [simulation guide](planar_scara_test/docs/simulation.md)
covers the mock controller workflow.
