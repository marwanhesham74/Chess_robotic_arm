# Preparation status

Performed this session: source inspection, baseline history identification, external source backup, clean source copy excluding Python caches and .bak files, initial documentation. Backup: /tmp/planar_test_ws_before_finalize_20261212.tar.gz (source and existing backups; excludes build/install/log).

Current replacement-checkout verification: clean Humble build completed for all seven packages; firmware compiled for Arduino UNO (5280 bytes flash, 1234 bytes static SRAM; 814 bytes remain for stack/heap). Python syntax and actual Xacro/model expansion passed. Mathematical XY IK reproduced 64/64 for each arm. Bridge conversion tests: 2 passed with PYTEST_DISABLE_PLUGIN_AUTOLOAD=1; installed launch_testing plugin is incompatible with the local pytest version. No hardware commands were sent.

Not validated: physical travel, collision-free reachability for every square, powered hardware, Jazzy, hard real-time synchronization. Cancellation/timeout and buffered execution require additional runtime regression coverage. Simulation launch smoke-test output is recorded in the preparation session; do not interpret mathematical IK as physical reachability.

Audit: buffer is statically limited to 128 six-byte segments (768 bytes). Timer1 and 300 pulses/s enforcement are present. Remaining static SRAM is limited; stack high-water usage has not been measured. No serial-loss hardware watchdog was found in the firmware; buffered motion can continue after host disconnection. Physical emergency stop remains required. Estimated/open-loop position does not constitute measured feedback. No motor-control behavior was altered during repository preparation.
