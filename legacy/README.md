# Legacy files

This directory is reference-only.

- `vision/wt_openmv_vision`: the previous vision implementation. It is not functional and is intentionally outside `src/`, so catkin will not build it.
- `navigation/`: old vision-dependent safe navigation launch files.
- `start_navigation_safe*.sh`: old safety startup scripts.

Do not copy these back into `src/` until the vision and safety logic has been rewritten and validated.
