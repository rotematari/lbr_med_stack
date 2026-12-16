# Named poses added to the med7 MoveIt config

`swing-home.patch` adds the named pose `swing_home` to
`lbr_fri_ros2_stack/lbr_moveit_config/med7_moveit_config/config/med7.srdf`:
A1..A7 = 0, 0, 0, -90, 0, 90, 90 deg. It is the start pose of the cable swing in the
y-z plane (A5 swings about it). Chosen by Rotem at the robot, 16 December 2026.

Apply from `src/lbr_fri_ros2_stack`:

```bash
git apply ../../patches/moveit-named-poses/swing-home.patch
```

The installed `med7_moveit_config` links to the source file, so a restart of MoveIt
(`lbr-motion/tools/moveit_up.sh`) picks it up without a rebuild.
