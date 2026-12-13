# Pinned simulation dependency fixes

`ros_gz_pose_sample_time.patch` preserves the `Pose_V` envelope timestamp when
individual poses have no timestamp. Gazebo SceneBroadcaster uses that shared
measurement stamp; the pinned Humble bridge otherwise loses it during TF conversion.
A per-pose stamp, when present, takes priority.

Sim build profiles apply this patch idempotently through
`scripts/apply_sim_patches.sh`. For a fresh checkout built directly with colcon,
run `bash scripts/apply_sim_patches.sh` before building `ros_gz_bridge`.
Real-only builds do not apply or depend on this patch.
