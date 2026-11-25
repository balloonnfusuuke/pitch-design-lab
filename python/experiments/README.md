# Experiments

Attempts that were tried, measured, and reverted. Kept so the same ground is
not covered twice.

## iter24_elbow_free.patch

Against `9a06c9f` (iter23). Makes the elbow torque-driven instead of a tracking
servo: the net moment is a fixed flexion moment and the extension comes from
the proximal segments (Roach 2013). Six configurations were measured; all were
worse than iter23, so the patch was not applied.

| free from | flexion moment | elbow at release | varus 13.4 Hz | speed |
|---|---|---|---|---|
| 0.55T | 61 N·m | 27.2° | 103 N·m | 30.5 m/s |
| 0.55T | 72 N·m | 29.5° | 103 N·m | 30.2 m/s |
| 0.81T | 61 N·m | 44.7° | 206 N·m | 34.7 m/s |
| whole cycle | 61 N·m | 6.4° | 120 N·m | 15.8 m/s |
| whole cycle, direct torque | 61 N·m | 6.4° | 120 N·m | 15.8 m/s |
| from foot contact | 61 N·m | −5.8° | 276 N·m | 12.5 m/s |

iter23 for comparison: elbow 39.8° at release, varus 114 N·m, 38.3 m/s.

### Why it failed

Two separate causes, both measured.

1. **A joint range on the elbow is not usable.** Adding
   `range="0 2.62" limited="true"` put a `LIMIT_JOINT` row (`efc_type` 3,
   `efc_id` 13) on the elbow dof carrying 741 N·m, even though the joint sat at
   85°, well inside the range. Decomposing `qfrc_constraint` by `efc` row
   identified it; the ground contacts contributed nothing to the elbow. The
   committed model has no range on the elbow and the elbow dof's constraint
   force is 0.0 N·m.

2. **The reference pose itself needs more elbow torque than the muscles have.**
   With every joint acceleration set to zero, holding the reference pose at
   120–130 ms still needs −256 to −369 N·m at the elbow. That is the
   centrifugal term at the reference's shoulder angular velocity, and it is
   4–6× the 61 N·m flexion limit. So the reference's elbow curve is not
   something the elbow muscles can hold; it is the result of the proximal
   drive. Freeing the elbow therefore extends it as soon as the shoulder
   starts turning, which is far earlier than the reference's 106 ms.

Cause 2 has to be fixed in the reference's shoulder and trunk kinematics
before the elbow can be freed. That is the next piece of work.
