# This is our 2026 Robot
`#TVARobotics`

## Single-tag aiming offsets

In SmartDashboard, leave **Single Tag/AprilTag ID** at `-1` for the nearest tag,
or enter a tag ID. Set **Single Tag/Offset Right (m)** and **Single Tag/Offset Up (m)**
relative to the printed face of that tag, as viewed head-on. Negative values mean
left or down. For example, `Right = 0`, `Up = 1` aims one meter above its center.
**Single Tag/Offset Depth (m)** moves the point along the tag's facing direction: positive goes behind
the tag face, negative comes out toward the robot. They start at Right `0.25`, Up `0`, Depth `-0.45`
(set in `SingleTagVision.java`). With all three at `0`, **Single Tag/Aim At Tag Center** (on by
default) aims at the tag itself; turn it off to use the WVROX hub-opening shot instead.

With an offset active, the winning Limelight must also provide a fresh 3D pose for
that same tag as its primary target. The robot won't feed without a valid shot.
Enable AprilTag 3D processing on the Limelight pipeline; JSON output is not needed.
Height adjustment is estimated from the WVROX hub calibration. Check the commanded
setpoints with the feeder disabled before testing, and verify the trajectory on hardware.
