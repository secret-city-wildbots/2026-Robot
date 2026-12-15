package frc.robot.Utils;

import java.util.Optional;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/** Reconstructs a tag center in robot coordinates without estimating a field pose. */
public final class SingleTagVision {
    private static final String TAG_ID_KEY = "Single Tag/AprilTag ID";
    private static final String RIGHT_KEY = "Single Tag/Offset Right (m)";
    private static final String UP_KEY = "Single Tag/Offset Up (m)";
    // Positive depth goes behind the tag face (away from the camera, into the wall/goal).
    private static final String DEPTH_KEY = "Single Tag/Offset Depth (m)";
    // Off: with no offsets, use the hub shot (ball passes the hub opening height above the tag).
    // On: aim at the tag's actual measured center, so the ball hits the tag itself.
    private static final String AIM_AT_TAG_KEY = "Single Tag/Aim At Tag Center";
    // Starting values when the robot code boots; all still adjustable on the dashboard.
    static final double DEFAULT_RIGHT = 0.25;
    static final double DEFAULT_UP = 0.0;
    static final double DEFAULT_DEPTH = -0.45;
    static final boolean DEFAULT_AIM_AT_TAG = true;
    private static final long MAX_POSE_SKEW_US = 40_000;
    private static final int NEAREST_TAG = -1;
    private static final long MAX_FRAME_AGE_US = 200_000;
    private static final int VALUES_PER_TAG = 7;

    public record AimPoint(Translation3d position, boolean useMeasuredHeight) {}
    record PrimaryPose(int id, long poseTimestamp, long idTimestamp, double[] cameraSpace) {}
    private record Detection(Camera camera, int cameraIndex, int id, long timestamp, Translation3d center) {}

    record Camera(String name, Translation3d position, Rotation3d rotation) {}
    record Frame(Camera camera, long timestamp, double[] values) {}

    // Mounts from limelight_configs/Comp*Cam.vpr: forward, right, up, pitch-up, yaw-left.
    private static final Camera[] CAMERAS = {
        camera("front", -0.283, -0.254, 0.526, 20.0, 0.0),
        camera("back", -0.322, -0.102, 0.255, 20.0, 180.0),
        camera("left", -0.273, -0.331, 0.406, 23.6, 90.0),
        camera("right", -0.127, 0.322, 0.255, 20.0, -90.0)
    };

    private final DoubleArraySubscriber[] subscribers = new DoubleArraySubscriber[CAMERAS.length];
    private final DoubleArraySubscriber[] primaryPoses = new DoubleArraySubscriber[CAMERAS.length];
    private final DoubleArraySubscriber[] primaryTargets = new DoubleArraySubscriber[CAMERAS.length];
    private int filterId = Integer.MIN_VALUE;
    private String status = "Not run yet";
    private double lastCaptureSeconds = Double.NaN;

    /**
     * When the camera frame behind the last returned target was taken, in FPGA seconds: when the robot
     * received it, minus the Limelight's capture and processing latency.
     */
    public double getLastCaptureSeconds() {
        return lastCaptureSeconds;
    }

    /** Why the last readTarget() did or didn't produce a target, for the dashboard. */
    public String getStatus() {
        return status;
    }

    public SingleTagVision() {
        SmartDashboard.setDefaultNumber(TAG_ID_KEY, NEAREST_TAG);
        SmartDashboard.setDefaultNumber(RIGHT_KEY, DEFAULT_RIGHT);
        SmartDashboard.setDefaultNumber(UP_KEY, DEFAULT_UP);
        SmartDashboard.setDefaultNumber(DEPTH_KEY, DEFAULT_DEPTH);
        SmartDashboard.setDefaultBoolean(AIM_AT_TAG_KEY, DEFAULT_AIM_AT_TAG);
        for (int i = 0; i < CAMERAS.length; i++) {
            subscribers[i] = subscribe(CAMERAS[i], "rawfiducials");
            primaryPoses[i] = subscribe(CAMERAS[i], "targetpose_cameraspace");
            primaryTargets[i] = subscribe(CAMERAS[i], "t2d");
        }
    }

    private static DoubleArraySubscriber subscribe(Camera camera, String topic) {
        return LimelightHelpers.getLimelightNTTable(camera.name()).getDoubleArrayTopic(topic)
            .subscribe(new double[0], PubSubOption.keepDuplicates(true), PubSubOption.periodic(0.02));
    }

    public Optional<AimPoint> readTarget() {
        // -1 selects the closest visible tag; a nonnegative ID restricts targeting.
        double configured = SmartDashboard.getNumber(TAG_ID_KEY, NEAREST_TAG);
        if (configured < NEAREST_TAG || configured > Integer.MAX_VALUE || configured != Math.rint(configured)) {
            status = "Bad AprilTag ID setting (use -1 or a whole tag number)";
            return Optional.empty();
        }
        int id = (int) configured;
        if (id != filterId) {
            for (Camera camera : CAMERAS) {
                LimelightHelpers.SetFiducialIDFiltersOverride(camera.name(), id == NEAREST_TAG ? new int[0] : new int[] {id});
            }
            filterId = id;
        }

        double right = SmartDashboard.getNumber(RIGHT_KEY, DEFAULT_RIGHT);
        double up = SmartDashboard.getNumber(UP_KEY, DEFAULT_UP);
        double depth = SmartDashboard.getNumber(DEPTH_KEY, DEFAULT_DEPTH);
        if (!Double.isFinite(right) || !Double.isFinite(up) || !Double.isFinite(depth)) {
            status = "Bad offset setting";
            return Optional.empty();
        }

        Frame[] frames = new Frame[CAMERAS.length];
        for (int i = 0; i < CAMERAS.length; i++) {
            var sample = subscribers[i].getAtomic();
            frames[i] = new Frame(CAMERAS[i], sample.timestamp, sample.value);
        }
        var selected = nearestDetection(id, NetworkTablesJNI.now(), frames);
        if (selected.isEmpty()) {
            status = id == NEAREST_TAG ? "No fresh tag from any Limelight" : "Tag " + id + " not seen by any Limelight";
            return Optional.empty();
        }
        var tag = selected.get();
        double latencyMs = LimelightHelpers.getLatency_Pipeline(tag.camera().name())
            + LimelightHelpers.getLatency_Capture(tag.camera().name());
        lastCaptureSeconds = tag.timestamp() / 1e6 - (Double.isFinite(latencyMs) ? latencyMs / 1000.0 : 0);
        if (right == 0 && up == 0 && depth == 0) {
            status = "Tag " + tag.id() + " on " + tag.camera().name();
            return Optional.of(new AimPoint(tag.center(), SmartDashboard.getBoolean(AIM_AT_TAG_KEY, DEFAULT_AIM_AT_TAG)));
        }

        // Raw fiducials select the tag, but only the primary target has a camera-space rotation.
        var pose = primaryPoses[tag.cameraIndex()].getAtomic();
        var target = primaryTargets[tag.cameraIndex()].getAtomic();
        if (target.value.length < 10 || target.value[0] != 1 || target.value[9] != tag.id()) {
            status = "Offsets set, but tag " + tag.id() + " isn't " + tag.camera().name()
                + "'s primary target (set Offsets to 0, or pick this tag's ID)";
            return Optional.empty();
        }
        var point = offsetPoint(tag.camera(), tag.center(), tag.id(), tag.timestamp(), NetworkTablesJNI.now(),
            new PrimaryPose(tag.id(), pose.timestamp, target.timestamp, pose.value), right, up, depth);
        status = point.isPresent()
            ? "Tag " + tag.id() + " on " + tag.camera().name() + " with offsets"
            : "Offsets set, but " + tag.camera().name() + "'s 3D tag pose is stale or missing (enable 3D on the pipeline)";
        return point.map(p -> new AimPoint(p, true));
    }

    static Optional<Translation3d> nearest(int id, long now, Frame... frames) {
        return nearestDetection(id, now, frames).map(Detection::center);
    }

    private static Optional<Detection> nearestDetection(int id, long now, Frame... frames) {
        if (id < NEAREST_TAG) return Optional.empty();
        Detection best = null;
        double bestDistance = Double.POSITIVE_INFINITY;
        for (int cameraIndex = 0; cameraIndex < frames.length; cameraIndex++) {
            Frame frame = frames[cameraIndex];
            double[] data = frame.values();
            long age = now - frame.timestamp();
            if (frame.timestamp() <= 0 || age < 0 || age > MAX_FRAME_AGE_US
                    || data.length % VALUES_PER_TAG != 0) continue;

            for (int i = 0; i < data.length; i += VALUES_PER_TAG) {
                double observedId = data[i];
                if (observedId < 0 || observedId > Integer.MAX_VALUE || observedId != Math.rint(observedId)
                        || (id != NEAREST_TAG && observedId != id)) continue;
                double tx = data[i + 1];
                double ty = data[i + 2];
                double range = data[i + 4];
                if (!Double.isFinite(tx) || !Double.isFinite(ty) || Math.abs(tx) >= 90
                        || Math.abs(ty) >= 90 || !Double.isFinite(range) || range <= 0) continue;

                // Raw tx is right-positive; WPILib is left-positive. Scale the ray to slant range.
                var ray = new Translation3d(1, -Math.tan(Math.toRadians(tx)), Math.tan(Math.toRadians(ty)));
                var tag = ray.times(range / ray.getNorm()).rotateBy(frame.camera().rotation())
                    .plus(frame.camera().position());
                double distance = tag.getNorm();
                if (distance < bestDistance) {
                    best = new Detection(frame.camera(), cameraIndex, (int) observedId, frame.timestamp(), tag);
                    bestDistance = distance;
                }
            }
        }
        return Optional.ofNullable(best);
    }

    static Optional<Translation3d> offsetPoint(Camera camera, Translation3d rawCenter, int id,
            long rawTimestamp, long now, PrimaryPose primary, double right, double up, double depth) {
        if (id != primary.id() || !coherent(rawTimestamp, primary.poseTimestamp(), now)
                || !coherent(rawTimestamp, primary.idTimestamp(), now)
                || !coherent(primary.idTimestamp(), primary.poseTimestamp(), now)
                || !Double.isFinite(right) || !Double.isFinite(up) || !Double.isFinite(depth)) return Optional.empty();
        double[] pose = primary.cameraSpace();
        if (pose.length < 6 || !(pose[2] > 0)) return Optional.empty();
        for (int i = 0; i < 6; i++) {
            if (!Double.isFinite(pose[i])) return Optional.empty();
        }

        // Limelight camera space = right, down, forward. Its rotation values are
        // pitch about camera X, yaw about camera Y, and roll about camera Z.
        // In the tag's frame X is right, Y is down, and Z points out the back of the tag.
        var cameraCenter = new Translation3d(pose[0], pose[1], pose[2]);
        if (cameraToRobot(camera, cameraCenter).getDistance(rawCenter) > 0.25) return Optional.empty();
        var tagRotation = new Rotation3d(Math.toRadians(pose[3]), Math.toRadians(pose[4]), Math.toRadians(pose[5]));
        var cameraOffset = new Translation3d(right, -up, depth).rotateBy(tagRotation);
        return Optional.of(cameraToRobot(camera, cameraCenter.plus(cameraOffset)));
    }

    private static boolean coherent(long first, long second, long now) {
        return first > 0 && second > 0 && first <= now && second <= now
            && now - first <= MAX_FRAME_AGE_US && now - second <= MAX_FRAME_AGE_US
            && Math.abs(first - second) <= MAX_POSE_SKEW_US;
    }

    private static Translation3d cameraToRobot(Camera camera, Translation3d point) {
        return new Translation3d(point.getZ(), -point.getX(), -point.getY())
            .rotateBy(camera.rotation()).plus(camera.position());
    }

    private static Camera camera(String name, double forward, double right, double up,
            double pitchUp, double yawLeft) {
        return new Camera("limelight-" + name, new Translation3d(forward, -right, up),
            new Rotation3d(0, -Math.toRadians(pitchUp), Math.toRadians(yawLeft)));
    }
}
