package frc.robot.Utils.simulation;

import java.util.List;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

import frc.robot.Constants.BasketballConstants;

/**
 * maple-sim arena for the gym in the AdvantageScope "Basketball Court" model.
 * <p>
 * Every number here was measured from that model.glb, in WPILib blue-origin field coordinates
 * (court corner at 0,0; the court is 25.60 x 15.24 m and the gym walls sit outside it).
 */
public class BasketballArena extends SimulatedArena {

    /** Axis-aligned box in field coordinates, in meters. */
    public record Box(double minX, double maxX, double minY, double maxY, double minZ, double maxZ) {
        Pose2d center2d() {
            return new Pose2d((minX + maxX) / 2, (minY + maxY) / 2, Rotation2d.kZero);
        }
    }

    /* Inner faces of the gym walls (0.5 m tall, netting above them) */
    public static final double WALL_MIN_X = -4.118;
    public static final double WALL_MAX_X = 29.451;
    public static final double WALL_MIN_Y = -3.548;
    public static final double WALL_MAX_Y = 18.739;

    /* Things on the floor the robot and the balls both bump into */
    public static final List<Box> FLOOR_OBSTACLES = List.of(
        // Basketball stand poles behind each baseline
        new Box(-0.673, -0.547, 7.558, 7.682, 0.0, 2.693),
        new Box(26.150, 26.276, 7.558, 7.682, 0.0, 2.693),
        // Benches behind the baselines
        new Box(-3.464, -2.929, -0.649, 3.414, 0.0, 0.655),
        new Box(-3.464, -2.929, 11.777, 15.840, 0.0, 0.655),
        new Box(28.262, 28.798, -0.649, 3.414, 0.0, 0.655),
        new Box(28.262, 28.798, 11.777, 15.840, 0.0, 0.655),
        // Benches along the sidelines
        new Box(3.359, 7.640, -2.993, -2.485, 0.0, 0.655),
        new Box(3.359, 7.640, 17.676, 18.184, 0.0, 0.655),
        new Box(17.072, 21.353, -2.993, -2.485, 0.0, 0.655),
        new Box(17.694, 21.975, 17.676, 18.184, 0.0, 0.655),
        // Trash bins
        new Box(1.473, 2.097, -3.030, -2.437, 0.0, 0.869),
        new Box(1.473, 2.097, 17.628, 18.222, 0.0, 0.869),
        new Box(23.237, 23.861, -3.030, -2.437, 0.0, 0.869),
        new Box(23.237, 23.861, 17.628, 18.222, 0.0, 0.869),
        // Light pillars
        new Box(0.719, 0.968, -3.022, -2.782, 0.0, 9.057),
        new Box(0.719, 0.968, 17.974, 18.213, 0.0, 9.057),
        new Box(24.366, 24.615, -3.022, -2.782, 0.0, 9.057),
        new Box(24.366, 24.615, 17.974, 18.213, 0.0, 9.057)
    );

    /* Things up in the air only flying balls can hit */
    public static final List<Box> BACKBOARDS = List.of(
        new Box(1.145, 1.226, 6.756, 8.484, 2.823, 3.782),
        new Box(24.378, 24.458, 6.756, 8.484, 2.823, 3.782)
    );
    public static final List<Box> STAND_ARMS = List.of(
        new Box(-0.673, 1.145, 7.557, 7.683, 2.693, 3.068),
        new Box(24.458, 26.276, 7.557, 7.683, 2.693, 3.068)
    );

    /* Rim and net, both hoops share these sizes */
    public static final double RIM_RADIUS = 0.33;
    public static final double RIM_TUBE_RADIUS = 0.008;
    public static final double NET_BOTTOM_Z = 2.604;
    public static final double NET_BOTTOM_RADIUS = 0.23;

    /* Fuel placed at center court: a GRID x GRID square */
    private static final int FUEL_GRID = 10;
    private static final double FUEL_SPACING = 0.2;

    public final BallFlightSim ballFlight;

    public BasketballArena() {
        super(new BasketballFieldMap());
        physicsWorld.getSettings().setMinimumAtRestTime(0.02);
        ballFlight = new BallFlightSim(this);
        addCustomSimulation(ballFlight);
    }

    @Override
    public void placeGamePiecesOnField() {
        ballFlight.clear();
        double start = -(FUEL_GRID - 1) * FUEL_SPACING / 2;
        for (int i = 0; i < FUEL_GRID; i++) {
            for (int j = 0; j < FUEL_GRID; j++) {
                addGamePiece(new RebuiltFuelOnField(new Translation2d(
                    BasketballConstants.courtLength_m / 2 + start + i * FUEL_SPACING,
                    BasketballConstants.courtWidth_m / 2 + start + j * FUEL_SPACING)));
            }
        }
    }

    /** Every Fuel on the field, rolling or flying. Callers must hold this arena's lock. */
    public Pose3d[] getFuelPoses() {
        List<Pose3d> poses = getGamePiecesPosesByType("Fuel");
        poses.addAll(ballFlight.getPoses());
        return poses.toArray(Pose3d[]::new);
    }

    private static class BasketballFieldMap extends FieldMap {
        BasketballFieldMap() {
            Translation2d bottomLeft = new Translation2d(WALL_MIN_X, WALL_MIN_Y);
            Translation2d bottomRight = new Translation2d(WALL_MAX_X, WALL_MIN_Y);
            Translation2d topRight = new Translation2d(WALL_MAX_X, WALL_MAX_Y);
            Translation2d topLeft = new Translation2d(WALL_MIN_X, WALL_MAX_Y);
            addBorderLine(bottomLeft, bottomRight);
            addBorderLine(bottomRight, topRight);
            addBorderLine(topRight, topLeft);
            addBorderLine(topLeft, bottomLeft);

            for (Box box : FLOOR_OBSTACLES) {
                addRectangularObstacle(box.maxX() - box.minX(), box.maxY() - box.minY(), box.center2d());
            }
        }
    }
}
