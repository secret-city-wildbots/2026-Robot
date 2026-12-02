package frc.robot.Utils.simulation;

import static edu.wpi.first.units.Units.Seconds;
import static frc.robot.Utils.simulation.BasketballArena.NET_BOTTOM_RADIUS;
import static frc.robot.Utils.simulation.BasketballArena.NET_BOTTOM_Z;
import static frc.robot.Utils.simulation.BasketballArena.RIM_RADIUS;
import static frc.robot.Utils.simulation.BasketballArena.RIM_TUBE_RADIUS;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.Queue;
import java.util.concurrent.ConcurrentLinkedQueue;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.gamepieces.GamePieceOnFieldSimulation;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;

import frc.robot.Constants.BasketballConstants;
import frc.robot.Utils.simulation.BasketballArena.Box;

/**
 * 3D flight of shot Fuel: gravity plus bounces off the backboards, rims, nets, stands, benches and walls.
 * <p>
 * maple-sim's own projectiles fly a fixed parabola and can't bounce, so shots live here until they
 * settle on the floor, then they're handed back to maple-sim as normal rolling Fuel the intake can grab.
 * <p>
 * Runs inside the arena's physics step (2 ms), so every method here works under the arena's lock.
 */
public class BallFlightSim implements SimulatedArena.Simulatable {
    private static final double GRAVITY = 9.81;
    private static final double BALL_RADIUS = 0.075; // Fuel is 15 cm across

    // Coefficients of restitution: how much speed survives a bounce, along the contact normal
    private static final double FLOOR_COR = 0.5;
    private static final double BACKBOARD_COR = 0.6;
    private static final double RIM_COR = 0.5;
    private static final double OBSTACLE_COR = 0.4;
    private static final double WALL_COR = 0.5;
    private static final double NET_COR = 0.1;
    // Fraction of the sliding speed kept on each bounce
    private static final double BOUNCE_FRICTION = 0.85;
    // A floor bounce slower than this ends the flight and the ball starts rolling in maple-sim
    private static final double SETTLE_SPEED = 1.0;
    // How fast the net soaks up a made ball's sideways speed, 1/s
    private static final double NET_DRAG = 8.0;
    private static final double MAX_FLIGHT_TIME = 15.0;

    /** What the shooter was doing when a ball was launched */
    public record ShotSettings(double distance_m, double rps, double hoodDegrees) {}

    /** How a shot turned out, reported once the ball is done */
    public record ShotResult(
        ShotSettings settings,
        String result,          // SWISH, BANK or MISS
        boolean hitBackboard,
        boolean hitRim,
        double peakHeight_m,
        double timeToHoop_s     // launch until it first reached the hoop (board hit or dropping past rim height near it), NaN if never
    ) {}

    private static class Ball {
        double x, y, z, vx, vy, vz;
        double age = 0.0;
        int netIndex = -1; // which rim's net the ball is dropping through, -1 for none
        boolean scored = false;
        boolean resting = false; // came to rest on top of a bench or bin
        final ShotSettings settings;
        boolean hitBackboard = false, hitRim = false;
        double peakZ, timeToHoop = Double.NaN;

        Ball(Translation3d position, Translation3d velocity, ShotSettings settings) {
            x = position.getX(); y = position.getY(); z = position.getZ();
            vx = velocity.getX(); vy = velocity.getY(); vz = velocity.getZ();
            peakZ = z;
            this.settings = settings;
        }

        void markAtHoop() {
            if (Double.isNaN(timeToHoop)) timeToHoop = age;
        }
    }

    private final SimulatedArena arena;
    private final List<Ball> balls = new ArrayList<>();
    // Filled on the physics thread, drained by the robot thread
    private final Queue<ShotResult> results = new ConcurrentLinkedQueue<>();
    // Index 0 is the blue hoop, 1 is the red hoop
    private final Translation3d[] rims = {BasketballConstants.blueRim, BasketballConstants.redRim};
    private int shots = 0, blueMakes = 0, redMakes = 0, misses = 0;

    public BallFlightSim(SimulatedArena arena) {
        this.arena = arena;
    }

    /** Adds a shot ball, position and velocity in field coordinates. */
    public void launch(Translation3d position, Translation3d velocity, ShotSettings settings) {
        synchronized (arena) {
            balls.add(new Ball(position, velocity, settings));
            shots++;
        }
    }

    /** @return the next finished shot, or null if none are waiting */
    public ShotResult pollResult() {
        return results.poll();
    }

    private void finish(Ball b) {
        String result = !b.scored ? "MISS" : (b.hitBackboard ? "BANK" : "SWISH");
        if (!b.scored) misses++;
        results.add(new ShotResult(b.settings, result, b.hitBackboard, b.hitRim, b.peakZ, b.timeToHoop));
    }

    /** Removes every flying ball and zeroes the stats. */
    public void clear() {
        synchronized (arena) {
            balls.clear();
            results.clear();
            shots = blueMakes = redMakes = misses = 0;
        }
    }

    public List<Pose3d> getPoses() {
        synchronized (arena) {
            List<Pose3d> poses = new ArrayList<>(balls.size());
            for (Ball b : balls) poses.add(new Pose3d(b.x, b.y, b.z, Rotation3d.kZero));
            return poses;
        }
    }

    public int getShots() { synchronized (arena) { return shots; } }
    public int getBlueMakes() { synchronized (arena) { return blueMakes; } }
    public int getRedMakes() { synchronized (arena) { return redMakes; } }
    public int getMisses() { synchronized (arena) { return misses; } }

    @Override
    public void simulationSubTick(int subTickNum) {
        double dt = SimulatedArena.getSimulationDt().in(Seconds);
        Iterator<Ball> it = balls.iterator();
        while (it.hasNext()) {
            Ball b = it.next();
            if (!b.resting && step(b, dt)) it.remove();
        }
    }

    /** @return true once the ball has landed and been handed to maple-sim */
    private boolean step(Ball b, double dt) {
        b.age += dt;
        double prevZ = b.z;
        b.vz -= GRAVITY * dt;
        b.x += b.vx * dt;
        b.y += b.vy * dt;
        b.z += b.vz * dt;
        b.peakZ = Math.max(b.peakZ, b.z);

        boolean supported = false;
        for (Box box : BasketballArena.BACKBOARDS) {
            if (collideBox(b, box, BACKBOARD_COR) || touching(b, box)) {
                b.hitBackboard = true;
                b.markAtHoop();
            }
        }
        for (Box box : BasketballArena.STAND_ARMS) collideBox(b, box, OBSTACLE_COR);
        for (Box box : BasketballArena.FLOOR_OBSTACLES) supported |= collideBox(b, box, OBSTACLE_COR);
        for (int i = 0; i < rims.length; i++) {
            if (collideRim(b, rims[i])) b.hitRim = true;
            netAndScore(b, i, prevZ, dt);
            // Dropping past rim height close to the hoop counts as "reached the hoop" for the airtime
            if (prevZ >= rims[i].getZ() && b.z < rims[i].getZ()
                    && Math.hypot(b.x - rims[i].getX(), b.y - rims[i].getY()) < 1.0) {
                b.markAtHoop();
            }
        }
        collideWalls(b);

        boolean onFloor = false;
        if (b.z < BALL_RADIUS) {
            b.z = BALL_RADIUS;
            bounce(b, 0, 0, 1, FLOOR_COR);
            onFloor = true;
        }

        if ((onFloor && Math.abs(b.vz) < SETTLE_SPEED) || b.age > MAX_FLIGHT_TIME) {
            finish(b);
            arena.addGamePiece(new GamePieceOnFieldSimulation(
                RebuiltFuelOnField.REBUILT_FUEL_INFO,
                () -> BALL_RADIUS,
                new Pose2d(b.x, b.y, Rotation2d.kZero),
                new Translation2d(b.vx, b.vy)));
            return true;
        }

        if (supported && Math.hypot(Math.hypot(b.vx, b.vy), b.vz) < 0.2) {
            b.resting = true;
            finish(b);
        }
        return false;
    }

    /** Reflects the part of the ball's velocity going into a surface with normal n, and scrubs some of the slide. */
    private static void bounce(Ball b, double nx, double ny, double nz, double cor) {
        double vn = b.vx * nx + b.vy * ny + b.vz * nz;
        if (vn >= 0) return;
        double tx = b.vx - vn * nx, ty = b.vy - vn * ny, tz = b.vz - vn * nz;
        b.vx = tx * BOUNCE_FRICTION - cor * vn * nx;
        b.vy = ty * BOUNCE_FRICTION - cor * vn * ny;
        b.vz = tz * BOUNCE_FRICTION - cor * vn * nz;
    }

    /** @return true if the ball is sitting on top of the box */
    private static boolean collideBox(Ball b, Box box, double cor) {
        double dx = b.x - MathUtil.clamp(b.x, box.minX(), box.maxX());
        double dy = b.y - MathUtil.clamp(b.y, box.minY(), box.maxY());
        double dz = b.z - MathUtil.clamp(b.z, box.minZ(), box.maxZ());
        double d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= BALL_RADIUS * BALL_RADIUS) return false;

        double nx = 0, ny = 0, nz = 0, depth;
        if (d2 > 1e-12) {
            double d = Math.sqrt(d2);
            nx = dx / d; ny = dy / d; nz = dz / d;
            depth = BALL_RADIUS - d;
        } else {
            // Center ended up inside the box: push it out through the closest face
            double[] pen = {
                b.x - box.minX(), box.maxX() - b.x,
                b.y - box.minY(), box.maxY() - b.y,
                b.z - box.minZ(), box.maxZ() - b.z};
            int k = 0;
            for (int i = 1; i < pen.length; i++) if (pen[i] < pen[k]) k = i;
            if (k < 2) nx = (k == 0) ? -1 : 1;
            else if (k < 4) ny = (k == 2) ? -1 : 1;
            else nz = (k == 4) ? -1 : 1;
            depth = pen[k] + BALL_RADIUS;
        }
        b.x += nx * depth;
        b.y += ny * depth;
        b.z += nz * depth;
        bounce(b, nx, ny, nz, cor);
        return nz > 0.7;
    }

    /** True if the ball is resting against the box's surface (collideBox already pushed it out to exactly touching). */
    private static boolean touching(Ball b, Box box) {
        double dx = b.x - MathUtil.clamp(b.x, box.minX(), box.maxX());
        double dy = b.y - MathUtil.clamp(b.y, box.minY(), box.maxY());
        double dz = b.z - MathUtil.clamp(b.z, box.minZ(), box.maxZ());
        return dx * dx + dy * dy + dz * dz <= (BALL_RADIUS + 1e-6) * (BALL_RADIUS + 1e-6);
    }

    /** The rim is a thin ring (torus) around the hoop center. @return true on contact */
    private static boolean collideRim(Ball b, Translation3d rim) {
        double minDist = BALL_RADIUS + RIM_TUBE_RADIUS;
        double dz = b.z - rim.getZ();
        if (Math.abs(dz) > minDist) return false;
        double hx = b.x - rim.getX(), hy = b.y - rim.getY();
        double rho = Math.hypot(hx, hy);
        if (Math.abs(rho - RIM_RADIUS) > minDist) return false;

        // Closest point on the rim's ring to the ball's center
        double cx = rim.getX() + (rho > 1e-9 ? hx / rho : 1) * RIM_RADIUS;
        double cy = rim.getY() + (rho > 1e-9 ? hy / rho : 0) * RIM_RADIUS;
        double dx = b.x - cx, dy = b.y - cy;
        double d = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (d >= minDist || d < 1e-9) return false;

        double nx = dx / d, ny = dy / d, nz = dz / d;
        b.x = cx + nx * minDist;
        b.y = cy + ny * minDist;
        b.z = rim.getZ() + nz * minDist;
        bounce(b, nx, ny, nz, RIM_COR);
        return true;
    }

    private static double netRadiusAt(double z, double rimZ) {
        double t = MathUtil.clamp((z - NET_BOTTOM_Z) / (rimZ - NET_BOTTOM_Z), 0, 1);
        return NET_BOTTOM_RADIUS + t * (RIM_RADIUS - NET_BOTTOM_RADIUS);
    }

    /** Counts a make when the ball drops through the rim, then lets the net slow it down and hold it in. */
    private void netAndScore(Ball b, int rimIndex, double prevZ, double dt) {
        Translation3d rim = rims[rimIndex];
        double hx = b.x - rim.getX(), hy = b.y - rim.getY();
        double rho = Math.hypot(hx, hy);

        if (b.netIndex != rimIndex && prevZ >= rim.getZ() && b.z < rim.getZ() && rho < RIM_RADIUS) {
            b.netIndex = rimIndex;
            if (!b.scored) {
                b.scored = true;
                if (rimIndex == 0) blueMakes++;
                else redMakes++;
            }
        }
        if (b.z > rim.getZ() || b.z < NET_BOTTOM_Z) {
            if (b.z < NET_BOTTOM_Z && b.netIndex == rimIndex) b.netIndex = -1; // dropped out the bottom of the net
            return;
        }

        double netRadius = netRadiusAt(b.z, rim.getZ());
        if (b.netIndex == rimIndex) {
            double keep = Math.exp(-NET_DRAG * dt);
            b.vx *= keep;
            b.vy *= keep;
            double allowed = netRadius - BALL_RADIUS / 2;
            if (rho > allowed && rho > 1e-9) {
                b.x = rim.getX() + hx / rho * allowed;
                b.y = rim.getY() + hy / rho * allowed;
                bounce(b, -hx / rho, -hy / rho, 0, NET_COR);
            }
        } else if (rho < netRadius + BALL_RADIUS && rho > netRadius - BALL_RADIUS && rho > 1e-9) {
            // Brushing the outside of the net
            b.x = rim.getX() + hx / rho * (netRadius + BALL_RADIUS);
            b.y = rim.getY() + hy / rho * (netRadius + BALL_RADIUS);
            bounce(b, hx / rho, hy / rho, 0, NET_COR);
        }
    }

    private static void collideWalls(Ball b) {
        if (b.x < BasketballArena.WALL_MIN_X + BALL_RADIUS) {
            b.x = BasketballArena.WALL_MIN_X + BALL_RADIUS;
            bounce(b, 1, 0, 0, WALL_COR);
        } else if (b.x > BasketballArena.WALL_MAX_X - BALL_RADIUS) {
            b.x = BasketballArena.WALL_MAX_X - BALL_RADIUS;
            bounce(b, -1, 0, 0, WALL_COR);
        }
        if (b.y < BasketballArena.WALL_MIN_Y + BALL_RADIUS) {
            b.y = BasketballArena.WALL_MIN_Y + BALL_RADIUS;
            bounce(b, 0, 1, 0, WALL_COR);
        } else if (b.y > BasketballArena.WALL_MAX_Y - BALL_RADIUS) {
            b.y = BasketballArena.WALL_MAX_Y - BALL_RADIUS;
            bounce(b, 0, -1, 0, WALL_COR);
        }
    }
}
