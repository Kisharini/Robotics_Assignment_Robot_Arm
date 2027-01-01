package robotarm;

/**
 * A 2-link planar SCARA arm, used by both Part A and Part B.
 * q1 is measured from the x-axis, q2 is measured from link 1.
 *
 * The matrix methods take degrees (Part A, the screen).
 * forwardKinematics and clampAngle take radians (Part B, the genetic algorithm).
 */
public class RobotArm2D {

    /** Joint limits for the genetic algorithm, in radians. */
    public static final double MIN_ANGLE = -Math.PI;
    public static final double MAX_ANGLE = Math.PI;

    private final double a1;
    private final double a2;

    public RobotArm2D(double a1, double a2) {
        if (!(a1 > 0) || !(a2 > 0) || Double.isInfinite(a1) || Double.isInfinite(a2)) {
            throw new IllegalArgumentException("Arm lengths must be greater than 0.");
        }
        this.a1 = a1;
        this.a2 = a2;
    }

    /** One link: rotate first, then move along the arm. T = Rot(q) x Trans(a, 0). */
    private static Matrix3 linkMatrix(double q, double a) {
        return Matrix3.rotation(q).multiply(Matrix3.translation(a, 0));
    }

    /** T_AB: frame {B} (second joint) seen from the base frame {A}. */
    public Matrix3 link1Matrix(double q1) {
        return linkMatrix(q1, a1);
    }

    /** T_BC: frame {C} (end-effector) seen from frame {B}. */
    public Matrix3 link2Matrix(double q2) {
        return linkMatrix(q2, a2);
    }

    /** T_AC = T_AB x T_BC: end-effector seen from the base. */
    public Matrix3 endEffectorMatrix(double q1, double q2) {
        return link1Matrix(q1).multiply(link2Matrix(q2));
    }

    /** End-effector position for angles in radians. Uses the same matrices as Part A. */
    public Point2D forwardKinematics(double q1, double q2) {
        Matrix3 tip = endEffectorMatrix(Math.toDegrees(q1), Math.toDegrees(q2));
        return new Point2D(tip.getX(), tip.getY());
    }

    /** Wraps an angle in radians into the range -PI to PI. */
    public double clampAngle(double angle) {
        double wrapped = (angle + Math.PI) % (2.0 * Math.PI);
        if (wrapped < 0.0) wrapped += 2.0 * Math.PI;
        return wrapped - Math.PI;
    }

    /** True if the target is not too far from the base and not too close to it. */
    public boolean canReach(Point2D target) {
        double distance = Math.hypot(target.x(), target.y());
        return distance <= a1 + a2 && distance >= Math.abs(a1 - a2);
    }

    public double getA1() {
        return a1;
    }

    public double getA2() {
        return a2;
    }
}
