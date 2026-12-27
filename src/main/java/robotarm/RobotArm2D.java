package robotarm;

/**
 * A 2-link planar SCARA arm. All angles are in degrees.
 * q1 is measured from the x-axis, q2 is measured from link 1.
 *
 * For Part B (genetic algorithm), call:
 *     Matrix3 tip = arm.endEffectorMatrix(q1, q2);
 *     tip.getX(), tip.getY()
 */
public class RobotArm2D {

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

    public double getA1() {
        return a1;
    }

    public double getA2() {
        return a2;
    }
}
