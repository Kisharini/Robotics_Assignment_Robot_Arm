package robotarm;

/** Prints the matrices and compares them with the trigonometry formula. */
public class FKCheck {

    public static void main(String[] args) {
        check(30, 45, 100, 80);  // the manual calculation in the report
        check(0, 90, 1, 1);      // the lecture note example, expected (1, 1)
    }

    private static void check(double q1, double q2, double a1, double a2) {
        RobotArm2D arm = new RobotArm2D(a1, a2);
        Matrix3 tip = arm.endEffectorMatrix(q1, q2);

        double r1 = Math.toRadians(q1);
        double r12 = Math.toRadians(q1 + q2);
        double x = a1 * Math.cos(r1) + a2 * Math.cos(r12);
        double y = a1 * Math.sin(r1) + a2 * Math.sin(r12);

        System.out.printf("q1=%.1f  q2=%.1f  a1=%.1f  a2=%.1f%n", q1, q2, a1, a2);
        System.out.println("T_AB =\n" + arm.link1Matrix(q1));
        System.out.println("T_BC =\n" + arm.link2Matrix(q2));
        System.out.println("T_AC = T_AB x T_BC =\n" + tip);
        System.out.printf("Matrix answer:       (%.4f, %.4f)%n", tip.getX(), tip.getY());
        System.out.printf("Trigonometry answer: (%.4f, %.4f)%n", x, y);
        boolean same = Math.hypot(tip.getX() - x, tip.getY() - y) < 1e-9;
        System.out.println(same ? "PASS\n" : "FAIL\n");
    }
}
