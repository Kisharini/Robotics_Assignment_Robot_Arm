package robotarm;

/** A 3x3 homogeneous transformation matrix for 2D robot frames. */
public class Matrix3 {

    private final double[][] m;

    public Matrix3(double[][] values) {
        m = new double[3][3];
        for (int row = 0; row < 3; row++) {
            for (int col = 0; col < 3; col++) {
                m[row][col] = values[row][col];
            }
        }
    }

    /** Rot(q): turn the frame by an angle in degrees (anticlockwise is positive). */
    public static Matrix3 rotation(double degrees) {
        double q = Math.toRadians(degrees);
        return new Matrix3(new double[][] {
            {Math.cos(q), -Math.sin(q), 0},
            {Math.sin(q),  Math.cos(q), 0},
            {0,            0,           1}
        });
    }

    /** Trans(tx, ty): move the frame without turning it. */
    public static Matrix3 translation(double tx, double ty) {
        return new Matrix3(new double[][] {
            {1, 0, tx},
            {0, 1, ty},
            {0, 0, 1}
        });
    }

    /** Returns this x other. The order matters: A x B is not the same as B x A. */
    public Matrix3 multiply(Matrix3 other) {
        double[][] result = new double[3][3];
        for (int row = 0; row < 3; row++) {
            for (int col = 0; col < 3; col++) {
                double sum = 0;
                for (int k = 0; k < 3; k++) {
                    sum += m[row][k] * other.m[k][col];
                }
                result[row][col] = sum;
            }
        }
        return new Matrix3(result);
    }

    public double get(int row, int col) {
        return m[row][col];
    }

    /** Position x of the frame: last column, first row. */
    public double getX() {
        return m[0][2];
    }

    /** Position y of the frame: last column, second row. */
    public double getY() {
        return m[1][2];
    }

    @Override
    public String toString() {
        StringBuilder text = new StringBuilder();
        for (int row = 0; row < 3; row++) {
            text.append("|");
            for (int col = 0; col < 3; col++) {
                double value = m[row][col];
                if (Math.abs(value) < 0.00005) {
                    value = 0; // avoid printing -0.0000
                }
                text.append(String.format("%10.4f", value));
            }
            text.append(" |");
            if (row < 2) {
                text.append("\n");
            }
        }
        return text.toString();
    }
}
