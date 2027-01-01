package robotarm;

import javafx.scene.canvas.Canvas;
import javafx.scene.canvas.GraphicsContext;
import javafx.scene.paint.Color;
import javafx.scene.shape.ArcType;
import javafx.scene.text.Font;

/** Draws the arm. Both the forward and the inverse kinematics tab use it. */
public class ArmCanvas extends Canvas {

    private static final double SIZE = 600;   // canvas width and height

    private Point2D target;                   // null when there is no target to show

    public ArmCanvas() {
        super(SIZE, SIZE);
    }

    public void setTarget(Point2D target) {
        this.target = target;
    }

    /** Draws the arm at q1, q2 (degrees). */
    public void draw(RobotArm2D arm, double q1, double q2) {
        Matrix3 elbow = arm.link1Matrix(q1);           // T_AB
        Matrix3 tip = arm.endEffectorMatrix(q1, q2);   // T_AC
        GraphicsContext g = getGraphicsContext2D();
        double centre = SIZE / 2;
        double scale = (SIZE / 2 - 50) / (arm.getA1() + arm.getA2()); // always fits

        g.setFill(Color.WHITE);
        g.fillRect(0, 0, SIZE, SIZE);

        // Axes and the furthest reach of the arm
        g.setLineWidth(1);
        g.setStroke(Color.LIGHTGRAY);
        g.strokeLine(0, centre, SIZE, centre);
        g.strokeLine(centre, 0, centre, SIZE);
        double reach = (arm.getA1() + arm.getA2()) * scale;
        g.setLineDashes(4, 6);
        g.strokeOval(centre - reach, centre - reach, 2 * reach, 2 * reach);
        g.setLineDashes();
        g.setFill(Color.GRAY);
        g.setFont(Font.font(13));
        g.fillText("x", SIZE - 14, centre - 6);
        g.fillText("y", centre + 6, 14);

        // Screen y goes down, so y is subtracted to make the robot's y go up
        double bx = centre + elbow.getX() * scale;
        double by = centre - elbow.getY() * scale;
        double cx = centre + tip.getX() * scale;
        double cy = centre - tip.getY() * scale;

        // Dashed line that extends link 1: q2 is measured from here
        double dir = Math.toRadians(q1);
        g.setStroke(Color.GRAY);
        g.setLineDashes(5, 5);
        g.strokeLine(bx, by, bx + 60 * Math.cos(dir), by - 60 * Math.sin(dir));
        g.setLineDashes();

        // Links
        g.setLineWidth(12);
        g.setStroke(Color.web("#d9705f"));
        g.strokeLine(centre, centre, bx, by);
        g.setStroke(Color.web("#6a63b5"));
        g.strokeLine(bx, by, cx, cy);

        // Angle arcs
        g.setLineWidth(2);
        g.setStroke(Color.BLACK);
        g.strokeArc(centre - 38, centre - 38, 76, 76, 0, q1, ArcType.OPEN);
        g.strokeArc(bx - 38, by - 38, 76, 76, q1, q2, ArcType.OPEN);
        g.setFill(Color.BLACK);
        angleLabel(g, "q1", centre, centre, q1 / 2);
        angleLabel(g, "q2", bx, by, q1 + q2 / 2);

        // Joints and end-effector
        dot(g, centre, centre, Color.BLACK);
        dot(g, bx, by, Color.BLACK);
        dot(g, cx, cy, Color.web("#1f8a4c"));
        g.setFill(Color.BLACK);
        g.fillText("{A}", centre - 30, centre + 22);
        g.fillText("{B}", bx + 10, by + 22);
        g.fillText("{C}", cx + 12, cy - 10);

        // Inverse kinematics target: a red cross
        if (target != null) {
            double tx = centre + target.x() * scale;
            double ty = centre - target.y() * scale;
            g.setLineWidth(2.5);
            g.setStroke(Color.RED);
            g.strokeLine(tx - 11, ty - 11, tx + 11, ty + 11);
            g.strokeLine(tx - 11, ty + 11, tx + 11, ty - 11);
        }
    }

    private void angleLabel(GraphicsContext g, String text, double x, double y, double degrees) {
        double angle = Math.toRadians(degrees);
        g.fillText(text, x + 54 * Math.cos(angle) - 7, y - 54 * Math.sin(angle) + 5);
    }

    private void dot(GraphicsContext g, double x, double y, Color colour) {
        g.setFill(colour);
        g.fillOval(x - 8, y - 8, 16, 16);
    }
}
