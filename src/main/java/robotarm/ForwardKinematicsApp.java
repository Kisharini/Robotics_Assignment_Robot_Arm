package robotarm;

import javafx.animation.AnimationTimer;
import javafx.application.Application;
import javafx.geometry.Insets;
import javafx.scene.Scene;
import javafx.scene.canvas.Canvas;
import javafx.scene.canvas.GraphicsContext;
import javafx.scene.control.Button;
import javafx.scene.control.Label;
import javafx.scene.control.TextField;
import javafx.scene.layout.BorderPane;
import javafx.scene.layout.GridPane;
import javafx.scene.layout.HBox;
import javafx.scene.layout.VBox;
import javafx.scene.paint.Color;
import javafx.scene.shape.ArcType;
import javafx.scene.text.Font;
import javafx.stage.Stage;

/** Part A: enter q1, q2, a1, a2, draw the arm, and reverse the motion. */
public class ForwardKinematicsApp extends Application {

    private static final double SIZE = 600;            // canvas width and height
    private static final double MOVE_SECONDS = 1.5;    // time for one motion

    private final TextField q1Field = new TextField("30");
    private final TextField q2Field = new TextField("45");
    private final TextField a1Field = new TextField("100");
    private final TextField a2Field = new TextField("80");
    private final Button moveButton = new Button("Move");
    private final Button reverseButton = new Button("Reverse");
    private final Label message = new Label();
    private final Label results = new Label();
    private final Canvas canvas = new Canvas(SIZE, SIZE);

    private RobotArm2D arm = new RobotArm2D(100, 80);

    // Angles the arm has right now, in degrees
    private double q1 = 0;
    private double q2 = 0;

    // Start and end angles of the last motion. Reverse swaps them.
    private double startQ1, startQ2, endQ1, endQ2;

    private long motionStart;
    private final AnimationTimer timer = new AnimationTimer() {
        @Override
        public void handle(long now) {
            if (motionStart < 0) {
                motionStart = now;
            }
            double t = Math.min(1, (now - motionStart) / (MOVE_SECONDS * 1e9));
            q1 = startQ1 + (endQ1 - startQ1) * t;
            q2 = startQ2 + (endQ2 - startQ2) * t;
            if (t >= 1) {
                q1 = endQ1;
                q2 = endQ2;
                stop();
                moveButton.setDisable(false);
                reverseButton.setDisable(false);
            }
            refresh();
        }
    };

    public static void main(String[] args) {
        launch(args);
    }

    @Override
    public void start(Stage stage) {
        GridPane inputs = new GridPane();
        inputs.setHgap(10);
        inputs.setVgap(8);
        addRow(inputs, 0, "q1 (degrees)", q1Field);
        addRow(inputs, 1, "q2 (degrees)", q2Field);
        addRow(inputs, 2, "a1 (length)", a1Field);
        addRow(inputs, 3, "a2 (length)", a2Field);

        moveButton.setId("move");
        moveButton.setDefaultButton(true);
        moveButton.setOnAction(event -> move());
        reverseButton.setId("reverse");
        reverseButton.setDisable(true); // nothing to reverse yet
        reverseButton.setOnAction(event -> reverse());

        message.setTextFill(Color.FIREBRICK);
        message.setWrapText(true);
        message.setMinHeight(40);
        results.setFont(Font.font("Monospaced", 13));

        VBox panel = new VBox(12, inputs, new HBox(10, moveButton, reverseButton), message, results);
        panel.setPadding(new Insets(16));
        panel.setPrefWidth(350);

        BorderPane root = new BorderPane();
        root.setLeft(panel);
        root.setCenter(canvas);

        refresh();
        stage.setTitle("2-Link SCARA Robot - Forward Kinematics");
        stage.setScene(new Scene(root));
        stage.setResizable(false);
        stage.show();
    }

    private void addRow(GridPane grid, int row, String text, TextField field) {
        field.setPrefColumnCount(8);
        grid.addRow(row, new Label(text), field);
    }

    /** Read the inputs, then move from the current pose to the new pose. */
    private void move() {
        double newQ1, newQ2, newA1, newA2;
        try {
            newQ1 = readAngle("q1", q1Field);
            newQ2 = readAngle("q2", q2Field);
            newA1 = readLength("a1", a1Field);
            newA2 = readLength("a2", a2Field);
        } catch (IllegalArgumentException error) {
            message.setText(error.getMessage());
            return;
        }
        arm = new RobotArm2D(newA1, newA2);
        animate(q1, q2, newQ1, newQ2);
    }

    /** Play the last motion backwards. */
    private void reverse() {
        animate(endQ1, endQ2, startQ1, startQ2);
    }

    private void animate(double fromQ1, double fromQ2, double toQ1, double toQ2) {
        message.setText("");
        startQ1 = fromQ1;
        startQ2 = fromQ2;
        endQ1 = toQ1;
        endQ2 = toQ2;
        moveButton.setDisable(true);
        reverseButton.setDisable(true);
        motionStart = -1;
        timer.start();
    }

    private double readNumber(String name, TextField field) {
        try {
            return Double.parseDouble(field.getText().trim());
        } catch (NumberFormatException error) {
            throw new IllegalArgumentException(name + " must be a number.");
        }
    }

    private double readAngle(String name, TextField field) {
        double value = readNumber(name, field);
        if (!(value >= -360 && value <= 360)) {
            throw new IllegalArgumentException(name + " must be between -360 and 360 degrees.");
        }
        return value;
    }

    private double readLength(String name, TextField field) {
        double value = readNumber(name, field);
        if (!(value > 0 && value <= 10000)) {
            throw new IllegalArgumentException(name + " must be more than 0 and at most 10000.");
        }
        return value;
    }

    /** Recalculate the forward kinematics, then update the text and the drawing. */
    private void refresh() {
        Matrix3 elbow = arm.link1Matrix(q1);           // T_AB
        Matrix3 tip = arm.endEffectorMatrix(q1, q2);   // T_AC
        results.setText(
            String.format("q1 = %.2f   q2 = %.2f%n%n", q1, q2)
            + "T_AB\n" + elbow
            + "\n\nT_BC\n" + arm.link2Matrix(q2)
            + "\n\nT_AC = T_AB x T_BC\n" + tip
            + String.format("%n%nSecond joint: (%.2f, %.2f)", elbow.getX(), elbow.getY())
            + String.format("%nEnd-effector: (%.2f, %.2f)", tip.getX(), tip.getY())
            + String.format("%nDirection:    %.2f degrees", q1 + q2));
        draw(elbow, tip);
    }

    private void draw(Matrix3 elbow, Matrix3 tip) {
        GraphicsContext g = canvas.getGraphicsContext2D();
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
