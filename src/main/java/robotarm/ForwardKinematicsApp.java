package robotarm;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import javafx.animation.AnimationTimer;
import javafx.application.Application;
import javafx.geometry.Insets;
import javafx.scene.Scene;
import javafx.scene.control.Button;
import javafx.scene.control.Label;
import javafx.scene.control.Tab;
import javafx.scene.control.TabPane;
import javafx.scene.control.TextField;
import javafx.scene.layout.BorderPane;
import javafx.scene.layout.GridPane;
import javafx.scene.layout.Priority;
import javafx.scene.layout.VBox;
import javafx.scene.paint.Color;
import javafx.scene.text.Font;
import javafx.stage.Stage;

/**
 * The main window. Part A (forward kinematics) is the first tab and Part B
 * (inverse kinematics) is the second. Both move the same arm.
 */
public class ForwardKinematicsApp extends Application {

    private static final double MOVE_SECONDS = 1.5;    // time for one Part A motion

    private final TextField q1Field = new TextField("30");
    private final TextField q2Field = new TextField("45");
    private final TextField a1Field = new TextField("100");
    private final TextField a2Field = new TextField("80");
    private final Button moveButton = new Button("Move");
    private final Button reverseButton = new Button("Reverse");
    private final Label message = new Label();
    private final Label results = new Label();
    private final ArmCanvas canvas = new ArmCanvas();
    private final InverseKinematicsPanel inversePanel = new InverseKinematicsPanel(this);

    private RobotArm2D arm = new RobotArm2D(100, 80);

    // Angles the arm has right now, in degrees
    private double q1 = 0;
    private double q2 = 0;

    // The {q1, q2} poses of the last motion, in degrees. Reverse plays them backwards.
    private List<double[]> path = new ArrayList<>();
    private double secondsPerPose;

    private long motionStart;
    private final AnimationTimer timer = new AnimationTimer() {
        @Override
        public void handle(long now) {
            if (motionStart < 0) {
                motionStart = now;
            }
            int lastPose = path.size() - 1;
            double position = (now - motionStart) / (secondsPerPose * 1e9);
            if (position >= lastPose) {
                q1 = path.get(lastPose)[0];
                q2 = path.get(lastPose)[1];
                stop();
                setBusy(false);
            } else {
                int i = (int) position;
                double t = position - i;
                double[] from = path.get(i);
                double[] to = path.get(i + 1);
                q1 = from[0] + (to[0] - from[0]) * t;
                q2 = from[1] + (to[1] - from[1]) * t;
            }
            refresh();
        }
    };

    public static void main(String[] args) {
        launch(args);
    }

    @Override
    public void start(Stage stage) {
        GridPane lengths = new GridPane();
        lengths.setHgap(10);
        lengths.setVgap(8);
        addRow(lengths, 0, "a1 (length)", a1Field);
        addRow(lengths, 1, "a2 (length)", a2Field);

        GridPane angles = new GridPane();
        angles.setHgap(10);
        angles.setVgap(8);
        addRow(angles, 0, "q1 (degrees)", q1Field);
        addRow(angles, 1, "q2 (degrees)", q2Field);

        moveButton.setId("move");
        moveButton.setOnAction(event -> move());
        q1Field.setOnAction(event -> moveButton.fire()); // Enter key
        q2Field.setOnAction(event -> moveButton.fire());
        reverseButton.setId("reverse");
        reverseButton.setDisable(true); // nothing to reverse yet
        reverseButton.setOnAction(event -> reverse());

        message.setId("message");
        message.setTextFill(Color.FIREBRICK);
        message.setWrapText(true);
        message.setMinHeight(40);
        results.setFont(Font.font("Monospaced", 13));

        VBox forwardPanel = new VBox(12, angles, moveButton, results);
        forwardPanel.setPadding(new Insets(12, 0, 0, 0));

        TabPane tabs = new TabPane(
            new Tab("Forward Kinematics", forwardPanel),
            new Tab("Inverse Kinematics (GA)", inversePanel));
        tabs.setId("tabs");
        tabs.setTabClosingPolicy(TabPane.TabClosingPolicy.UNAVAILABLE);
        VBox.setVgrow(tabs, Priority.ALWAYS);

        VBox panel = new VBox(10, lengths, tabs, reverseButton, message);
        panel.setPadding(new Insets(16));
        panel.setPrefWidth(440);

        BorderPane root = new BorderPane();
        root.setLeft(panel);
        root.setCenter(canvas);

        refresh();
        stage.setTitle("2-Link SCARA Robot - Forward and Inverse Kinematics");
        stage.setScene(new Scene(root));
        stage.setResizable(false);
        stage.show();
    }

    static void addRow(GridPane grid, int row, String text, TextField field) {
        field.setPrefColumnCount(8);
        grid.addRow(row, new Label(text), field);
    }

    /** Part A: read the inputs, then move from the current pose to the new pose. */
    private void move() {
        double newQ1, newQ2;
        RobotArm2D newArm;
        try {
            newQ1 = readAngle("q1", q1Field);
            newQ2 = readAngle("q2", q2Field);
            newArm = readArm();
        } catch (IllegalArgumentException error) {
            showMessage(error.getMessage());
            return;
        }
        moveThrough(newArm, null, List.of(new double[] {newQ1, newQ2}), MOVE_SECONDS);
    }

    /**
     * Moves the arm from its current pose through each {q1, q2} pose, in degrees.
     * Part A passes the angles typed by the user. Part B passes the GA's angles.
     */
    void moveThrough(RobotArm2D newArm, Point2D target, List<double[]> poses, double seconds) {
        arm = newArm;
        canvas.setTarget(target);
        path = new ArrayList<>();
        path.add(new double[] {q1, q2});
        path.addAll(poses);
        secondsPerPose = seconds;
        play();
    }

    /** Play the last motion backwards. */
    private void reverse() {
        Collections.reverse(path);
        play();
    }

    private void play() {
        showMessage("");
        setBusy(true);
        motionStart = -1;
        timer.start();
    }

    /** Turns the buttons off while the GA is running or the arm is moving. */
    void setBusy(boolean busy) {
        moveButton.setDisable(busy);
        reverseButton.setDisable(busy || path.isEmpty());
        inversePanel.setBusy(busy);
    }

    void showMessage(String text) {
        message.setText(text);
    }

    void setLengths(double a1, double a2) {
        a1Field.setText(String.valueOf(a1));
        a2Field.setText(String.valueOf(a2));
    }

    RobotArm2D readArm() {
        return new RobotArm2D(readLength("a1", a1Field), readLength("a2", a2Field));
    }

    static double readNumber(String name, TextField field) {
        double value;
        try {
            value = Double.parseDouble(field.getText().trim());
        } catch (NumberFormatException error) {
            throw new IllegalArgumentException(name + " must be a number.");
        }
        if (!Double.isFinite(value)) {
            throw new IllegalArgumentException(name + " must be a number.");
        }
        return value;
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
        canvas.draw(arm, q1, q2);
    }
}
