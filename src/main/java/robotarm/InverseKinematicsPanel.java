package robotarm;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;

import javafx.beans.property.SimpleStringProperty;
import javafx.concurrent.Task;
import javafx.geometry.Insets;
import javafx.scene.control.Button;
import javafx.scene.control.Label;
import javafx.scene.control.TableColumn;
import javafx.scene.control.TableView;
import javafx.scene.control.TextField;
import javafx.scene.layout.GridPane;
import javafx.scene.layout.HBox;
import javafx.scene.layout.Priority;
import javafx.scene.layout.VBox;
import javafx.scene.text.Font;
import javafx.stage.FileChooser;

/**
 * Part B: enter a target (x, y), run the genetic algorithm, and list the joint
 * angles and end-effector position of every generation. The angles found by the
 * GA are passed to the app, which animates the arm with them.
 */
public class InverseKinematicsPanel extends VBox {

    private static final double[][] TESTS = {{6.5, 3.0}, {2.0, 7.5}, {-4.5, 5.0}};
    private static final double STEP_SECONDS = 0.25;      // time between two poses
    private static final double MAX_PLAY_SECONDS = 6;     // longest full animation

    private final ForwardKinematicsApp app;
    private final TextField xField = new TextField("6.5");
    private final TextField yField = new TextField("3.0");
    private final TextField seedField = new TextField("42");
    private final Button runButton = new Button("Run GA");
    private final Button saveButton = new Button("Save CSV");
    private final Label summary = new Label("Enter a target, then press Run GA.");
    private final TableView<GenerationLog> table = new TableView<>();

    // The last finished run, kept for Save CSV
    private GAResult result;
    private Point2D target;
    private RobotArm2D arm;

    public InverseKinematicsPanel(ForwardKinematicsApp app) {
        super(10);
        this.app = app;
        setPadding(new Insets(12, 0, 0, 0));

        GridPane inputs = new GridPane();
        inputs.setHgap(10);
        inputs.setVgap(8);
        ForwardKinematicsApp.addRow(inputs, 0, "Target x", xField);
        ForwardKinematicsApp.addRow(inputs, 1, "Target y", yField);
        ForwardKinematicsApp.addRow(inputs, 2, "Random seed", seedField);

        HBox tests = new HBox(8);
        for (int i = 0; i < TESTS.length; i++) {
            int test = i;
            Button button = new Button("Test " + (i + 1));
            button.setId("test" + (i + 1));
            button.setOnAction(event -> loadTest(test));
            tests.getChildren().add(button);
        }

        runButton.setId("run");
        runButton.setOnAction(event -> runGA());
        xField.setOnAction(event -> runButton.fire()); // Enter key
        yField.setOnAction(event -> runButton.fire());
        saveButton.setId("save");
        saveButton.setDisable(true);
        saveButton.setOnAction(event -> saveCsv());
        summary.setId("summary");
        summary.setFont(Font.font("Monospaced", 13));
        summary.setMinHeight(90);

        addColumn("Gen", 42, log -> String.valueOf(log.generation()));
        addColumn("q1 (deg)", 72, log -> String.format("%.3f", Math.toDegrees(log.q1())));
        addColumn("q2 (deg)", 72, log -> String.format("%.3f", Math.toDegrees(log.q2())));
        addColumn("x", 66, log -> String.format("%.3f", log.endEffector().x()));
        addColumn("y", 66, log -> String.format("%.3f", log.endEffector().y()));
        addColumn("Error", 68, log -> String.format("%.5f", log.error()));
        table.setId("generations");
        table.setPrefHeight(200);
        VBox.setVgrow(table, Priority.ALWAYS);

        getChildren().addAll(inputs, tests, new HBox(8, runButton, saveButton), summary, table);
    }

    private void addColumn(String title, double width, Function<GenerationLog, String> text) {
        TableColumn<GenerationLog, String> column = new TableColumn<>(title);
        column.setCellValueFactory(
            row -> new SimpleStringProperty(text.apply(row.getValue())));
        column.setPrefWidth(width);
        column.setSortable(false);
        table.getColumns().add(column);
    }

    /** Fills in one of the three test targets. Same arm and seed as IKRunner. */
    private void loadTest(int test) {
        app.setLengths(5, 4);
        xField.setText(String.valueOf(TESTS[test][0]));
        yField.setText(String.valueOf(TESTS[test][1]));
        seedField.setText(String.valueOf(42 + test));
    }

    private void runGA() {
        RobotArm2D newArm;
        Point2D newTarget;
        long seed;
        try {
            newArm = app.readArm();
            newTarget = new Point2D(ForwardKinematicsApp.readNumber("Target x", xField),
                                    ForwardKinematicsApp.readNumber("Target y", yField));
            seed = readSeed();
            if (!newArm.canReach(newTarget)) {
                throw new IllegalArgumentException(String.format(
                    "The arm cannot reach this target. Its distance from the base must be between %.2f and %.2f.",
                    Math.abs(newArm.getA1() - newArm.getA2()), newArm.getA1() + newArm.getA2()));
            }
        } catch (IllegalArgumentException error) {
            app.showMessage(error.getMessage());
            return;
        }

        // Run the GA in the background so that the window does not freeze
        Task<GAResult> task = new Task<>() {
            @Override
            protected GAResult call() {
                return new GeneticAlgorithm(newArm, newTarget, GAConfig.standard(), seed).run();
            }
        };
        task.setOnSucceeded(event -> showResult(task.getValue(), newArm, newTarget));
        task.setOnFailed(event -> {
            app.setBusy(false);
            app.showMessage("The GA stopped: " + task.getException());
        });
        app.showMessage("");
        app.setBusy(true);
        Thread thread = new Thread(task, "genetic-algorithm");
        thread.setDaemon(true);
        thread.start();
    }

    private long readSeed() {
        try {
            return Long.parseLong(seedField.getText().trim());
        } catch (NumberFormatException error) {
            throw new IllegalArgumentException("Random seed must be a whole number.");
        }
    }

    private void showResult(GAResult newResult, RobotArm2D newArm, Point2D newTarget) {
        result = newResult;
        arm = newArm;
        target = newTarget;

        table.getItems().setAll(result.history());
        table.scrollTo(result.history().size() - 1);

        GenerationLog last = result.history().get(result.history().size() - 1);
        summary.setText(String.format(
            "q1 = %.4f deg   q2 = %.4f deg%nEnd-effector: (%.4f, %.4f)%nTarget:       (%.4f, %.4f)%n"
            + "Error: %.6f  %s%nGenerations: %d",
            Math.toDegrees(last.q1()), Math.toDegrees(last.q2()),
            last.endEffector().x(), last.endEffector().y(), target.x(), target.y(),
            last.error(), last.error() < 0.01 ? "(below 0.01)" : "(NOT below 0.01, try another seed)",
            last.generation()));

        // One pose for each generation that found a better answer
        List<double[]> poses = new ArrayList<>();
        GenerationLog previous = null;
        for (GenerationLog log : result.history()) {
            if (previous == null || log.error() < previous.error()) {
                poses.add(new double[] {Math.toDegrees(log.q1()), Math.toDegrees(log.q2())});
            }
            previous = log;
        }
        double step = Math.min(STEP_SECONDS, MAX_PLAY_SECONDS / poses.size());
        app.moveThrough(arm, target, poses, step);
    }

    private void saveCsv() {
        FileChooser chooser = new FileChooser();
        chooser.setInitialFileName("ga_history.csv");
        chooser.getExtensionFilters().add(new FileChooser.ExtensionFilter("CSV file", "*.csv"));
        File file = chooser.showSaveDialog(getScene().getWindow());
        if (file == null) {
            return;
        }
        try {
            CsvExporter.export(result, target, arm, file.toPath());
        } catch (IOException error) {
            app.showMessage("Could not save the file: " + error.getMessage());
        }
    }

    /** Called by the app: no new run while the arm is moving. */
    void setBusy(boolean busy) {
        runButton.setDisable(busy);
        saveButton.setDisable(busy || result == null);
    }
}
