package robotarm;

import java.io.IOException;
import java.nio.file.Path;
import java.util.Locale;

/**
 * Part B without the JavaFX window. Prints every generation and saves it as CSV.
 *
 * No arguments: runs the three test targets with a1 = 5 and a2 = 4.
 * With arguments: x y [a1 a2], for example: IKRunner 6.5 3.0 5 4
 */
public class IKRunner {

    public static void main(String[] args) throws IOException {
        if (args.length != 0 && args.length != 2 && args.length != 4) {
            System.out.println("Usage: IKRunner [x y [a1 a2]]");
            return;
        }
        double a1 = args.length == 4 ? Double.parseDouble(args[2]) : 5.0;
        double a2 = args.length == 4 ? Double.parseDouble(args[3]) : 4.0;
        RobotArm2D arm = new RobotArm2D(a1, a2);

        if (args.length >= 2) {
            Point2D target = new Point2D(Double.parseDouble(args[0]), Double.parseDouble(args[1]));
            solve("Target", arm, target, 42L, Path.of("ga_exports", "target_custom_history.csv"));
            return;
        }

        double[][] targets = {
            {6.5, 3.0},
            {2.0, 7.5},
            {-4.5, 5.0},
        };
        for (int i = 0; i < targets.length; i++) {
            Point2D target = new Point2D(targets[i][0], targets[i][1]);
            solve("Test Target " + (i + 1), arm, target, 42L + i,
                  Path.of("ga_exports", "target_" + (i + 1) + "_history.csv"));
        }
    }

    private static void solve(String title, RobotArm2D arm, Point2D target, long seed, Path csvPath)
            throws IOException {
        System.out.printf(Locale.US, "%n=== %s: (%.3f, %.3f) ===%n", title, target.x(), target.y());
        if (!arm.canReach(target)) {
            System.out.println("The arm cannot reach this target.");
            return;
        }
        GAResult result = new GeneticAlgorithm(arm, target, GAConfig.standard(), seed).run();
        for (GenerationLog log : result.history()) {
            System.out.printf(Locale.US,
                "Gen %3d | q1=%.4f rad (%.2f deg), q2=%.4f rad (%.2f deg) | EE=(%.4f, %.4f) | err=%.6f%n",
                log.generation(), log.q1(), Math.toDegrees(log.q1()), log.q2(), Math.toDegrees(log.q2()),
                log.endEffector().x(), log.endEffector().y(), log.error());
        }
        CsvExporter.export(result, target, arm, csvPath);
        System.out.println("Exported CSV: " + csvPath.toAbsolutePath());
    }
}
