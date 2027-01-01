package robotarm;

import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Locale;

//Class to display the values obtained in CSV format for readability purposes
public class CsvExporter {
    private CsvExporter() {}

    public static void export(GAResult result, Point2D target, RobotArm2D arm, Path outputPath) throws IOException {
      Path parent = outputPath.getParent();
      if (parent != null) {
        Files.createDirectories(parent);
      }

      try (BufferedWriter writer = Files.newBufferedWriter(outputPath, StandardCharsets.UTF_8)) {
        writer.write("generation,q1_rad,q2_rad,q1_deg,q2_deg,ee_x,ee_y,target_x,target_y,error,a1,a2");
        writer.newLine();

        for (GenerationLog log : result.history()) {
            String line = String.format(Locale.US, "%d,%.6f,%.6f,%.4f,%.4f,%.6f,%.6f,%.6f,%.6f,%.6f,%.4f,%.4f", log.generation(), log.q1(), log.q2(), Math.toDegrees(log.q1()), Math.toDegrees(log.q2()), log.endEffector().x(), log.endEffector().y(), target.x(), target.y(), log.error(), arm.getA1(), arm.getA2());
            writer.write(line);
            writer.newLine();
        }
      }
    }
}
