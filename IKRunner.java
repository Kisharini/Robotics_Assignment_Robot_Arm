import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Locale;
import java.util.Random;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

public class IKRunner {
    public static void main(String[] args) throws IOException{
        double a1 = 5.0;
        double a2 = 4.0;
        RobotArm2D arm = new RobotArm2D(a1, a2, -Math.PI, Math.PI);

        double [][] targets = {
            {6.5, 3.0},
            {2.0, 7.5},
            {-4.5, 5.0},
        };

        GAConfig config = new GAConfig(120, 400, 0.85, 0.25, 0.35, 4, 2, 0.005);
        //Population size, maximum number of generations, crossover rate, mutation rate, mutation sigma in radians, size of area, elitism count, and target error tolerance (must be < 0.01)

        Path outDir = Path.of("ga_exports");
        Files.createDirectories(outDir);

        for (int i = 0; i < targets.length; i++) {
            Point2D target = new Point2D(targets[i][0], targets[i][1]);
            System.out.printf(Locale.US, "%n=== Test Target %d: (%.3f, %.3f) ===%n", i + 1, target.x(), target.y());
            GeneticAlgorithm ga = new GeneticAlgorithm(arm, target, config, 42L + i);
            GAResult result = ga.run();
            Path csvPath = outDir.resolve(String.format(Locale.US, "target_%d_history.csv", i+1));
            CsvExporter.export(result, target, arm, csvPath);
            System.out.println("Exported CSV: " + csvPath.toAbsolutePath());

            for (GenerationLog log: result.history()) {
                if (log.generation() % 50 == 0 || log.generation() == result.history().size() - 1 || log.error() < config.targetErrorTolerance()) {
                    System.out.printf(Locale.US, "Gen %3d | q1=%.4f rad (%.2f deg), q2=%.4f (%.2f deg) | EE=(%.4f, %.4f) | err=%.6f%n", log.generation(), log.q1(), Math.toDegrees(log.q1()), log.q2(), Math.toDegrees(log.q2()), log.endEffector().x(), log.endEffector().y(), log.error());
                    if (log.error() < config.targetErrorTolerance()) break;
                }
            }
        }
    }
}

record Point2D(double x, double y) {
    double distanceTo(Point2D other) {
        return Math.hypot(this.x - other.x, this.y - other.y);
    }
}

record GAConfig (int populationSize, int maxGenerations, double crossoverRate, double mutationRate, double mutationSigma, int areaSize, int elitismCount, double targetErrorTolerance) {}

record GenerationLog(int generation, double q1, double q2, Point2D endEffector, double error) {}

record GAResult(Chromosome best, List<GenerationLog> history) {}

//Class to control the orientation and position of the 2D robot arm
class RobotArm2D {
    final double a1;
    final double a2;
    final double minAngle;
    final double maxAngle;

    RobotArm2D(double a1, double a2, double minAngle, double maxAngle) {

        if (minAngle > maxAngle) {
            throw new IllegalArgumentException("minAngle must be less than maxAngle");
        }
        this.a1 = a1;
        this.a2 = a2;
        this.minAngle = minAngle;
        this.maxAngle = maxAngle;
    }

    double clampAngle(double angle) {
        if (!Double.isFinite(angle)) {
            return 0.5 * (minAngle + maxAngle);
        }
        double span = maxAngle - minAngle;
        if (span >= 2.0 * Math.PI - 1e-12) {
            double wrapped = (angle + Math.PI) % (2.0 * Math.PI);
            if (wrapped < 0.0) wrapped += 2.0 * Math.PI;
            wrapped -= Math.PI;
            return Math.max(minAngle, Math.min(maxAngle, wrapped));
        }
        return Math.max(minAngle, Math.min(maxAngle, angle));
    }

    //Transformation matrix to calculate and determine the transformation in the robot arm's position and orientation
    private double[][] transformMatrix(double q, double length) {
        double c = Math.cos(q);
        double s = Math.sin(q);
        return new double[][] {
            { c, -s, length * c },
            { s,  c, length * s },
            { 0,  0, 1.0}
        };
    }
    
    private double[][] multiply3(double[][] A, double [][] B) {
        double[][] C = new double[3][3];
        for (int r = 0; r < 3; r++) {
            for (int col = 0; col < 3; col++) {
                C[r][col] = A[r][0] * B[0][col] + A[r][1] * B[1][col] + A[r][2] * B[2][col];
            }
        }
        return C;
    }

    //Method to determine the forward kinematics which is to identify the x and y values of the robot arm after undergoing transformations
    public Point2D forwardKinematics(double q1, double q2) {
        double[][] tBA = transformMatrix(q1, a1);
        double[][] tCB = transformMatrix(q2, a2);
        double[][] tCA = multiply3(tBA, tCB);
        return new Point2D(tCA[0][2], tCA[1][2]);
    }
}

//Class to display the values obtained in CSV format for readability purposes
class CsvExporter {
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
            String line = String.format(Locale.US, "%d,%.6f,%.6f,%.4f,%.4f%.6f,%.6f,%.6f,%.6f,%.6f,%.4f,%.4f", log.generation(), log.q1(), log.q2(), Math.toDegrees(log.q1()), Math.toDegrees(log.q2()), log.endEffector().x(), log.endEffector().y(), target.x(), target.y(), log.error(), arm.a1, arm.a2);
            writer.write(line);
            writer.newLine();
        }
      }
    }
}

//Class to identify the suitable values that provides a somewhat similar success probability of the robot arm reaching the final position
class Chromosome {
    double q1;
    double q2;
    Point2D endEffector;
    double error;
    double fitness;

    Chromosome(double q1, double q2) {
        this.q1 = q1;
        this.q2 = q2;
    }

    Chromosome copy() {
        Chromosome c = new Chromosome(this.q1, this.q2);
        c.endEffector = this.endEffector;
        c.error = this.error;
        c.fitness = this.fitness;
        return c;
    }

    void evaluate(RobotArm2D arm, Point2D target) {
        this.q1 = arm.clampAngle(this.q1);
        this.q2 = arm.clampAngle(this.q2);
        this.endEffector = arm.forwardKinematics(this.q1, this.q2);
        this.error = this.endEffector.distanceTo(target);
        this.fitness = 1.0 / (1.0 + this.error);
    }
}

//Class to obtain the values needed to be evaluated in the Chromosome class by conducting mutations of between pair values of parents and obtain the best values that can satisfy the end results of the robot arm
class GeneticAlgorithm {
    private final RobotArm2D arm;
    private final Point2D target;
    private final GAConfig config;
    private  final Random rng;

    GeneticAlgorithm(RobotArm2D arm, Point2D target, GAConfig config, long seed) {
      this.arm = arm;
      this.target = target;
      this.config = config;
      this.rng = new Random(seed);
    }

    public GAResult run() {
        List<Chromosome> population = initPopulation();
        List<GenerationLog> history = new ArrayList<>();

        Chromosome bestOverall = genBest(population).copy();
        recordLog(0, bestOverall, history);

        for (int gen = 1; gen <= config.maxGenerations(); gen++) {
            population.sort(Comparator.comparingDouble((Chromosome c) -> c.fitness).reversed());
            List<Chromosome> nextGen = new ArrayList<>(config.populationSize());

            int elites = Math.min(config.elitismCount(), population.size());
            for (int i = 0; i < elites; i++) {
                nextGen.add(population.get(i).copy());
            }

            while (nextGen.size() < config.populationSize()) {
                Chromosome parent1 = areaSelect(population);
                Chromosome parent2 = areaSelect(population);

                Chromosome[] children = (rng.nextDouble() < config.crossoverRate()) ? uniformCrossover(parent1, parent2) : new Chromosome[] { parent1.copy(), parent2.copy() };
                for (Chromosome child: children) {
                    if (nextGen.size() >= config.populationSize()) break;
                    mutate(child);
                    child.evaluate(arm, target);
                    nextGen.add(child);
                }
            }

            population = nextGen;
            Chromosome genBest = genBest(population);
            if (genBest.error < bestOverall.error) {
                bestOverall = genBest.copy();
            }
            recordLog(gen, bestOverall, history);

            if (bestOverall.error < config.targetErrorTolerance()) {
                break;
            }
        }
        return new GAResult(bestOverall, history);
    }
  
    //Using random value selection to initialize the population used to evaluate the genetic algorithm
    private List<Chromosome> initPopulation() {
        List<Chromosome> pop = new ArrayList<>(config.populationSize());
        for (int i = 0; i< config.populationSize(); i++) {
            double q1 = randomAngle();
            double q2 = randomAngle();
            Chromosome c = new Chromosome(q1, q2);
            c.evaluate(arm, target);
            pop.add(c);
        }
        return pop;
    }

    //method to obtain random values for the angles that will coordinate the robot's arm
    private double randomAngle() {
        return  arm.minAngle + rng.nextDouble() * (arm.maxAngle - arm.minAngle);
    }
 
    //method to select the best area size for the robot arm to perform its intended actions
    private Chromosome areaSelect(List<Chromosome> pop) {
        Chromosome best = null;
        for (int i = 0; i < config.areaSize(); i++) {
            Chromosome candidate = pop.get(rng.nextInt(pop.size()));
            if (best == null || candidate.fitness > best.fitness) {
                best = candidate;
            }
        }
        return best;
    }

    private Chromosome[] uniformCrossover(Chromosome p1, Chromosome p2) {
      double c1q1 = rng.nextBoolean() ? p1.q1 : p2.q1;
      double c1q2 = rng.nextBoolean() ? p1.q2 : p2.q2;
      double c2q1 = rng.nextBoolean() ? p2.q1 : p1.q1;
      double c2q2 = rng.nextBoolean() ? p2.q2 : p1.q2;
      return new Chromosome[] { new Chromosome(c1q1, c1q2), new Chromosome(c2q1, c2q2) };
    }

    //method that allows mutation to happen with the parent values
    private void mutate(Chromosome c) {
        if (rng.nextDouble() < config.mutationRate()) {
            c.q1 += rng.nextGaussian() * config.mutationSigma();
        }
        if (rng.nextDouble() < config.mutationRate()) {
            c.q2 += rng.nextGaussian() * config.mutationSigma();
        }
    }

    //method to choose the best value
    private Chromosome genBest(List<Chromosome> pop) {
        return pop.stream().min(Comparator.comparingDouble(c -> c.error)).orElseThrow();
    }

    private void recordLog(int gen, Chromosome best, List<GenerationLog> history) {
        history.add(new GenerationLog(gen, best.q1, best.q2, best.endEffector, best.error));
    }
}