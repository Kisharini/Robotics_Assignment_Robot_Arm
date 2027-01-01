package robotarm;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Random;

//Class to obtain the values needed to be evaluated in the Chromosome class by conducting mutations of between pair values of parents and obtain the best values that can satisfy the end results of the robot arm
public class GeneticAlgorithm {
    private final RobotArm2D arm;
    private final Point2D target;
    private final GAConfig config;
    private  final Random rng;

    public GeneticAlgorithm(RobotArm2D arm, Point2D target, GAConfig config, long seed) {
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
            //The mutation step shrinks every generation: wide search first, fine tuning later
            double sigma = config.mutationSigma() * Math.pow(config.mutationDecay(), gen - 1);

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
                    mutate(child, sigma);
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
        return  RobotArm2D.MIN_ANGLE + rng.nextDouble() * (RobotArm2D.MAX_ANGLE - RobotArm2D.MIN_ANGLE);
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
    private void mutate(Chromosome c, double sigma) {
        if (rng.nextDouble() < config.mutationRate()) {
            c.q1 += rng.nextGaussian() * sigma;
        }
        if (rng.nextDouble() < config.mutationRate()) {
            c.q2 += rng.nextGaussian() * sigma;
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
