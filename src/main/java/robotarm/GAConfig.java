package robotarm;

/**
 * The genetic algorithm settings.
 * areaSize is the tournament size: how many chromosomes compete to become a parent.
 * mutationSigma is the first mutation step in radians. It is multiplied by
 * mutationDecay after every generation (1.0 means the step never shrinks).
 */
public record GAConfig(int populationSize, int maxGenerations, double crossoverRate, double mutationRate,
                       double mutationSigma, double mutationDecay, int areaSize, int elitismCount,
                       double targetErrorTolerance) {

    /** The settings used by both the JavaFX app and IKRunner. */
    public static GAConfig standard() {
        return new GAConfig(120, 400, 0.85, 0.25, 0.35, 0.97, 4, 2, 0.005);
    }
}
