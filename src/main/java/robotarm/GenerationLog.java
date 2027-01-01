package robotarm;

/** The best solution after one generation. q1 and q2 are in radians. */
public record GenerationLog(int generation, double q1, double q2, Point2D endEffector, double error) {}
