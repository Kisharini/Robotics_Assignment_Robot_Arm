package robotarm;

import java.util.List;

/** What the GA returns: the best chromosome and one log entry per generation. */
public record GAResult(Chromosome best, List<GenerationLog> history) {}
