package robotarm;

/** A position (x, y) in the base frame {A}. */
public record Point2D(double x, double y) {
    public double distanceTo(Point2D other) {
        return Math.hypot(this.x - other.x, this.y - other.y);
    }
}
