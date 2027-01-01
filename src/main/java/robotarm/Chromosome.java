package robotarm;

//Class to identify the suitable values that provides a somewhat similar success probability of the robot arm reaching the final position
public class Chromosome {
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
