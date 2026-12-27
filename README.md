# RobotArmFK (Part A: Forward Kinematics)

## Run in IntelliJ IDEA
1. Unzip, then File > Open and choose the RobotArmFK folder (the one with pom.xml).
2. Wait for the Maven download to finish (needs internet the first time).
3. Check File > Project Structure > SDK is Java 21 or newer.
4. Open src/main/java/robotarm/Launcher.java and run it.

Run FKCheck.java to print the matrices and compare them with the trigonometry formula.

## Use
Enter q1, q2 (degrees) and a1, a2, then press Move. Reverse plays the last motion backwards.

## For Part B
    RobotArm2D arm = new RobotArm2D(a1, a2);
    Matrix3 tip = arm.endEffectorMatrix(q1, q2);   // angles in degrees
    double x = tip.getX(), y = tip.getY();
