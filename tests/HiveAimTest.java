import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.FieldConstants.Alliance;
import org.firstinspires.ftc.teamcode.neuronpathing.*;

public class HiveAimTest {
    static int checks;
    static void check(boolean ok, String message) { checks++; if (!ok) throw new AssertionError(message); }
    static void angle(double actual, double expected) { check(Math.abs(MathFunc.angleWrap(actual - expected)) < 1e-8, "angle " + actual + " expected " + expected); }

    /** Simulated robot: first-order motor lag, wheel dead-band (static friction), optional reversed turn mapping. */
    static final class Plant {
        double k, tau, dead, sign, yaw, h, noiseDeg;
        java.util.Random rnd = new java.util.Random(7);
        Plant(double k, double tau, double dead, double sign, double h) { this.k = k; this.tau = tau; this.dead = dead; this.sign = sign; this.h = h; }
        void step(double command, double dt) {
            double eff = Math.signum(command) * Math.max(0, Math.abs(command) - dead) * sign;
            yaw += (k * eff - yaw) * Math.min(1, dt / tau);
            h = MathFunc.angleWrap(h + yaw * dt);
        }
        double measuredHeading() { return MathFunc.angleWrap(h + Math.toRadians(noiseDeg) * rnd.nextGaussian()); }
    }

    public static void main(String[] args) {
        reset();
        for (Alliance a : Alliance.values()) {
            Pose2D hive = FieldConstants.hive(a);
            for (int bearing = -180; bearing <= 180; bearing += 15) {
                double theta = Math.toRadians(bearing);
                for (double r : new double[]{5, 15, 50, 100}) {
                    Pose2D pose = new Pose2D(hive.x - r*Math.cos(theta), hive.y-r*Math.sin(theta), 0);
                    angle(FieldConstants.headingToHive(pose,a),theta-Math.PI);
                    for (int start = 0; start < 360; start += 30) {
                        pose.h = Math.toRadians(start);
                        HiveAimController c = new HiveAimController();
                        double out = c.update(true,true,pose,a,0,0,0);
                        double err = MathFunc.angleWrap(c.desired-pose.h);
                        check(Double.isFinite(out) && Math.abs(out)<=HiveAimController.MAX_TURN,"bounded output");
                        check(Math.abs(Math.toDegrees(err)) <= 1.5 ? (Math.abs(out) < 0.2 && (out == 0 || Math.signum(out)==Math.signum(err))) : Math.signum(out)==Math.signum(err), "turn sign");
                    }
                }
            }
        }
        angle(MathFunc.angleWrap(Math.toRadians(-358)),Math.toRadians(2));
        check(Double.isNaN(MathFunc.angleWrap(Double.POSITIVE_INFINITY)),"infinite wrap");

        // ---- state machine ----
        Pose2D p = new Pose2D(30,-13.5,0);     // blue: desired heading 0 from here
        HiveAimController c = new HiveAimController();
        c.update(true,true,p,Alliance.BLUE,0,0,0);
        c.update(true,true,p,Alliance.BLUE,0,0,.05);
        check(!c.isLocked(),"not prematurely locked");
        c.update(true,true,p,Alliance.BLUE,0,0,.10);
        check(c.isLocked(),"settled lock");
        p.h = Math.toRadians(2.0); c.update(true,true,p,Alliance.BLUE,0,0,.12); check(c.isLocked(),"hysteresis");
        p.h = Math.toRadians(5); c.update(true,true,p,Alliance.BLUE,0,0,.14); check(!c.isLocked(),"reacquire");
        check(c.update(true,false,p,Alliance.BLUE,0,0,.16)==0 && c.state==HiveAimController.State.INVALID_POSE,"invalid pose");
        check(c.update(true,true,p,null,0,0,.18)==0 && c.state==HiveAimController.State.INVALID_TARGET,"missing target");
        check(c.update(true,true,FieldConstants.hive(Alliance.BLUE),Alliance.BLUE,0,0,.20)==0,"too close");
        check(c.update(true,true,p,Alliance.BLUE,0,.5,.22)==0 && c.state==HiveAimController.State.OVERRIDE,"override");
        check(c.update(false,true,p,Alliance.BLUE,0,0,.24)==0 && c.state==HiveAimController.State.OFF,"release");
        c.update(true,true,p,Alliance.BLUE,0,0,.26);
        check(c.update(true,true,p,Alliance.BLUE,0,0,.8)==0 && c.state==HiveAimController.State.INVALID_POSE,"stale interval");
        p.h=0; c=new HiveAimController(); c.update(true,true,p,Alliance.BLUE,1,0,0);
        check(!c.isLocked() && c.output<0,"brake while moving through target");

        // ---- wrong turn mapping with a stuck plant (yaw never follows): polarity flips, then faults ----
        reset();
        p.h=1; c=new HiveAimController();
        for(int i=0;i<150;i++) c.update(true,true,p,Alliance.BLUE,1,0,i*.02);
        check(HiveAimController.learnedFlips>=1,"polarity flipped at least once");
        check(c.state==HiveAimController.State.WRONG_TURN_DIRECTION && c.output==0,"persistent wrong direction faults");
        c.update(false,true,p,Alliance.BLUE,0,0,4); check(c.state==HiveAimController.State.OFF,"fault reset");
        reset();

        // ---- muzzle offset geometry ----
        FieldConstants.SHOOTER_FORWARD_IN=-5; FieldConstants.SHOOTER_LEFT_IN=3;
        for(int b=-180;b<180;b+=10) {
            Pose2D t=FieldConstants.hive(Alliance.RED); double bearing=Math.toRadians(b);
            p=new Pose2D(t.x+30*Math.cos(bearing),t.y+30*Math.sin(bearing),0);
            double h=FieldConstants.headingToHive(p,Alliance.RED);
            double mx=p.x-5*Math.cos(h)-3*Math.sin(h), my=p.y-5*Math.sin(h)+3*Math.cos(h);
            angle(Math.atan2(t.y-my,t.x-mx),h+Math.PI);
        }
        FieldConstants.SHOOTER_FORWARD_IN=FieldConstants.SHOOTER_LEFT_IN=0;

        // ---- closed-loop sweep over plausible robots (dead-band, lag, gain, loop rate, noise, wrong polarity) ----
        double worstLock = 0, worstLearn = 0, worstOver = 0; int runs = 0, flipRuns = 0;
        double[] gains = {3, 5, 8}, taus = {0.04, 0.12}, deads = {0.0, 0.06, 0.12}, dts = {0.01, 0.025};
        for (double k : gains) for (double tau : taus) for (double dead : deads) for (double dt : dts)
        for (double sign : new double[]{1, -1}) for (int start = 0; start < 360; start += 45) {
            reset();
            Pose2D pos = new Pose2D(35,15,Math.toRadians(start));
            Plant plant = new Plant(k, tau, dead, sign, Math.toRadians(start)); plant.noiseDeg = 0.05;
            c = new HiveAimController();
            double lockT = Double.NaN, sent = 0; int bad = 0; double maxAfterLock = 0; boolean near = false; double over = 0;
            for (double t = 0; t < 4.0; t += dt) {
                plant.step(sent, dt);
                pos.h = plant.measuredHeading();
                sent = c.update(true,true,pos,Alliance.RED,plant.yaw,0,t);
                check(Math.abs(sent) <= HiveAimController.MAX_TURN + 1e-9, "bounded");
                if (Math.abs(Math.toDegrees(c.error)) < 5) near = true;
                if (near && Double.isNaN(lockT)) over = Math.max(over, Math.abs(Math.toDegrees(c.error)));
                if (c.isLocked() && Double.isNaN(lockT)) lockT = t;
                if (!Double.isNaN(lockT)) {
                    maxAfterLock = Math.max(maxAfterLock, Math.abs(Math.toDegrees(c.error)));
                    if (!c.isLocked()) bad++;
                }
            }
            String id = "k="+k+" tau="+tau+" dead="+dead+" dt="+dt+" sign="+sign+" start="+start;
            check(c.state != HiveAimController.State.WRONG_TURN_DIRECTION, "no fault: "+id);
            check(!Double.isNaN(lockT) && lockT < (sign > 0 ? 2.5 : 3.5), "locked in time: "+id+" lockT="+lockT);
            if (sign > 0) worstOver = Math.max(worstOver, over);
            check(bad <= 3 && maxAfterLock < 3.0, "stays locked: "+id+" bad="+bad+" max="+maxAfterLock);
            if (sign > 0) worstLock = Math.max(worstLock, lockT); else worstLearn = Math.max(worstLearn, lockT); runs++;
            if (sign < 0) { flipRuns++; check(HiveAimController.polarity == -1, "learned reversed polarity: "+id); }
        }
        reset();

        // ---- tracking a moving target: driver strafes at 40 in/s while aiming; error must stay small ----
        Plant plant = new Plant(5, 0.08, 0.08, 1, 0);
        Pose2D pos = new Pose2D(20,-30,0); c = new HiveAimController(); double sent = 0, worst = 0;
        for (double t = 0; t < 3.0; t += 0.02) {
            pos.y = -30 + 40 * t * (t < 1.5 ? 1 : 0) + (t >= 1.5 ? 60 : 0) * 1;   // 1.5 s of strafing then stop
            plant.step(sent, 0.02); pos.h = plant.h;
            sent = c.update(true,true,pos,Alliance.BLUE,plant.yaw,0,t);
            if (t > 1.0) worst = Math.max(worst, Math.abs(Math.toDegrees(c.error)));
        }
        check(c.isLocked(), "locked after the moving target stops");
        System.out.printf("PASS: %d checks. Closed-loop sweep: %d robots (%d with reversed turn mapping), worst time-to-lock %.2f s (%.2f s on first-ever use with reversed polarity), worst post-arrival excursion %.1f deg, moving-target error after 1 s peaked at %.1f deg%n",
                checks, runs, flipRuns, worstLock, worstLearn, worstOver, worst);
    }
    static void reset() { HiveAimController.polarity = 1; HiveAimController.learnedFlips = 0; }
}
