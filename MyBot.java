package tim_tarver561;

import robocode.AdvancedRobot;
import robocode.HitRobotEvent;
import robocode.HitWallEvent;
import robocode.ScannedRobotEvent;
import robocode.util.Utils;
import java.awt.geom.Point2D;
import java.util.Random;
import robocode.BulletHitEvent;
import robocode.HitByBulletEvent;
import java.awt.Color;
import robocode.Bullet;
import robocode.BulletHitBulletEvent;
import robocode.RoundEndedEvent;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.Arrays;
import java.awt.Graphics2D;

/**
 * Starter robot: keeps the radar locked on the enemy, orbits it, and shoots head-on.
 *
 * This is deliberately simple. It beats the weakest sample robots and loses to anything
 * serious. Replace or rewrite as much of it as you like; only the package name
 * (tim_tarver561) and the class name (MyBot) must stay the same.
 *
 * Ideas, roughly in order of payoff against strong opponents:
 *   - Wall smoothing for movement so you stop clipping walls
 *   - Predictive / "guess factor" targeting instead of head-on aiming
 *   - Bullet-power selection by distance and energy
 *   - Dodging: detect enemy shots from energy drops and move against them ("wave surfing")
 * Background: https://robowiki.net
 */
public class MyBot extends AdvancedRobot {

    // Movement configuration
    private static final double WALL_MARGIN = 24.0;
    private static final double WALL_STICK = 140.0;
    private static final double PREFERRED_DISTANCE = 420.0;
    // Probability of reversing when an enemy shot is detected
    private static final double DODGE_PROBABILITY = 0.75;

    // Movement state
    private int moveDirection = 1;
    private long lastDirectionChange = -100;
    private long nextDirectionChange = 25;

    // Enemy tracking
    private double lastEnemyEnergy = 100.0;
    private long lastScanTime = -1;

    // Battlefield dimensions
    private double battlefieldWidth;
    private double battlefieldHeight;

    // Enemy energy adjustments
    private double knownEnemyDamage = 0.0;
    private double knownEnemyEnergyGain = 0.0;

    // Reproducible randomized movement
    private final Random random = new Random();
    
    private Point2D.Double project(
        Point2D.Double source,
        double angle,
        double distance) {

        return new Point2D.Double(
                source.x + Math.sin(angle) * distance,
                source.y + Math.cos(angle) * distance
        );
    }
    
    private boolean insideBattlefield(Point2D.Double point) {

        return point.x >= WALL_MARGIN
                && point.x <= battlefieldWidth - WALL_MARGIN
                && point.y >= WALL_MARGIN
                && point.y <= battlefieldHeight - WALL_MARGIN;
    }
     
    private double wallSmooth(
            Point2D.Double location,
            double angle,
            int orientation) {

        for (int i = 0; i < 128; i++) {

            Point2D.Double projected =
                    project(location, angle, WALL_STICK);

            if (insideBattlefield(projected)) {
                return Utils.normalAbsoluteAngle(angle);
            }

            angle += orientation * 0.05;
        }

        // Fallback: move toward the battlefield center.
        return Math.atan2(
                battlefieldWidth / 2.0 - location.x,
                battlefieldHeight / 2.0 - location.y
        );
    }

    private void moveAtAngle(double angle) {

        double turn = Utils.normalRelativeAngle(
                angle - getHeadingRadians());

        int driveDirection = 1;

        if (Math.abs(turn) > Math.PI / 2) {

            turn = Utils.normalRelativeAngle(
                    turn + Math.PI);

            driveDirection = -1;
        }

        setTurnRightRadians(turn);
        setAhead(1000 * driveDirection);
    }

    // ========================================
    // VERSION 3: ENEMY FIRE DETECTION
    // ========================================

    private boolean detectEnemyFire(
            ScannedRobotEvent e) {

        Point2D.Double robotLocation =
                myLocation();

        double enemyBearing =
                getHeadingRadians()
                        + e.getBearingRadians();

        Point2D.Double enemyLocation =
                project(
                        robotLocation,
                        enemyBearing,
                        e.getDistance());

        // Estimate lateral movement relative
        // to the opponent.
        double lateralVelocity =
               getVelocity()
                        * Math.sin(
                                getHeadingRadians()
                                        - enemyBearing);

        int lateralDirection =
                previousLateralDirection;

        if (Math.abs(lateralVelocity) > 0.01) {

            lateralDirection =
                    lateralVelocity > 0 ? 1 : -1;
        }

        // Account for known energy changes.
        double energyDrop =
                lastEnemyEnergy
                        - e.getEnergy()
                        - knownEnemyDamage
                        + knownEnemyEnergyGain;

        boolean fired =
                lastScanTime >= 0
                        && getTime() - lastScanTime == 1
                        && energyDrop >= 0.099
                        && energyDrop <= 3.001
                        && previousEnemyLocation != null
                        && previousRobotLocation != null;

        if (fired) {

            EnemyWave wave = new EnemyWave();

            wave.bulletPower =
                    limit(0.1, energyDrop, 3.0);

            wave.bulletVelocity =
                    bulletVelocity(wave.bulletPower);

            // Estimate that the shot occurred
            // during the preceding tick.
            wave.fireTime = getTime() - 1;

            wave.fireLocation =
                    new Point2D.Double(
                            previousEnemyLocation.x,
                            previousEnemyLocation.y);

            wave.directAngle =
                   absoluteBearing(
                            previousEnemyLocation,
                            previousRobotLocation);

            wave.direction =
                    previousLateralDirection;

            enemyWaves.add(wave);

            wavesDetected++;
        }

        // Preserve scan information for next tick.
        previousEnemyLocation = enemyLocation;
        previousRobotLocation = robotLocation;

        previousLateralDirection = lateralDirection;

        lastEnemyEnergy = e.getEnergy();
        lastScanTime = getTime();

        knownEnemyDamage = 0.0;
        knownEnemyEnergyGain = 0.0;

        return fired;
    }

    // ========================================
    // VERSION 3: UPDATE ENEMY WAVES
    // ========================================

    private void updateEnemyWaves() {

        Point2D.Double location =
                myLocation();

        Iterator<EnemyWave> iterator =
                enemyWaves.iterator();

        while (iterator.hasNext()) {

            EnemyWave wave =
                    iterator.next();

           double remaining =
                    wave.distanceRemaining(
                            location,
                            getTime());

            // Remove waves that have passed
            // beyond the robot.
            if (remaining < -WAVE_PASS_MARGIN) {

                iterator.remove();

                wavesPassed++;
            }
        }
    }

    // ========================================
    // VERSION 3: CLOSEST INCOMING WAVE
    // ========================================

    private EnemyWave getClosestWave() {

        EnemyWave closest = null;

        double shortestTime =
                Double.POSITIVE_INFINITY;

        Point2D.Double location =
                myLocation();

        for (EnemyWave wave : enemyWaves) {

            double ticks =
                    wave.ticksRemaining(
                            location,
                            getTime());

            if (ticks > 1.0
                    && ticks < shortestTime) {

                closest = wave;

                shortestTime = ticks;
            }
        }

        return closest;
    }

    // ========================================
    // VERSION 3: GUESS FACTORS
    // ========================================

    private double guessFactor(
            EnemyWave wave,
            Point2D.Double targetLocation) {

        double angleOffset =
                Utils.normalRelativeAngle(
                        absoluteBearing(
                                wave.fireLocation,
                                targetLocation)
                                - wave.directAngle);

        double factor =
                angleOffset
                        / wave.maxEscapeAngle()
                        * wave.direction;

        return limit(-1.0, factor, 1.0);
    }

    private int guessFactorIndex(
            EnemyWave wave,
            Point2D.Double targetLocation) {

        double factor =
               guessFactor(
                        wave,
                        targetLocation);

        double middle =
                (DANGER_BINS - 1) / 2.0;

        return (int) Math.round(
                limit(
                        0,
                        factor * middle + middle,
                        DANGER_BINS - 1));
    }

    // ========================================
    // VERSION 3: LEARN DANGEROUS ANGLES
    // ========================================

    private void logWaveHit(
            EnemyWave wave,
            Point2D.Double hitLocation) {

        int index =
                guessFactorIndex(
                        wave,
                        hitLocation);

        for (int i = 0;
                i < DANGER_BINS;
                i++) {

            double difference =
                    index - i;

            double weight =
                    1.0 / (
                            difference * difference
                                    + 1.0);

            surfDanger[i] += weight;
        }
    }

    // ========================================
    // VERSION 3: MATCH BULLET TO WAVE
    // ========================================

    private EnemyWave matchEnemyWave(
            Bullet bullet,
            Point2D.Double bulletLocation,
            long eventTime) {

        EnemyWave bestWave = null;

        double smallestError =
                Double.POSITIVE_INFINITY;

        for (EnemyWave wave : enemyWaves) {

            // Bullet powers must approximately match.
            if (Math.abs(
                    wave.bulletPower
                            - bullet.getPower()) > 0.15) {

                continue;
            }

            double expectedRadius =
                    wave.distanceTraveled(eventTime);

            double actualRadius =
                    wave.fireLocation.distance(
                            bulletLocation);

            double radialError =
                    Math.abs(
                            actualRadius - expectedRadius);

            if (radialError > WAVE_MATCH_TOLERANCE) {

                continue;
            }

            // Check consistency with actual
            // bullet heading.
            double expectedHeading =
                    absoluteBearing(
                            wave.fireLocation,
                            bulletLocation);

            double headingError =
                    Math.abs(
                            Utils.normalRelativeAngle(
                                    expectedHeading
                                            - bullet.getHeadingRadians()));

            if (headingError > 0.35) {
                continue;
            }

            double matchError =
                    radialError
                            + headingError * 50.0;

           if (matchError < smallestError) {

                smallestError = matchError;

                bestWave = wave;
            }
        }

        return bestWave;
    }

    @Override
    public void onBulletHit(BulletHitEvent e) {

        knownEnemyDamage +=
                bulletDamage(
                        e.getBullet().getPower());
    }

    @Override
    public void onHitByBullet(
            HitByBulletEvent e) {

        Bullet bullet = e.getBullet();

        knownEnemyEnergyGain +=
                3.0 * bullet.getPower();

        Point2D.Double hitLocation =
                new Point2D.Double(
                        bullet.getX(),
                        bullet.getY());

        EnemyWave hitWave =
                matchEnemyWave(
                        bullet,
                        hitLocation,
                        e.getTime());

        if (hitWave != null) {

            // Learn from the observed hit.
            logWaveHit(
                    hitWave,
                    hitLocation);

            enemyWaves.remove(hitWave);

            wavesMatched++;

        } else {

            unmatchedHits++;
        }

        // Preserve Version 2 evasive response.
        reverseDirection();
    }

    @Override
    public void onBulletHitBullet(
            BulletHitBulletEvent e) {

        Bullet enemyBullet =
                e.getHitBullet();

        Point2D.Double bulletLocation =
                new Point2D.Double(
                        enemyBullet.getX(),
                        enemyBullet.getY());

        EnemyWave interceptedWave =
                matchEnemyWave(
                       enemyBullet,
                        bulletLocation,
                        e.getTime());

        if (interceptedWave != null) {

            enemyWaves.remove(
                    interceptedWave);

            wavesIntercepted++;
        }
    }

    private void reverseDirection() {

        if (getTime() - lastDirectionChange >= 12) {

            moveDirection = -moveDirection;

            lastDirectionChange = getTime();

            nextDirectionChange = getTime()
                    + 25 + random.nextInt(40);
        }
    }

    // ========================================
    // VERSION 3: ADAPTIVE MOVEMENT
    // ========================================

    private void adaptiveMovement(
            ScannedRobotEvent e,
            double absoluteBearing,
            boolean enemyFired) {

        double distance = e.getDistance();

        // Prefer wave-based decisions when
        // a bullet wave is approaching.
        boolean activelyEvading =
                evadeClosestWave();

        if (!activelyEvading) {

            // Preserve Version 2 movement
            // when there is no immediate wave.
            if (enemyFired
                    && random.nextDouble()
                            < DODGE_PROBABILITY) {

                reverseDirection();
            }

            if (getTime() >= nextDirectionChange) {

                reverseDirection();
            }
        }

        double distanceError =
                (distance - PREFERRED_DISTANCE)
                        / PREFERRED_DISTANCE;

        double approach =
                limit(
                        -0.65,
                        distanceError,
                        0.65);

        double desiredAngle =
                absoluteBearing
                        + moveDirection
                        * (Math.PI / 2 - approach);

        // Follow the same orbital reference
        // used by the wave predictor.
        if (activelyEvading) {

            EnemyWave wave = getClosestWave();

            if (wave != null) {

                desiredAngle =
                        absoluteBearing(
                                myLocation(),
                                wave.fireLocation)
                                + moveDirection
                                * Math.PI / 2;
            }
        }

        Point2D.Double location =
               myLocation();

        double safeAngle =
                wallSmooth(
                        location,
                        desiredAngle,
                        moveDirection);

        double correction =
                Math.abs(
                        Utils.normalRelativeAngle(
                                safeAngle
                                        - desiredAngle));

        if (activelyEvading) {

            setMaxVelocity(8);

        } else if (correction > 0.7) {

            setMaxVelocity(5);

        } else {

            setMaxVelocity(8);
        }

        moveAtAngle(safeAngle);
    }

    // ========================================
    // VERSION 3: ENEMY WAVE TRACKING
    // ========================================

    private static final int DANGER_BINS = 47;

    private static final double WAVE_MATCH_TOLERANCE = 45.0;
    private static final double WAVE_PASS_MARGIN = 60.0;

    private final List<EnemyWave> enemyWaves =
            new ArrayList<>();

    // Preserve learned statistics between rounds.
    private static final double[] surfDanger =
            new double[DANGER_BINS];

    private static String learnedOpponent = "";

    // Previous scan positions
    private Point2D.Double previousEnemyLocation;
    private Point2D.Double previousRobotLocation;

    private int previousLateralDirection = 1;

    // Diagnostic counters
    private int wavesDetected = 0;
    private int wavesPassed = 0;
    private int wavesMatched = 0;
    private int wavesIntercepted = 0;
    private int unmatchedHits = 0;
    private int waveDodges = 0;

    // ========================================
    // ENEMY WAVE REPRESENTATION
    // ========================================

    private static class EnemyWave {

        Point2D.Double fireLocation;

        long fireTime;

        double bulletPower;
        double bulletVelocity;

        double directAngle;

        int direction;

        boolean dodgeEvaluated = false;

        double distanceTraveled(long currentTime) {

            return Math.max(
                    0,
                    currentTime - fireTime
            ) * bulletVelocity;
        }

        double distanceRemaining(
                Point2D.Double location,
                long currentTime) {

            return fireLocation.distance(location)
                    - distanceTraveled(currentTime);
        }

        double ticksRemaining(
                Point2D.Double location,
                long currentTime) {

            return distanceRemaining(
                    location,
                    currentTime
            ) / bulletVelocity;
        }

        double maxEscapeAngle() {

            return Math.asin(
                    8.0 / bulletVelocity);
        }
    }

    // ========================================
    // VERSION 3: PREDICT FUTURE POSITION
    // ========================================

    private Point2D.Double predictWavePosition(
            EnemyWave wave,
            int orientation) {

        Point2D.Double predicted =
                myLocation();

        double predictedHeading =
                getHeadingRadians();

        double predictedVelocity =
                getVelocity();

        long predictionTime = getTime();

        for (int i = 0; i < 80; i++) {

            double bearing =
                    absoluteBearing(
                            predicted,
                            wave.fireLocation);

            double desiredAngle =
                    bearing
                            + orientation
                            * Math.PI / 2;

            desiredAngle =
                    wallSmooth(
                            predicted,
                            desiredAngle,
                            orientation);

            double turn =
                    Utils.normalRelativeAngle(
                            desiredAngle
                                    - predictedHeading);

            int driveDirection = 1;

            if (Math.abs(turn) > Math.PI / 2) {

                turn =
                        Utils.normalRelativeAngle(
                                turn + Math.PI);

                driveDirection = -1;
            }

            // Estimate maximum body turn rate.
            double maxTurn =
                    Math.toRadians(
                            10.0
                                    - 0.75
                                    * Math.abs(
                                            predictedVelocity));

            predictedHeading =
                    Utils.normalAbsoluteAngle(
                            predictedHeading
                                    + limit(
                                            -maxTurn,
                                            turn,
                                            maxTurn));

            // Approximate acceleration and braking.
            double targetVelocity =
                    8.0 * driveDirection;

           double acceleration =
                    predictedVelocity
                            * driveDirection < 0
                            ? 2.0 : 1.0;

            predictedVelocity +=
                    limit(
                            -acceleration,
                            targetVelocity
                                    - predictedVelocity,
                            acceleration);

            predictedVelocity =
                    limit(
                            -8.0,
                            predictedVelocity,
                            8.0);

            predicted =
                    project(
                            predicted,
                            predictedHeading,
                            predictedVelocity);

            predicted.x =
                    limit(
                            18.0,
                            predicted.x,
                            battlefieldWidth - 18.0);

            predicted.y =
                    limit(
                            18.0,
                            predicted.y,
                            battlefieldHeight - 18.0);

            predictionTime++;

            double waveRadius =
                    wave.distanceTraveled(
                            predictionTime);

            if (waveRadius + 18.0
                    >= wave.fireLocation.distance(
                            predicted)) {

                break;
            }
        }

        return predicted;
    }

    // ========================================
    // VERSION 3: EVALUATE MOVEMENT DANGER
    // ========================================

    private double evaluateWaveDanger(
            EnemyWave wave,
            int orientation) {

        Point2D.Double predicted =
                predictWavePosition(
                        wave,
                        orientation);

        int index =
                guessFactorIndex(
                        wave,
                        predicted);

        double danger = 0.0;

        // Evaluate the robot's approximate
        // width across nearby danger bins.
        double distance =
                wave.fireLocation.distance(
                        predicted);

        double angularWidth =
                Math.atan2(
                        18.0,
                        Math.max(1.0, distance));

        int binWidth =
                Math.max(
                        1,
                        (int) Math.ceil(
                                angularWidth
                                        / wave.maxEscapeAngle()
                                        * (DANGER_BINS - 1)
                                        / 2.0));

        int start =
                Math.max(
                        0,
                        index - binWidth);

        int end =
                Math.min(
                        DANGER_BINS - 1,
                        index + binWidth);

        for (int i = start; i <= end; i++) {

           danger += surfDanger[i];
        }

        danger /= Math.max(
                1,
                end - start + 1);

        // Small penalty for predicted positions
        // near the battlefield boundary.
        double wallDistance =
                Math.min(
                        Math.min(
                                predicted.x,
                                battlefieldWidth
                                        - predicted.x),
                        Math.min(
                                predicted.y,
                                battlefieldHeight
                                        - predicted.y));

        double wallPenalty =
                Math.max(
                        0.0,
                        (60.0 - wallDistance)
                                / 60.0);

        return danger + wallPenalty * 0.25;
    }

    // ========================================
    // VERSION 3: WAVE-BASED EVASION
    // ========================================

    private boolean evadeClosestWave() {

        EnemyWave wave =
                getClosestWave();

        if (wave == null) {
            return false;
        }

        double ticks =
                wave.ticksRemaining(
                        myLocation(),
                        getTime());

        // Evaluate the wave once it becomes
        // an approaching threat.
        if (ticks > 25.0 || ticks <= 2.0) {
            return false;
        }

        if (!wave.dodgeEvaluated) {

            double currentDanger =
                    evaluateWaveDanger(
                            wave,
                            moveDirection);

            double reverseDanger =
                    evaluateWaveDanger(
                            wave,
                            -moveDirection);

            // Require a meaningful improvement
            // before changing direction.
            if (reverseDanger + 0.03
                    < currentDanger) {

                moveDirection = -moveDirection;

                lastDirectionChange =
                        getTime();

                nextDirectionChange =
                        getTime() + 30;

                waveDodges++;
            }

            wave.dodgeEvaluated = true;
        }

        return true;
    }

    // ========================================
    // VERSION 3: WAVE UTILITIES
    // ========================================

    private double limit(
            double minimum,
            double value,
            double maximum) {

        return Math.max(
                minimum,
                Math.min(value, maximum));
    }

    private double absoluteBearing(
            Point2D.Double source,
            Point2D.Double target) {

        return Math.atan2(
                target.x - source.x,
                target.y - source.y);
    }

    private double bulletVelocity(double power) {

        return 20.0 - 3.0 * power;
    }

    private double bulletDamage(double power) {

        return 4.0 * power
                + Math.max(
                        0.0,
                        2.0 * (power - 1.0));
    }

    private Point2D.Double myLocation() {

        return new Point2D.Double(
                getX(),
                getY());
    }

    // ========================================
    // RADAR CONTROL
    // ========================================

    private void lockRadar(double absoluteBearing) {

        double radarTurn =
                Utils.normalRelativeAngle(
                        absoluteBearing
                                - getRadarHeadingRadians());

        setTurnRadarRightRadians(radarTurn * 2.0);
    }


    // ========================================
    // PREDICTIVE TARGETING
    // ========================================

    private void predictiveTargeting(
            ScannedRobotEvent e,
            double absoluteBearing) {

        double distance = e.getDistance();

        // Calculate bullet power based on distance.
        double power = Math.min(
                3.0,
                Math.max(0.1, 450.0 / distance));

        // Prevent excessive energy consumption.
        power = Math.min(
                power,
                getEnergy() - 0.1);

        if (power < 0.1) {
            return;
        }

        // Calculate the enemy's current position.
        double x = getX()
                + Math.sin(absoluteBearing) * distance;

        double y = getY()
                + Math.cos(absoluteBearing) * distance;

        // Calculate enemy velocity components.
        double vx =
                Math.sin(e.getHeadingRadians())
                        * e.getVelocity();

        double vy =
                Math.cos(e.getHeadingRadians())
                        * e.getVelocity();

        // Calculate bullet velocity.
        double speed = 20.0 - 3.0 * power;

        // Predict the enemy's future position.
        for (int tick = 1; tick <= 120; tick++) {

            x = Math.max(
                    18,
                    Math.min(
                            battlefieldWidth - 18,
                            x + vx));

            y = Math.max(
                    18,
                    Math.min(
                            battlefieldHeight - 18,
                            y + vy));

            double predictedDistance =
                    Math.hypot(
                            x - getX(),
                            y - getY());

            if (predictedDistance <= speed * tick) {
                break;
            }
        }

        // Calculate the required gun rotation.
        double gunTurn =
                Utils.normalRelativeAngle(
                        Math.atan2(
                                x - getX(),
                                y - getY())
                                - getGunHeadingRadians());

        // Rotate the gun toward the predicted position.
        setTurnGunRightRadians(gunTurn);

        // Fire only when the gun is sufficiently aligned.
        if (getGunHeat() == 0
                && Math.abs(gunTurn)
                < Math.min(0.08, 18.0 / distance)) {

            setFire(power);
        }
    }

    @Override
    public void run() {

        battlefieldWidth = getBattleFieldWidth();
        battlefieldHeight = getBattleFieldHeight();

        setBodyColor(new Color(40, 90, 160));
        setGunColor(new Color(220, 220, 220));
        setRadarColor(new Color(240, 180, 40));

        setAdjustGunForRobotTurn(true);
        setAdjustRadarForGunTurn(true);
        setAdjustRadarForRobotTurn(true);

        setMaxVelocity(8);

        // Process energy-changing events before scans.
        setEventPriority("BulletHitEvent", 80);
        setEventPriority("HitByBulletEvent", 80);
        setEventPriority("HitRobotEvent", 80);
        setEventPriority("BulletHitBulletEvent", 80);
        setEventPriority("ScannedRobotEvent", 10);

        enemyWaves.clear();

        previousEnemyLocation = null;
        previousRobotLocation = null;

        lastEnemyEnergy = 100.0;
        lastScanTime = -1;

        knownEnemyDamage = 0.0;
        knownEnemyEnergyGain = 0.0;

        wavesDetected = 0;
        wavesPassed = 0;
        wavesMatched = 0;
        wavesIntercepted = 0;
        unmatchedHits = 0;
        waveDodges = 0;

        setTurnRadarRightRadians(
                Double.POSITIVE_INFINITY);

        while (true) {

            // Update all incoming bullet waves.
            updateEnemyWaves();

            // Recover radar lock.
            if (getRadarTurnRemaining() == 0
                    || getTime() - lastScanTime > 3) {

                setTurnRadarRightRadians(
                        Double.POSITIVE_INFINITY);
            }

            execute();
        }
    }


    @Override
    public void onScannedRobot(
            ScannedRobotEvent e) {

        double absoluteBearing =
                getHeadingRadians()
                        + e.getBearingRadians();

        // Reset learned statistics if the
        // opponent changes between battles.
        if (!e.getName().equals(
                learnedOpponent)) {

            Arrays.fill(
                    surfDanger,
                    0.0);

            learnedOpponent = e.getName();
        }

        // Maintain radar lock.
        lockRadar(absoluteBearing);

        // Detect enemy shots and create waves.
        boolean enemyFired =
                detectEnemyFire(e);

        // Update tracked enemy waves.
        updateEnemyWaves();

        // Use wave-aware movement.
        adaptiveMovement(
                e,
                absoluteBearing,
                enemyFired);

        // Preserve Version 1 targeting.
        predictiveTargeting(
                e,
                absoluteBearing);
    }

    @Override
    public void onHitWall(HitWallEvent e) {
        moveDirection = -moveDirection;
    }

    @Override
    public void onHitRobot(HitRobotEvent e) {

        // Account for estimated collision damage.
        knownEnemyDamage += 0.6;

        moveDirection = -moveDirection;

        lastDirectionChange = getTime();

        nextDirectionChange =
                getTime() + 30;

        double escapeAngle =
                getHeadingRadians()
                        + e.getBearingRadians()
                        + Math.PI;

        escapeAngle =
                wallSmooth(
                        myLocation(),
                        escapeAngle,
                        moveDirection);

        setMaxVelocity(8);

        moveAtAngle(escapeAngle);
    }

    // ========================================
    // VERSION 3: ROUND DIAGNOSTICS
    // ========================================

    @Override
    public void onRoundEnded(
            RoundEndedEvent e) {

        int totalHits =
                wavesMatched + unmatchedHits;

        double matchRate =
                totalHits > 0
                        ? 100.0 * wavesMatched
                                / totalHits
                        : 0.0;

        out.println(
                "========== VERSION 3 ==========");

        out.println(
                "Round: " + getRoundNum());

        out.println(
                "Waves detected: "
                        + wavesDetected);

        out.println(
                "Waves passed: "
                        + wavesPassed);

        out.println(
                "Waves matched: "
                        + wavesMatched);

        out.println(
                "Waves intercepted: "
                        + wavesIntercepted);

        out.println(
                "Unmatched hits: "
                        + unmatchedHits);

        out.println(
                "Active waves: "
                        + enemyWaves.size());

        out.println(
                "Wave dodges: "
                        + waveDodges);

        out.println(
                "Hit match rate: "
                        + String.format(
                                "%.2f",
                                matchRate)
                        + "%");

        out.println(
                "================================");
    }

    @Override
    public void onPaint(Graphics2D g) {

        for (EnemyWave wave : enemyWaves) {

            double radius =
                    wave.distanceTraveled(
                            getTime());

            g.setColor(
                    new Color(
                            255, 60, 60, 100));

            g.drawOval(
                    (int) (wave.fireLocation.x
                            - radius),

                    (int) (wave.fireLocation.y
                            - radius),

                    (int) (radius * 2),

                    (int) (radius * 2));

            g.fillOval(
                    (int) wave.fireLocation.x - 3,

                    (int) wave.fireLocation.y - 3,

                    6,
                    6);
        }

        EnemyWave closest =
                getClosestWave();

        if (closest != null) {

            Point2D.Double left =
                    predictWavePosition(
                            closest,
                            -1);

            Point2D.Double right =
                    predictWavePosition(
                            closest,
                            1);

            g.setColor(Color.GREEN);

            g.fillOval(
                    (int) left.x - 5,
                    (int) left.y - 5,
                    10,
                    10);

            g.setColor(Color.YELLOW);

            g.fillOval(
                    (int) right.x - 5,
                    (int) right.y - 5,
                    10,
                    10);
        }
    }

}

