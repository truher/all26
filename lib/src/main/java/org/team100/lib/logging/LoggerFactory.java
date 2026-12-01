package org.team100.lib.logging;

import java.util.OptionalDouble;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;
import java.util.function.LongSupplier;
import java.util.function.Supplier;

import org.team100.lib.camera.NoisyCalibration;
import org.team100.lib.dynamics.prr.PRREffort;
import org.team100.lib.geometry.prr.PRRAcceleration;
import org.team100.lib.geometry.prr.PRRConfig;
import org.team100.lib.geometry.prr.PRRVelocity;
import org.team100.lib.geometry.r2.VelocityR2;
import org.team100.lib.geometry.se2.AccelerationSE2;
import org.team100.lib.geometry.se2.DeltaSE2;
import org.team100.lib.geometry.se2.VelocitySE2;
import org.team100.lib.geometry.se2_universal_cover.WindingPose2d;
import org.team100.lib.geometry.se2_universal_cover.WindingWaypointSE2;
import org.team100.lib.localization.LocalizerEstimate;
import org.team100.lib.logging.primitive.PrimitiveLogger;
import org.team100.lib.path.se2.PathSE2Point;
import org.team100.lib.reference.r1.SetpointsR1;
import org.team100.lib.reference.r1.VelocitySetpointsR1;
import org.team100.lib.state.ControlR1;
import org.team100.lib.state.ControlSE2;
import org.team100.lib.state.StateR1;
import org.team100.lib.state.StateSE2;
import org.team100.lib.state.VelocityControlR1;
import org.team100.lib.state.VelocityControlSE2;
import org.team100.lib.state.WindingControlSE2;
import org.team100.lib.state.WindingStateSE2;
import org.team100.lib.subsystems.swerve.module.state.SwerveModulePosition100;
import org.team100.lib.subsystems.swerve.module.state.SwerveModulePositions;
import org.team100.lib.trajectory.se2.TrajectorySE2Entry;
import org.team100.lib.uncertainty.IsotropicNoiseSE2;
import org.team100.lib.uncertainty.NoisyTransform3d;
import org.team100.lib.uncertainty.VariableR1;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.DrivetrainSplineSample;
import org.wpilib.util.struct.Struct;

/**
 * This is the logger factory class.
 * 
 * The use pattern is:
 * 
 * * pass this through the tree of constructors
 * * each class makes a "child" -- the logger tree follows instantiation
 * * use the child to create logger instances as members
 * * use the member logger instances at whatever site you want
 * 
 * In general you shouldn't keep references to this factory; let the top level
 * container keep the root reference.
 * 
 * Don't use slashes in names, it confuses Glass.
 */
public class LoggerFactory {
    private final Supplier<Level> m_level;
    private final String m_root;
    private final PrimitiveLogger m_pLogger;

    public LoggerFactory(
            Supplier<Level> level,
            String root,
            PrimitiveLogger primitiveLogger) {
        if (root.startsWith("/"))
            throw new IllegalArgumentException("don't lead with a slash");
        m_level = level;
        m_root = root;
        m_pLogger = primitiveLogger;
    }

    /**
     * Use this to create a child logger that describes the purpose of the
     * subordinate thing, e.g. the "left" thing or the "right" thing.
     * 
     * Each child level is separated by slashes, to make a tree in glass.
     */
    public LoggerFactory name(String stem) {
        return new LoggerFactory(m_level, root(stem), m_pLogger);
    }

    /**
     * Use this to create a child logger that describes concrete type. This used to
     * be customizable, so multiple concrete types could log into the same key
     * space, but we never used that ability, so I took it out.
     */
    public LoggerFactory type(Object obj) {
        return name(obj.getClass().getSimpleName());
    }

    public String getRoot() {
        return m_root;
    }

    /** @return root/stem */
    public String root(String stem) {
        return m_root + "/" + stem;
    }

    /** @return a/b */
    public String join(String a, String b) {
        return a + "/" + b;
    }

    ////////////////////

    private boolean allow(Level level) {
        Level allowed = m_level.get();
        if (allowed == Level.COMP && level == Level.COMP) {
            // comp mode allows COMP level regardless of enablement.
            return true;
        }
        return allowed.admit(level);
    }

    ///////////////////
    //
    // logger inner classes
    //

    public class BooleanLogger {
        private final Level m_level;
        private final PrimitiveLogger.PrimitiveBooleanLogger m_primitiveLogger;

        BooleanLogger(Level level, String leaf) {
            m_level = level;
            m_primitiveLogger = m_pLogger.booleanLogger(root(leaf));
            // publish a value so we can see it in glass
            m_primitiveLogger.log(false);
        }

        public void log(BooleanSupplier vals) {
            if (!allow(m_level))
                return;
            boolean val = vals.getAsBoolean();
            m_primitiveLogger.log(val);
        }
    }

    public BooleanLogger booleanLogger(Level level, String leaf) {
        return new BooleanLogger(level, leaf);
    }

    public class DoubleLogger {
        private final Level m_level;
        private final PrimitiveLogger.PrimitiveDoubleLogger m_primitiveLogger;

        DoubleLogger(Level level, String leaf) {
            m_level = level;
            m_primitiveLogger = m_pLogger.doubleLogger(root(leaf));
            // publish a value so we can see it in glass
            m_primitiveLogger.log(0);
        }

        public void log(DoubleSupplier vals) {
            if (!allow(m_level))
                return;
            double val = vals.getAsDouble();
            m_primitiveLogger.log(val);
        }

        public void log(Supplier<Double> vals) {
            if (!allow(m_level))
                return;
            Double val = vals.get();
            if (val != null)
                m_primitiveLogger.log(val.doubleValue());
        }
    }

    public DoubleLogger doubleLogger(Level level, String leaf) {
        return new DoubleLogger(level, leaf);
    }

    public class IntLogger {
        private final Level m_level;
        private final PrimitiveLogger.PrimitiveIntLogger m_primitiveLogger;

        IntLogger(Level level, String leaf) {
            m_level = level;
            m_primitiveLogger = m_pLogger.intLogger(root(leaf));
            // publish a value so we can see it in glass
            m_primitiveLogger.log(0);
        }

        public void log(IntSupplier vals) {
            if (!allow(m_level))
                return;
            int val = vals.getAsInt();
            m_primitiveLogger.log(val);
        }
    }

    public IntLogger intLogger(Level level, String leaf) {
        return new IntLogger(level, leaf);
    }

    public class DoubleArrayLogger {
        private final Level m_level;
        private final PrimitiveLogger.PrimitiveDoubleArrayLogger m_primitiveLogger;

        DoubleArrayLogger(Level level, String leaf) {
            m_level = level;
            m_primitiveLogger = m_pLogger.doubleArrayLogger(root(leaf));
            // publish an empty value so we can see it in glass
            m_primitiveLogger.log(new double[0]);
        }

        public void log(Supplier<double[]> vals) {
            if (!allow(m_level))
                return;
            double[] val = vals.get();
            m_primitiveLogger.log(val);
        }
    }

    public DoubleArrayLogger doubleArrayLogger(Level level, String leaf) {
        return new DoubleArrayLogger(level, leaf);
    }

    public class LongLogger {
        private final Level m_level;
        private final PrimitiveLogger.PrimitiveLongLogger m_primitiveLogger;

        LongLogger(Level level, String leaf) {
            m_level = level;
            m_primitiveLogger = m_pLogger.longLogger(root(leaf));
            // publish a value so we can see it in glass
            m_primitiveLogger.log(0);
        }

        public void log(LongSupplier vals) {
            if (!allow(m_level))
                return;
            long val = vals.getAsLong();
            m_primitiveLogger.log(val);
        }
    }

    public LongLogger longLogger(Level level, String leaf) {
        return new LongLogger(level, leaf);
    }

    /**
     * Note! Strings can be expensive to produce in Java. Make sure you are using a
     * supplier with this logger, so you don't generate a string if you're not
     * actually going to log it (e.g. because you're running at a coarse log level)
     */
    public class StringLogger {
        private final Level m_level;
        private final PrimitiveLogger.PrimitiveStringLogger m_primitiveLogger;

        StringLogger(Level level, String leaf) {
            m_level = level;
            m_primitiveLogger = m_pLogger.stringLogger(root(leaf));
            // publish a value so we can see it in glass
            m_primitiveLogger.log("");
        }

        public void log(Supplier<String> vals) {
            if (!allow(m_level))
                return;
            String val = vals.get();
            m_primitiveLogger.log(val);
        }
    }

    public StringLogger stringLogger(Level level, String leaf) {
        return new StringLogger(level, leaf);
    }

    public class OptionalDoubleLogger {
        private final Level m_level;
        private final PrimitiveLogger.PrimitiveDoubleLogger m_primitiveLogger;

        OptionalDoubleLogger(Level level, String leaf) {
            m_level = level;
            m_primitiveLogger = m_pLogger.doubleLogger(root(leaf));
            // publish a value so we can see it in glass
            m_primitiveLogger.log(0);
        }

        public void log(Supplier<OptionalDouble> vals) {
            if (!allow(m_level))
                return;
            OptionalDouble val = vals.get();
            if (val.isPresent()) {
                m_primitiveLogger.log(val.getAsDouble());
            }
        }
    }

    public OptionalDoubleLogger optionalDoubleLogger(Level level, String leaf) {
        return new OptionalDoubleLogger(level, leaf);
    }

    public class EnumLogger {
        private final Level m_level;
        private final PrimitiveLogger.PrimitiveStringLogger m_primitiveLogger;

        EnumLogger(Level level, String leaf) {
            m_level = level;
            m_primitiveLogger = m_pLogger.stringLogger(root(leaf));
        }

        public void log(Supplier<Enum<?>> vals) {
            if (!allow(m_level))
                return;
            String val = vals.get().name();
            m_primitiveLogger.log(val);
        }
    }

    public EnumLogger enumLogger(Level level, String leaf) {
        return new EnumLogger(level, leaf);
    }

    public class Pose2dLogger {
        private final Level m_level;
        private final Translation2dLogger m_translation2dLogger;
        private final Rotation2dLogger m_rotation2dLogger;

        Pose2dLogger(Level level, String leaf) {
            m_level = level;
            m_translation2dLogger = translation2dLogger(level, join(leaf, "translation"));
            m_rotation2dLogger = rotation2dLogger(level, join(leaf, "rotation"));
        }

        public void log(Supplier<Pose2d> vals) {
            if (!allow(m_level))
                return;
            Pose2d val = vals.get();
            m_translation2dLogger.log(val::getTranslation);
            m_rotation2dLogger.log(val::getRotation);
        }
    }

    public Pose2dLogger pose2dLogger(Level level, String leaf) {
        return new Pose2dLogger(level, leaf);
    }

    public class WindingPose2dLogger {
        private final Level m_level;
        private final Translation2dLogger m_translation2dLogger;
        private final DoubleLogger m_rotation2dLogger;

        WindingPose2dLogger(Level level, String leaf) {
            m_level = level;
            m_translation2dLogger = translation2dLogger(level, join(leaf, "translation"));
            m_rotation2dLogger = doubleLogger(level, join(leaf, "rotation"));
        }

        public void log(Supplier<WindingPose2d> vals) {
            if (!allow(m_level))
                return;
            WindingPose2d val = vals.get();
            m_translation2dLogger.log(val::getTranslation);
            m_rotation2dLogger.log(val::getRotation);
        }
    }

    public WindingPose2dLogger WindingPose2dLogger(Level level, String leaf) {
        return new WindingPose2dLogger(level, leaf);
    }

    public class Transform3dLogger {
        private final Level m_level;
        private final Translation3dLogger m_translation3dLogger;
        private final Rotation3dLogger m_rotation3dLogger;

        Transform3dLogger(Level level, String leaf) {
            m_level = level;
            m_translation3dLogger = translation3dLogger(level, join(leaf, "translation"));
            m_rotation3dLogger = rotation3dLogger(level, join(leaf, "rotation"));
        }

        public void log(Supplier<Transform3d> vals) {
            if (!allow(m_level))
                return;
            Transform3d val = vals.get();
            m_translation3dLogger.log(val::getTranslation);
            m_rotation3dLogger.log(val::getRotation);
        }
    }

    public Transform3dLogger transform3dLogger(Level level, String leaf) {
        return new Transform3dLogger(level, leaf);
    }

    /** Logs each field with its own sigma. */
    public class NoisyTransform3dLogger {
        private final Level m_level;
        private final VariableR1Logger m_x;
        private final VariableR1Logger m_y;
        private final VariableR1Logger m_z;
        private final VariableR1Logger m_rx;
        private final VariableR1Logger m_ry;
        private final VariableR1Logger m_rz;

        NoisyTransform3dLogger(Level level, String leaf) {
            m_level = level;
            m_x = variableR1Logger(level, join(leaf, "x"));
            m_y = variableR1Logger(level, join(leaf, "y"));
            m_z = variableR1Logger(level, join(leaf, "z"));
            m_rx = variableR1Logger(level, join(leaf, "rx"));
            m_ry = variableR1Logger(level, join(leaf, "ry"));
            m_rz = variableR1Logger(level, join(leaf, "rz"));
        }

        public void log(Supplier<NoisyTransform3d> vals) {
            if (!allow(m_level))
                return;
            NoisyTransform3d val = vals.get();
            m_x.log(val::x);
            m_y.log(val::y);
            m_z.log(val::z);
            m_rx.log(val::rx);
            m_ry.log(val::ry);
            m_rz.log(val::rz);
        }
    }

    public NoisyTransform3dLogger noisyTransform3dLogger(Level level, String leaf) {
        return new NoisyTransform3dLogger(level, leaf);
    }

    /** Logs each field with its own sigma. */
    public class NoisyCalibrationLogger {
        private final Level m_level;
        private final VariableR1Logger m_fx;
        private final VariableR1Logger m_fy;
        private final VariableR1Logger m_s;
        private final VariableR1Logger m_u0;
        private final VariableR1Logger m_v0;
        private final VariableR1Logger m_k1;
        private final VariableR1Logger m_k2;
        private final VariableR1Logger m_p1;
        private final VariableR1Logger m_p2;

        NoisyCalibrationLogger(Level level, String leaf) {
            m_level = level;
            m_fx = variableR1Logger(level, join(leaf, "fx"));
            m_fy = variableR1Logger(level, join(leaf, "fy"));
            m_s = variableR1Logger(level, join(leaf, "s"));
            m_u0 = variableR1Logger(level, join(leaf, "u0"));
            m_v0 = variableR1Logger(level, join(leaf, "v0"));
            m_k1 = variableR1Logger(level, join(leaf, "k1"));
            m_k2 = variableR1Logger(level, join(leaf, "k2"));
            m_p1 = variableR1Logger(level, join(leaf, "p1"));
            m_p2 = variableR1Logger(level, join(leaf, "p2"));
        }

        public void log(Supplier<NoisyCalibration> vals) {
            if (!allow(m_level))
                return;
            NoisyCalibration val = vals.get();
            m_fx.log(val::fx);
            m_fy.log(val::fy);
            m_s.log(val::s);
            m_u0.log(val::u0);
            m_v0.log(val::v0);
            m_k1.log(val::k1);
            m_k2.log(val::k2);
            m_p1.log(val::p1);
            m_p2.log(val::p2);
        }
    }

    public NoisyCalibrationLogger noisyCalibrationLogger(Level level, String leaf) {
        return new NoisyCalibrationLogger(level, leaf);
    }

    public class Translation3dLogger {
        private final Level m_level;
        private final DoubleLogger m_xLogger;
        private final DoubleLogger m_yLogger;
        private final DoubleLogger m_zLogger;

        Translation3dLogger(Level level, String leaf) {
            m_level = level;
            m_xLogger = doubleLogger(level, join(leaf, "x"));
            m_yLogger = doubleLogger(level, join(leaf, "y"));
            m_zLogger = doubleLogger(level, join(leaf, "z"));
        }

        public void log(Supplier<Translation3d> vals) {
            if (!allow(m_level))
                return;
            Translation3d val = vals.get();
            m_xLogger.log(val::getX);
            m_yLogger.log(val::getY);
            m_zLogger.log(val::getZ);
        }
    }

    public Translation3dLogger translation3dLogger(Level level, String leaf) {
        return new Translation3dLogger(level, leaf);
    }

    public class Rotation3dLogger {
        private final Level m_level;
        private final DoubleLogger m_rollLogger;
        private final DoubleLogger m_pitchLogger;
        private final DoubleLogger m_yawLogger;

        Rotation3dLogger(Level level, String leaf) {
            m_level = level;
            m_rollLogger = doubleLogger(level, join(leaf, "roll"));
            m_pitchLogger = doubleLogger(level, join(leaf, "pitch"));
            m_yawLogger = doubleLogger(level, join(leaf, "yaw"));
        }

        public void log(Supplier<Rotation3d> vals) {
            if (!allow(m_level))
                return;
            Rotation3d val = vals.get();
            m_rollLogger.log(val::getX);
            m_pitchLogger.log(val::getY);
            m_yawLogger.log(val::getZ);
        }
    }

    public Rotation3dLogger rotation3dLogger(Level level, String leaf) {
        return new Rotation3dLogger(level, leaf);
    }

    public class Translation2dLogger {
        private final Level m_level;
        private final DoubleLogger m_xLogger;
        private final DoubleLogger m_yLogger;

        Translation2dLogger(Level level, String leaf) {
            m_level = level;
            m_xLogger = doubleLogger(level, join(leaf, "x"));
            m_yLogger = doubleLogger(level, join(leaf, "y"));
        }

        public void log(Supplier<Translation2d> vals) {
            if (!allow(m_level))
                return;
            Translation2d val = vals.get();
            m_xLogger.log(val::getX);
            m_yLogger.log(val::getY);
        }
    }

    public Translation2dLogger translation2dLogger(Level level, String leaf) {
        return new Translation2dLogger(level, leaf);
    }

    public class Rotation2dLogger {
        private final Level m_level;
        private final DoubleLogger m_radLogger;

        Rotation2dLogger(Level level, String leaf) {
            m_level = level;
            m_radLogger = doubleLogger(level, join(leaf, "rad"));
        }

        public void log(Supplier<Rotation2d> vals) {
            if (!allow(m_level))
                return;
            Rotation2d val = vals.get();
            m_radLogger.log(val::getRadians);
        }
    }

    public Rotation2dLogger rotation2dLogger(Level level, String leaf) {
        return new Rotation2dLogger(level, leaf);
    }

    public class TrajectorySE2EntryLogger {
        private final Level m_level;
        private final PathSE2PointLogger m_pose2dWithMotionLogger;
        private final DoubleLogger m_timeLogger;
        private final DoubleLogger m_velocityLogger;
        private final DoubleLogger m_accelLogger;

        TrajectorySE2EntryLogger(Level level, String leaf) {
            m_level = level;
            m_pose2dWithMotionLogger = pathSE2PointLogger(level, join(leaf, "posestate"));
            m_timeLogger = doubleLogger(level, join(leaf, "time"));
            m_velocityLogger = doubleLogger(level, join(leaf, "velocity"));
            m_accelLogger = doubleLogger(level, join(leaf, "accel"));
        }

        public void log(Supplier<TrajectorySE2Entry> vals) {
            if (!allow(m_level))
                return;
            TrajectorySE2Entry val = vals.get();
            m_pose2dWithMotionLogger.log(() -> {
                return val.point().point();
            });
            m_timeLogger.log(() -> {
                return val.point().time();
            });
            m_velocityLogger.log(() -> {
                return val.point().velocity();
            });
            m_accelLogger.log(() -> {
                return val.point().accel();
            });

        }
    }

    public TrajectorySE2EntryLogger trajectorySE2EntryLogger(Level level, String leaf) {
        return new TrajectorySE2EntryLogger(level, leaf);
    }

    public class PathSE2PointLogger {
        private final Level m_level;
        private final WindingPose2dLogger m_pose2dLogger;
        private final Rotation2dLogger m_rotation2dLogger;

        PathSE2PointLogger(Level level, String leaf) {
            m_level = level;
            m_pose2dLogger = WindingPose2dLogger(level, join(leaf, "pose"));
            m_rotation2dLogger = rotation2dLogger(level, join(leaf, "course"));
        }

        public void log(Supplier<PathSE2Point> vals) {
            if (!allow(m_level))
                return;
            WindingWaypointSE2 val = vals.get().waypoint();
            m_pose2dLogger.log(val::pose);
            m_rotation2dLogger.log(() -> val.course().toRotation());
        }
    }

    public PathSE2PointLogger pathSE2PointLogger(Level level, String leaf) {
        return new PathSE2PointLogger(level, leaf);
    }

    public class Twist2dLogger {
        private final Level m_level;
        private final DoubleLogger m_dxLogger;
        private final DoubleLogger m_dyLogger;
        private final DoubleLogger m_dthetaLogger;

        Twist2dLogger(Level level, String leaf) {
            m_level = level;
            m_dxLogger = doubleLogger(level, join(leaf, "dx"));
            m_dyLogger = doubleLogger(level, join(leaf, "dy"));
            m_dthetaLogger = doubleLogger(level, join(leaf, "dtheta"));
        }

        public void log(Supplier<Twist2d> vals) {
            if (!allow(m_level))
                return;
            Twist2d val = vals.get();
            m_dxLogger.log(() -> val.dx);
            m_dyLogger.log(() -> val.dy);
            m_dthetaLogger.log(() -> val.dtheta);
        }
    }

    public Twist2dLogger twist2dLogger(Level level, String leaf) {
        return new Twist2dLogger(level, leaf);
    }

    public class ChassisVelocitiesLogger {
        private final Level m_level;
        private final DoubleLogger m_vxLogger;
        private final DoubleLogger m_vyLogger;
        private final DoubleLogger m_omegaLogger;

        ChassisVelocitiesLogger(Level level, String leaf) {
            m_level = level;
            m_vxLogger = doubleLogger(level, join(leaf, "vx m_s"));
            m_vyLogger = doubleLogger(level, join(leaf, "vy m_s"));
            m_omegaLogger = doubleLogger(level, join(leaf, "omega rad_s"));
        }

        public void log(Supplier<ChassisVelocities> vals) {
            if (!allow(m_level))
                return;
            ChassisVelocities val = vals.get();
            m_vxLogger.log(() -> val.vx);
            m_vyLogger.log(() -> val.vy);
            m_omegaLogger.log(() -> val.omega);
        }
    }

    public ChassisVelocitiesLogger ChassisVelocitiesLogger(Level level, String leaf) {
        return new ChassisVelocitiesLogger(level, leaf);
    }

    public class ChassisAccelerationsLogger {
        private final Level m_level;
        private final DoubleLogger m_axLogger;
        private final DoubleLogger m_ayLogger;
        private final DoubleLogger m_alphaLogger;

        ChassisAccelerationsLogger(Level level, String leaf) {
            m_level = level;
            m_axLogger = doubleLogger(level, join(leaf, "ax m_s2"));
            m_ayLogger = doubleLogger(level, join(leaf, "ay m_s2"));
            m_alphaLogger = doubleLogger(level, join(leaf, "alpha rad_s2"));
        }

        public void log(Supplier<ChassisAccelerations> vals) {
            if (!allow(m_level))
                return;
            ChassisAccelerations val = vals.get();
            m_axLogger.log(() -> val.ax);
            m_ayLogger.log(() -> val.ay);
            m_alphaLogger.log(() -> val.alpha);
        }
    }

    public ChassisAccelerationsLogger ChassisAccelerationsLogger(Level level, String leaf) {
        return new ChassisAccelerationsLogger(level, leaf);
    }

    public class GlobaDeltaSE2Logger {
        private final Level m_level;
        private final DoubleLogger m_xLogger;
        private final DoubleLogger m_yLogger;
        private final DoubleLogger m_thetaLogger;

        GlobaDeltaSE2Logger(Level level, String leaf) {
            m_level = level;
            m_xLogger = doubleLogger(level, join(leaf, "x m"));
            m_yLogger = doubleLogger(level, join(leaf, "y m"));
            m_thetaLogger = doubleLogger(level, join(leaf, "theta rad"));
        }

        public void log(Supplier<DeltaSE2> vals) {
            if (!allow(m_level))
                return;
            DeltaSE2 val = vals.get();
            m_xLogger.log(val::getX);
            m_yLogger.log(val::getY);
            m_thetaLogger.log(val::getRadians);
        }
    }

    public GlobaDeltaSE2Logger DeltaSE2Logger(Level level, String leaf) {
        return new GlobaDeltaSE2Logger(level, leaf);
    }

    public class VelocitySE2Logger {
        private final Level m_level;
        private final DoubleLogger m_xLogger;
        private final DoubleLogger m_yLogger;
        private final DoubleLogger m_thetaLogger;

        VelocitySE2Logger(Level level, String leaf) {
            m_level = level;
            m_xLogger = doubleLogger(level, join(leaf, "x m_s"));
            m_yLogger = doubleLogger(level, join(leaf, "y m_s"));
            m_thetaLogger = doubleLogger(level, join(leaf, "theta rad_s"));
        }

        public void log(Supplier<VelocitySE2> vals) {
            if (!allow(m_level))
                return;
            VelocitySE2 val = vals.get();
            m_xLogger.log(val::x);
            m_yLogger.log(val::y);
            m_thetaLogger.log(val::theta);
        }
    }

    public VelocitySE2Logger VelocitySE2Logger(Level level, String leaf) {
        return new VelocitySE2Logger(level, leaf);
    }

    public class VelocityR2Logger {
        private final Level m_level;
        private final DoubleLogger m_xLogger;
        private final DoubleLogger m_yLogger;

        VelocityR2Logger(Level level, String leaf) {
            m_level = level;
            m_xLogger = doubleLogger(level, join(leaf, "x m_s"));
            m_yLogger = doubleLogger(level, join(leaf, "y m_s"));
        }

        public void log(Supplier<VelocityR2> vals) {
            if (!allow(m_level))
                return;
            VelocityR2 val = vals.get();
            m_xLogger.log(val::x);
            m_yLogger.log(val::y);
        }
    }

    public VelocityR2Logger VelocityR2Logger(Level level, String leaf) {
        return new VelocityR2Logger(level, leaf);
    }

    public class AccelerationSE2Logger {
        private final Level m_level;
        private final DoubleLogger m_xLogger;
        private final DoubleLogger m_yLogger;
        private final DoubleLogger m_thetaLogger;

        AccelerationSE2Logger(Level level, String leaf) {
            m_level = level;
            m_xLogger = doubleLogger(level, join(leaf, "x m_s_s"));
            m_yLogger = doubleLogger(level, join(leaf, "y m_s_s"));
            m_thetaLogger = doubleLogger(level, join(leaf, "theta rad_s_s"));
        }

        public void log(Supplier<AccelerationSE2> vals) {
            if (!allow(m_level))
                return;
            AccelerationSE2 val = vals.get();
            m_xLogger.log(val::x);
            m_yLogger.log(val::y);
            m_thetaLogger.log(val::theta);
        }
    }

    public AccelerationSE2Logger AccelerationSE2Logger(Level level, String leaf) {
        return new AccelerationSE2Logger(level, leaf);
    }

    public class StateR1Logger {
        private final Level m_level;
        private final DoubleLogger m_xLogger;
        private final DoubleLogger m_vLogger;

        StateR1Logger(Level level, String leaf) {
            m_level = level;
            m_xLogger = doubleLogger(level, join(leaf, "x"));
            m_vLogger = doubleLogger(level, join(leaf, "v"));
        }

        public void log(Supplier<StateR1> vals) {
            if (!allow(m_level))
                return;
            StateR1 val = vals.get();
            m_xLogger.log(() -> val.x());
            m_vLogger.log(val::v);
        }
    }

    public class ControlR1Logger {
        private final Level m_level;
        private final DoubleLogger m_xLogger;
        private final DoubleLogger m_vLogger;
        private final DoubleLogger m_aLogger;

        ControlR1Logger(Level level, String leaf) {
            m_level = level;
            m_xLogger = doubleLogger(level, join(leaf, "x"));
            m_vLogger = doubleLogger(level, join(leaf, "v"));
            m_aLogger = doubleLogger(level, join(leaf, "a"));
        }

        public void log(Supplier<ControlR1> vals) {
            if (!allow(m_level))
                return;
            if (vals == null)
                return;
            ControlR1 val = vals.get();
            if (val == null)
                return;
            m_xLogger.log(val::x);
            m_vLogger.log(val::v);
            m_aLogger.log(val::a);
        }
    }

    public ControlR1Logger ControlR1Logger(Level level, String leaf) {
        return new ControlR1Logger(level, leaf);
    }

    public class VelocityControlR1Logger {
        private final Level m_level;
        private final DoubleLogger m_vLogger;
        private final DoubleLogger m_aLogger;

        VelocityControlR1Logger(Level level, String leaf) {
            m_level = level;
            m_vLogger = doubleLogger(level, join(leaf, "v"));
            m_aLogger = doubleLogger(level, join(leaf, "a"));
        }

        public void log(Supplier<VelocityControlR1> vals) {
            if (!allow(m_level))
                return;
            VelocityControlR1 val = vals.get();
            m_vLogger.log(val::v);
            m_aLogger.log(val::a);
        }
    }

    public VelocityControlR1Logger VelocityControlR1Logger(Level level, String leaf) {
        return new VelocityControlR1Logger(level, leaf);
    }

    public class SetpointsR1Logger {
        private final Level m_level;
        private final ControlR1Logger m_current;
        private final ControlR1Logger m_next;

        SetpointsR1Logger(Level level, String leaf) {
            m_level = level;
            m_current = ControlR1Logger(level, join(leaf, "current"));
            m_next = ControlR1Logger(level, join(leaf, "next"));
        }

        public void log(Supplier<SetpointsR1> vals) {
            if (!allow(m_level))
                return;
            SetpointsR1 val = vals.get();
            m_current.log(val::current);
            m_next.log(val::next);
        }
    }

    public SetpointsR1Logger setpointsR1Logger(Level level, String leaf) {
        return new SetpointsR1Logger(level, leaf);
    }

    public class VelocitySetpointsR1Logger {
        private final Level m_level;
        private final VelocityControlR1Logger m_current;
        private final VelocityControlR1Logger m_next;

        VelocitySetpointsR1Logger(Level level, String leaf) {
            m_level = level;
            m_current = VelocityControlR1Logger(level, join(leaf, "current"));
            m_next = VelocityControlR1Logger(level, join(leaf, "next"));
        }

        public void log(Supplier<VelocitySetpointsR1> vals) {
            if (!allow(m_level))
                return;
            VelocitySetpointsR1 val = vals.get();
            m_current.log(val::current);
            m_next.log(val::next);
        }
    }

    public VelocitySetpointsR1Logger velocitySetpointsR1Logger(Level level, String leaf) {
        return new VelocitySetpointsR1Logger(level, leaf);
    }

    public class ControlSE2Logger {
        private final Level m_level;
        private final ControlR1Logger m_xLogger;
        private final ControlR1Logger m_yLogger;
        private final ControlR1Logger m_thetaLogger;

        ControlSE2Logger(Level level, String leaf) {
            m_level = level;
            m_xLogger = ControlR1Logger(level, join(leaf, "x"));
            m_yLogger = ControlR1Logger(level, join(leaf, "y"));
            m_thetaLogger = ControlR1Logger(level, join(leaf, "theta"));
        }

        public void log(Supplier<ControlSE2> vals) {
            if (!allow(m_level))
                return;
            ControlSE2 val = vals.get();
            m_xLogger.log(val::x);
            m_yLogger.log(val::y);
            m_thetaLogger.log(val::theta);
        }
    }

    public ControlSE2Logger controlSE2Logger(Level level, String leaf) {
        return new ControlSE2Logger(level, leaf);
    }

    public class WindingControlSE2Logger {
        private final Level m_level;
        private final ControlR1Logger m_xLogger;
        private final ControlR1Logger m_yLogger;
        private final ControlR1Logger m_thetaLogger;

        WindingControlSE2Logger(Level level, String leaf) {
            m_level = level;
            m_xLogger = ControlR1Logger(level, join(leaf, "x"));
            m_yLogger = ControlR1Logger(level, join(leaf, "y"));
            m_thetaLogger = ControlR1Logger(level, join(leaf, "theta"));
        }

        public void log(Supplier<WindingControlSE2> vals) {
            if (!allow(m_level))
                return;
            WindingControlSE2 val = vals.get();
            m_xLogger.log(val::x);
            m_yLogger.log(val::y);
            m_thetaLogger.log(val::theta);
        }
    }

    public WindingControlSE2Logger WindingControlSE2Logger(Level level, String leaf) {
        return new WindingControlSE2Logger(level, leaf);
    }

    public class VelocityControlSE2Logger {
        private final Level m_level;
        private final VelocityControlR1Logger m_xLogger;
        private final VelocityControlR1Logger m_yLogger;
        private final VelocityControlR1Logger m_thetaLogger;

        VelocityControlSE2Logger(Level level, String leaf) {
            m_level = level;
            m_xLogger = VelocityControlR1Logger(level, join(leaf, "x"));
            m_yLogger = VelocityControlR1Logger(level, join(leaf, "y"));
            m_thetaLogger = VelocityControlR1Logger(level, join(leaf, "theta"));
        }

        public void log(Supplier<VelocityControlSE2> vals) {
            if (!allow(m_level))
                return;
            VelocityControlSE2 val = vals.get();
            m_xLogger.log(val::x);
            m_yLogger.log(val::y);
            m_thetaLogger.log(val::theta);
        }
    }

    public VelocityControlSE2Logger velocityControlSE2Logger(Level level, String leaf) {
        return new VelocityControlSE2Logger(level, leaf);
    }

    public StateR1Logger StateR1Logger(Level level, String leaf) {
        return new StateR1Logger(level, leaf);
    }

    public class StateSE2Logger {
        private final Level m_level;
        private final StateR1Logger m_xLogger;
        private final StateR1Logger m_yLogger;
        private final StateR1Logger m_thetaLogger;

        StateSE2Logger(Level level, String leaf) {
            m_level = level;
            m_xLogger = StateR1Logger(level, join(leaf, "x"));
            m_yLogger = StateR1Logger(level, join(leaf, "y"));
            m_thetaLogger = StateR1Logger(level, join(leaf, "theta"));
        }

        public void log(Supplier<StateSE2> vals) {
            if (!allow(m_level))
                return;
            StateSE2 val = vals.get();
            m_xLogger.log(val::x);
            m_yLogger.log(val::y);
            m_thetaLogger.log(val::theta);
        }
    }

    public StateSE2Logger StateSE2Logger(Level level, String leaf) {
        return new StateSE2Logger(level, leaf);
    }

    public class WindingStateSE2Logger {
        private final Level m_level;
        private final StateR1Logger m_xLogger;
        private final StateR1Logger m_yLogger;
        private final StateR1Logger m_thetaLogger;

        WindingStateSE2Logger(Level level, String leaf) {
            m_level = level;
            m_xLogger = StateR1Logger(level, join(leaf, "x"));
            m_yLogger = StateR1Logger(level, join(leaf, "y"));
            m_thetaLogger = StateR1Logger(level, join(leaf, "theta"));
        }

        public void log(Supplier<WindingStateSE2> vals) {
            if (!allow(m_level))
                return;
            WindingStateSE2 val = vals.get();
            m_xLogger.log(val::x);
            m_yLogger.log(val::y);
            m_thetaLogger.log(val::theta);
        }
    }

    public WindingStateSE2Logger WindingStateSE2Logger(Level level, String leaf) {
        return new WindingStateSE2Logger(level, leaf);
    }

    public class SwerveModulePosition100Logger {
        private final Level m_level;
        private final DoubleLogger m_distanceLogger;
        private final Rotation2dLogger m_rotation2dLogger;

        SwerveModulePosition100Logger(Level level, String leaf) {
            m_level = level;
            m_distanceLogger = doubleLogger(level, join(leaf, "distance"));
            m_rotation2dLogger = rotation2dLogger(level, join(leaf, "angle"));
        }

        public void log(Supplier<SwerveModulePosition100> vals) {
            if (!allow(m_level))
                return;
            SwerveModulePosition100 val = vals.get();
            m_distanceLogger.log(() -> val.distanceMeters());
            if (val.unwrappedAngle().isPresent()) {
                m_rotation2dLogger.log(val.unwrappedAngle()::get);
            }
        }
    }

    public SwerveModulePosition100Logger swerveModulePosition100Logger(Level level, String leaf) {
        return new SwerveModulePosition100Logger(level, leaf);
    }

    public class SwerveModulePositionsLogger {
        private final Level m_level;

        private final SwerveModulePosition100Logger m_frontLeft;
        private final SwerveModulePosition100Logger m_frontRight;
        private final SwerveModulePosition100Logger m_rearLeft;
        private final SwerveModulePosition100Logger m_rearRight;

        SwerveModulePositionsLogger(Level level, String leaf) {
            m_level = level;
            m_frontLeft = swerveModulePosition100Logger(level, join(leaf, "front left"));
            m_frontRight = swerveModulePosition100Logger(level, join(leaf, "front right"));
            m_rearLeft = swerveModulePosition100Logger(level, join(leaf, "rear left"));
            m_rearRight = swerveModulePosition100Logger(level, join(leaf, "rear right"));
        }

        public void log(Supplier<SwerveModulePositions> vals) {
            if (!allow(m_level))
                return;
            SwerveModulePositions val = vals.get();
            m_frontLeft.log(val::frontLeft);
            m_frontRight.log(val::frontRight);
            m_rearLeft.log(val::rearLeft);
            m_rearRight.log(val::rearRight);
        }
    }

    public SwerveModulePositionsLogger swerveModulePositionsLogger(Level level, String leaf) {
        return new SwerveModulePositionsLogger(level, leaf);
    }

    public class StateLogger {
        private final Level m_level;
        private final Pose2dLogger m_poseLogger;
        private final DoubleLogger m_curvatureLogger;
        private final ChassisVelocitiesLogger m_velocityLogger;
        private final ChassisAccelerationsLogger m_accelLogger;

        StateLogger(Level level, String leaf) {
            m_level = level;
            m_poseLogger = pose2dLogger(level, join(leaf, "pose"));
            m_curvatureLogger = doubleLogger(level, join(leaf, "curvature"));
            m_velocityLogger = ChassisVelocitiesLogger(level, join(leaf, "velocity"));
            m_accelLogger = ChassisAccelerationsLogger(level, join(leaf, "accel"));
        }

        public void log(Supplier<DrivetrainSplineSample> vals) {
            if (!allow(m_level))
                return;
            DrivetrainSplineSample val = vals.get();
            m_poseLogger.log(() -> val.pose);
            m_curvatureLogger.log(() -> val.curvature);
            m_velocityLogger.log(() -> val.velocity);
            m_accelLogger.log(() -> val.acceleration);
        }
    }

    public StateLogger logState(Level level, String leaf) {
        return new StateLogger(level, leaf);
    }

    public class ConfigLogger {
        private final Level m_level;
        private final DoubleLogger m_elevator;
        private final DoubleLogger m_shoulder;
        private final DoubleLogger m_wrist;

        ConfigLogger(Level level, String leaf) {
            m_level = level;
            m_elevator = doubleLogger(level, join(leaf, "elevator"));
            m_shoulder = doubleLogger(level, join(leaf, "shoulder"));
            m_wrist = doubleLogger(level, join(leaf, "wrist"));
        }

        public void log(Supplier<PRRConfig> vals) {
            if (!allow(m_level))
                return;
            PRRConfig val = vals.get();
            m_elevator.log(val::q1);
            m_shoulder.log(val::q2);
            m_wrist.log(val::q3);
        }
    }

    public ConfigLogger logConfig(Level level, String leaf) {
        return new ConfigLogger(level, leaf);
    }

    public class PRRVelocityLogger {
        private final Level m_level;
        private final DoubleLogger m_elevator;
        private final DoubleLogger m_shoulder;
        private final DoubleLogger m_wrist;

        PRRVelocityLogger(Level level, String leaf) {
            m_level = level;
            m_elevator = doubleLogger(level, join(leaf, "elevator"));
            m_shoulder = doubleLogger(level, join(leaf, "shoulder"));
            m_wrist = doubleLogger(level, join(leaf, "wrist"));
        }

        public void log(Supplier<PRRVelocity> vals) {
            if (!allow(m_level))
                return;
            PRRVelocity val = vals.get();
            m_elevator.log(val::q1dot);
            m_shoulder.log(val::q2dot);
            m_wrist.log(val::q3dot);
        }
    }

    public PRRVelocityLogger logPRRVelocity(Level level, String leaf) {
        return new PRRVelocityLogger(level, leaf);
    }

    public class PRRAccelerationLogger {
        private final Level m_level;
        private final DoubleLogger m_elevator;
        private final DoubleLogger m_shoulder;
        private final DoubleLogger m_wrist;

        PRRAccelerationLogger(Level level, String leaf) {
            m_level = level;
            m_elevator = doubleLogger(level, join(leaf, "elevator"));
            m_shoulder = doubleLogger(level, join(leaf, "shoulder"));
            m_wrist = doubleLogger(level, join(leaf, "wrist"));
        }

        public void log(Supplier<PRRAcceleration> vals) {
            if (!allow(m_level))
                return;
            PRRAcceleration val = vals.get();
            m_elevator.log(val::q1ddot);
            m_shoulder.log(val::q2ddot);
            m_wrist.log(val::q3ddot);
        }
    }

    public PRRAccelerationLogger logPRRAcceleration(Level level, String leaf) {
        return new PRRAccelerationLogger(level, leaf);
    }

    public class PRREffortLogger {
        private final Level m_level;
        private final DoubleLogger m_elevator;
        private final DoubleLogger m_shoulder;
        private final DoubleLogger m_wrist;

        PRREffortLogger(Level level, String leaf) {
            m_level = level;
            m_elevator = doubleLogger(level, join(leaf, "elevator"));
            m_shoulder = doubleLogger(level, join(leaf, "shoulder"));
            m_wrist = doubleLogger(level, join(leaf, "wrist"));
        }

        public void log(Supplier<PRREffort> vals) {
            if (!allow(m_level))
                return;
            PRREffort val = vals.get();
            m_elevator.log(val::f1);
            m_shoulder.log(val::t2);
            m_wrist.log(val::t3);
        }
    }

    public PRREffortLogger logPRREffort(Level level, String leaf) {
        return new PRREffortLogger(level, leaf);
    }

    public class VariableR1Logger {
        private final Level m_level;
        private final DoubleLogger m_mean;
        private final DoubleLogger m_sigma;

        VariableR1Logger(Level level, String leaf) {
            m_level = level;
            m_mean = doubleLogger(level, join(leaf, "mean"));
            m_sigma = doubleLogger(level, join(leaf, "sigma"));
        }

        public void log(Supplier<VariableR1> vals) {
            if (!allow(m_level))
                return;
            VariableR1 val = vals.get();
            m_mean.log(val::mean);
            m_sigma.log(val::sigma);
        }

    }

    public VariableR1Logger variableR1Logger(Level level, String leaf) {
        return new VariableR1Logger(level, leaf);
    }

    public class IsotropicNoiseSE2Logger {
        private final Level m_level;
        private final DoubleLogger m_cartesian;
        private final DoubleLogger m_rotation;

        IsotropicNoiseSE2Logger(Level level, String leaf) {
            m_level = level;
            m_cartesian = doubleLogger(level, join(leaf, "cartesian"));
            m_rotation = doubleLogger(level, join(leaf, "rotation"));
        }

        public void log(Supplier<IsotropicNoiseSE2> vals) {
            if (!allow(m_level))
                return;
            IsotropicNoiseSE2 val = vals.get();
            m_cartesian.log(val::cartesian);
            m_rotation.log(val::rotation);
        }

    }

    public IsotropicNoiseSE2Logger isotropicNoiseSE2Logger(Level level, String leaf) {
        return new IsotropicNoiseSE2Logger(level, leaf);
    }

    public class LocalizerEstimateLogger {
        private final Level m_level;
        private final StateSE2Logger m_state;
        private final IsotropicNoiseSE2Logger m_noise;
        private final VariableR1Logger m_gyroBias;

        LocalizerEstimateLogger(Level level, String leaf) {
            m_level = level;
            m_state = StateSE2Logger(level, join(leaf, "state"));
            m_noise = isotropicNoiseSE2Logger(level, join(leaf, "noise"));
            m_gyroBias = variableR1Logger(level, join(leaf, "gyro bias (rad_s)"));
        }

        public void log(Supplier<LocalizerEstimate> vals) {
            if (!allow(m_level))
                return;
            LocalizerEstimate e = vals.get();
            m_state.log(e::state);
            m_noise.log(e::noise);
            m_gyroBias.log(e::gyroBias);
        }
    }

    public LocalizerEstimateLogger localizerEstimateLogger(Level level, String leaf) {
        return new LocalizerEstimateLogger(level, leaf);
    }

    public class StructLogger<T> {
        private final Level m_level;
        private final PrimitiveLogger.PrimitiveStructLogger<T> m_p;

        public StructLogger(Level level, String leaf, Struct<T> struct) {
            m_level = level;
            m_p = m_pLogger.structLogger(root(leaf), struct);
        }

        public void log(Supplier<T> vals) {
            if (!allow(m_level))
                return;
            T val = vals.get();
            m_p.log(val);
        }
    }

    public <T> StructLogger<T> structLogger(Level level, String leaf, Struct<T> struct) {
        return new StructLogger<>(level, leaf, struct);
    }

    public class StructArrayLogger<T> {
        private final Level m_level;
        private final PrimitiveLogger.PrimitiveStructArrayLogger<T> m_p;

        public StructArrayLogger(Level level, String leaf, Struct<T> struct) {
            m_level = level;
            m_p = m_pLogger.structArrayLogger(root(leaf), struct);
        }

        public void log(Supplier<T[]> vals) {
            if (!allow(m_level))
                return;
            T[] val = vals.get();
            m_p.log(val);
        }
    }

    public <T> StructArrayLogger<T> structArrayLogger(Level level, String leaf, Struct<T> struct) {
        return new StructArrayLogger<>(level, leaf, struct);
    }

}
