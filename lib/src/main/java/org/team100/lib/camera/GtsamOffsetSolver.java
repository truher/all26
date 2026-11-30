package org.team100.lib.camera;

import java.util.Arrays;
import java.util.List;

import org.team100.lib.localization.gtsam.Geometry;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.network.BlipWithCorners;
import org.team100.lib.uncertainty.NoisyTransform3d;
import org.team100.lib.util.StrUtil;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

import gtsam.Cal3DS2;
import gtsam.GenericProjectionFactor3;
import gtsam.Key;
import gtsam.LevenbergMarquardtOptimizer;
import gtsam.LevenbergMarquardtParams;
import gtsam.LevenbergMarquardtParams.VerbosityLM;
import gtsam.Marginals;
import gtsam.Matrix3;
import gtsam.NonlinearFactorGraph;
import gtsam.NonlinearOptimizerParams.Verbosity;
import gtsam.Point2;
import gtsam.Point3;
import gtsam.Pose3;
import gtsam.PriorFactor;
import gtsam.Rot3;
import gtsam.Values;
import gtsam.Vector;
import gtsam.shared_ptr;
import gtsam.noiseModel.Isotropic;

/**
 * ALERT! ALERT! This uses the actual camera orientation, with z down the
 * barrel, instead of the x-down-the-barrel thing we've done the past few years.
 */
public class GtsamOffsetSolver {
    private static final boolean DEBUG = false;
    private final shared_ptr<Isotropic> m_pixelNoise;
    private final shared_ptr<Isotropic> m_posePriorNoise;
    private final Translation3d[] m_landmarks;

    /**
     * @param size tag size in meters.
     */
    public GtsamOffsetSolver(double size) {
        m_pixelNoise = Isotropic.Sigma(2, 0.5);
        m_posePriorNoise = Isotropic.Sigma(6, 100.0);
        // FRC-sized tag at the origin with +x normal pointing along world -x.
        FieldTag100 tag = new FieldTag100(1, size,
                new Pose3d(new Translation3d(), new Rotation3d(0, 0, Math.PI)));
        m_landmarks = tag.corners();
    }

    /**
     * Return the transform from camera to tag.
     * 
     * ALERT! ALERT! This uses the actual camera orientation, with z down the
     * barrel, instead of the x-down-the-barrel thing we've done the past few years.
     * 
     * @param blips list of sightings of the same tag by the same camera.
     */
    public NoisyTransform3d solve(Camera camera, List<BlipWithCorners> blips) {
        Key pose = Key.X(0);
        Pose3 pose_prior = new Pose3();

        Values values = new Values();
        values.insert(pose, pose_prior);

        NonlinearFactorGraph graph = new NonlinearFactorGraph();
        graph.add(PriorFactor.PriorFactorPose3(pose, pose_prior, m_posePriorNoise));

        Intrinsic intrinsic = Intrinsic.get(camera);
        Distortion distortion = Distortion.get(camera);

        shared_ptr<Cal3DS2> K = Cal3DS2.shared(
                intrinsic.fx(),
                intrinsic.fy(),
                0,
                intrinsic.cx(),
                intrinsic.cy(),
                distortion.k1(),
                distortion.k2(),
                distortion.p1(),
                distortion.p2(),
                1e-5);

        for (BlipWithCorners blip : blips) {
            addFrame(pose, K, graph, blip.getCorners());
        }

        LevenbergMarquardtParams params = new LevenbergMarquardtParams();
        params.setCeresDefaults();
        if (DEBUG) {
            params.setVerbosity(Verbosity.TERMINATION);
            params.setVerbosityLM(VerbosityLM.SUMMARY);
        }
        LevenbergMarquardtOptimizer optimizer = new LevenbergMarquardtOptimizer(
                graph, values, params);
        Values result = optimizer.optimize();

        Pose3 resultPose = result.atPose3(pose);
        if (DEBUG) {
            Point3 t = resultPose.translation();
            System.out.printf("GTSAM T(%6.3f %6.3f %6.3f)\n",
                    t.x(), t.y(), t.z());
            Rot3 rot = resultPose.rotation();
            System.out.printf("GTSAM R(%6.3f %6.3f %6.3f)\n",
                    rot.roll(), rot.pitch(), rot.yaw());
            Matrix3 m = rot.matrix();
            System.out.println("GTSAM M:");
            System.out.printf("%6.3f %6.3f %6.3f\n",
                    m.at(0, 0), m.at(0, 1), m.at(0, 2));
            System.out.printf("%6.3f %6.3f %6.3f\n",
                    m.at(1, 0), m.at(1, 1), m.at(1, 2));
            System.out.printf("%6.3f %6.3f %6.3f\n",
                    m.at(2, 0), m.at(2, 1), m.at(2, 2));
        }
        // Pose of the camera relative to the tag at the origin.
        Pose3d resultPose3d = Geometry.toPose3d(resultPose);
        if (DEBUG) {
            System.out.printf("resultPose3d %s\n", StrUtil.poseStr(resultPose3d));
        }
        // Transform from camera to the tag at the origin.
        Transform3d transform = new Transform3d(resultPose3d, new Pose3d());
        if (DEBUG) {
            System.out.printf("transform %s\n", StrUtil.toStr(transform));
        }

        // Standard deviation of the camera pose.
        Marginals marginals = Marginals.QR(graph, result);
        Vector sigmaV = marginals.marginalCovariance(pose).diagonal_cwiseSqrt();
        double[] sigma = new double[sigmaV.rows()];
        for (int i = 0; i < sigmaV.rows(); ++i) {
            sigma[i] = sigmaV.at(i);
        }

        // TODO: compute and log reprojection error (see OffsetTest.java)
        return new NoisyTransform3d(transform, sigma);
    }

    void addFrame(
            Key key,
            shared_ptr<Cal3DS2> K,
            NonlinearFactorGraph graph,
            float[] corners) {
        if (DEBUG)
            System.out.printf("addFrame %s\n", Arrays.toString(corners));
        Translation3d l0 = m_landmarks[0];
        graph.add(GenericProjectionFactor3.GenericProjectionFactor3Cal3DS2(
                key, new Point3(l0.getX(), l0.getY(), l0.getZ()),
                new Point2(corners[0], corners[1]),
                K, m_pixelNoise, false));
        Translation3d l1 = m_landmarks[1];
        graph.add(GenericProjectionFactor3.GenericProjectionFactor3Cal3DS2(
                key, new Point3(l1.getX(), l1.getY(), l1.getZ()),
                new Point2(corners[2], corners[3]),
                K, m_pixelNoise, false));
        Translation3d l2 = m_landmarks[2];
        graph.add(GenericProjectionFactor3.GenericProjectionFactor3Cal3DS2(
                key, new Point3(l2.getX(), l2.getY(), l2.getZ()),
                new Point2(corners[4], corners[5]),
                K, m_pixelNoise, false));
        Translation3d l3 = m_landmarks[3];
        graph.add(GenericProjectionFactor3.GenericProjectionFactor3Cal3DS2(
                key, new Point3(l3.getX(), l3.getY(), l3.getZ()),
                new Point2(corners[6], corners[7]),
                K, m_pixelNoise, false));
    }

}
