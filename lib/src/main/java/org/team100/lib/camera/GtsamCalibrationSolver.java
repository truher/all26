package org.team100.lib.camera;

import java.util.List;

import org.team100.lib.localization.network.BlipWithCorners;
import org.team100.lib.network.CameraReader;
import org.team100.lib.util.CDF;
import org.team100.lib.util.Stats;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

import gtsam.Cal3DS2;
import gtsam.GenericProjectionFactor2;
import gtsam.Key;
import gtsam.LevenbergMarquardtOptimizer;
import gtsam.LevenbergMarquardtParams;
import gtsam.Marginals;
import gtsam.Matrix3;
import gtsam.NonlinearFactorGraph;
import gtsam.PinholeCamera;
import gtsam.Point2;
import gtsam.Point3;
import gtsam.Pose3;
import gtsam.PriorFactor;
import gtsam.Rot3;
import gtsam.Values;
import gtsam.Vector;
import gtsam.Vector4;
import gtsam.shared_ptr;
import gtsam.noiseModel.Diagonal;
import gtsam.noiseModel.Isotropic;

/**
 * Using GTSAM GenericProjectionFactor2 with (many) fixed tags, solve for camera
 * position and calibration. The position is irrelevant, it just allows the tags
 * to be placed arbitrarily. The goal is to obtain the calibration.
 * 
 * The tag target is described in CalibrationTarget.
 */
public class GtsamCalibrationSolver {
    /**
     * @param result calibration and its standard deviation
     * @param n      number of points used
     * @param rmse   root mean square error of reprojection
     * @param mae    mean absolute error of reprojection
     * @param p95    95th percentile of reprojection error
     */
    public record Result(
            NoisyCalibration result, int n, double rmse, double mae, double p95) {
    }

    private static final boolean DEBUG = false;
    private static final Pose3d ORIGIN = new Pose3d(0, 0, 0, new Rotation3d(0, 0, Math.PI));

    private final Key m_calKey;
    @SuppressWarnings("unused")
    private final Cal3DS2 m_calPrior;
    @SuppressWarnings("unused")
    private final shared_ptr<Diagonal> m_calPriorNoise;
    private final shared_ptr<Isotropic> m_pixelNoise;
    private final Pose3 m_posePrior;
    private final shared_ptr<Diagonal> m_posePriorNoise;
    private final LevenbergMarquardtParams m_params;

    private Cal3DS2 cal(Calibration c) {
        return new Cal3DS2(c.fx(), c.fy(), c.s(), c.u0(), c.v0(),
                c.k1(), c.k2(), c.p1(), c.p2());
    }

    private shared_ptr<Diagonal> calN(double[] n) {
        return Diagonal.Sigmas(new Vector(n));
    }

    public GtsamCalibrationSolver() {
        m_calKey = Key.K(0);
        // The prior should be a pretty good guess
        m_calPrior = new Cal3DS2(1000, 1000, 0, 500, 500, 0, 0, 0, 0);
        m_calPriorNoise = Diagonal.Sigmas(new Vector( //
                new double[] { 200, 200, 0.1, 100, 100, 0.2, 0.2, 0.2, 0.2 }));

        // try more pixel noise
        m_pixelNoise = Isotropic.Sigma(2, 2.0);

        // This pose prior needs to be a pretty good guess: in "front" of the tags
        // means negative x, and this rotation puts the z (bore) pointing at them.
        m_posePrior = new Pose3(
                new Rot3(
                        0, 0, 1, //
                        -1, 0, 0, //
                        0, -1, 0), //
                new Point3(-1, 0, 0));
        m_posePriorNoise = Diagonal.Sigmas(new Vector(//
                new double[] { 1.5, 1.5, 1.5, 2.0, 2.0, 2.0 }));
        m_params = new LevenbergMarquardtParams();
        m_params.setCeresDefaults();
        // this particular problem wants about 80 iterations, so the default, 50, is not
        // enough.
        m_params.setMaxIterations(200);
        // turn all the tolerances off to see what happens
        m_params.setRelativeErrorTol(0);
        m_params.setErrorTol(0);
        // watch the error
        // params.setVerbosity(Verbosity.ERROR);
    }

    public Result solve(
            NoisyCalibration prior,
            List<CameraReader.Record<BlipWithCorners>> records) {
        if (DEBUG)
            System.out.println("*** solve");
        NonlinearFactorGraph graph = new NonlinearFactorGraph();
        Cal3DS2 calPrior = cal(prior.cal());
        shared_ptr<Diagonal> calN = calN(prior.sigma());
        graph.add(PriorFactor.PriorFactorCal3DS2(m_calKey, calPrior, calN));

        Values values = new Values();
        values.insert(m_calKey, calPrior);

        // number of factors (points) used.
        int n = 0;

        for (int recordIndex = 0; recordIndex < records.size(); ++recordIndex) {
            CameraReader.Record<BlipWithCorners> frame = records.get(recordIndex);
            Key poseKey = Key.X(recordIndex);
            graph.add(PriorFactor.PriorFactorPose3(poseKey, m_posePrior, m_posePriorNoise));
            values.insert(poseKey, m_posePrior);
            for (BlipWithCorners blip : frame.values()) {
                int tagId = blip.getId();
                float[] corners = blip.getCorners();
                Translation3d[] landmarks = CalibrationTarget.landmarks(ORIGIN, tagId);
                for (int cornerIndex = 0; cornerIndex < 4; ++cornerIndex) {
                    Translation3d li = landmarks[cornerIndex];
                    Point3 landmark = new Point3(li.getX(), li.getY(), li.getZ());
                    Point2 measured = new Point2(corners[2 * cornerIndex], corners[2 * cornerIndex + 1]);
                    graph.add(GenericProjectionFactor2.GenericProjectionFactor2Cal3DS2(
                            poseKey, m_calKey, landmark, measured, m_pixelNoise, false));
                    n++;
                }
            }
        }

        LevenbergMarquardtOptimizer optimizer = new LevenbergMarquardtOptimizer(
                graph, values, m_params);

        if (DEBUG) {
            System.out.printf("N: %d\n", n);
            System.out.println("*** optimize...");
        }
        Values result = optimizer.optimize();
        if (DEBUG) {
            System.out.println("*** ... done!");
            result.print("result");
        }

        Cal3DS2 resultCal = result.atCal3DS2(m_calKey);
        Marginals marginals = Marginals.QR(graph, result);
        Vector sigmaV = marginals.marginalCovariance(m_calKey).diagonal_cwiseSqrt();

        // measure reprojection error
        CDF cdf = new CDF();
        Stats stats = new Stats();
        Stats rmsStats = new Stats();
        for (int recordIndex = 0; recordIndex < records.size(); ++recordIndex) {
            CameraReader.Record<BlipWithCorners> frame = records.get(recordIndex);
            Key poseKey = Key.X(recordIndex);

            Pose3 resultPose = result.atPose3(poseKey);
            PinholeCamera<Cal3DS2> camera = PinholeCamera.PinholeCameraCal3DS2(resultPose, resultCal);

            for (BlipWithCorners blip : frame.values()) {
                int tagId = blip.getId();
                Translation3d[] landmarks = CalibrationTarget.landmarks(ORIGIN, tagId);
                float[] corners = blip.getCorners();
                for (int cornerIndex = 0; cornerIndex < 4; ++cornerIndex) {
                    Translation3d li = landmarks[cornerIndex];
                    Point3 landmark = new Point3(li.getX(), li.getY(), li.getZ());
                    try {
                        Point2 estimate = camera.project(landmark);
                        Point2 measured = new Point2(corners[2 * cornerIndex], corners[2 * cornerIndex + 1]);
                        double error = measured.minus(estimate).norm();
                        cdf.add(error);
                        stats.update(error);
                        rmsStats.update(error * error);
                    } catch (RuntimeException e) {
                        if (DEBUG)
                            System.out.println("caught exception " + e);
                    }
                }
            }
        }

        // summary stats
        double rmse = n > 0 ? Math.sqrt(rmsStats.mean()) : 0;
        double mae = n > 0 ? stats.mean() : 0;
        double p95 = n > 0 ? cdf.inv().applyAsDouble(0.95) : 0;

        return new Result(getNoisyCalibration(resultCal, sigmaV), n, rmse, mae, p95);
    }

    private NoisyCalibration getNoisyCalibration(Cal3DS2 mean, Vector sigmaV) {
        Matrix3 K = mean.K();
        Vector4 k = mean.k();
        // NOTE, this forces skew to be zero
        // TODO: fix calibration to expose skew.
        Calibration cal = new Calibration(
                K.at(0, 0), K.at(1, 1), 0.0, K.at(0, 2), K.at(1, 2),
                k.at(0), k.at(1), k.at(2), k.at(3));
        double[] sigma = new double[] {
                sigmaV.at(0), sigmaV.at(1), sigmaV.at(2), sigmaV.at(3), sigmaV.at(4),
                sigmaV.at(5), sigmaV.at(6), sigmaV.at(7), sigmaV.at(8) };
        return new NoisyCalibration(cal, sigma);
    }

}
