package org.team100.lib.localization.simulation;

import java.io.IOException;
import java.util.function.DoubleSupplier;

import org.opencv.calib3d.Calib3d;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.MatOfPoint3f;
import org.opencv.core.Point;
import org.team100.lib.camera.Camera;
import org.team100.lib.camera.Distortion;
import org.team100.lib.camera.Intrinsic;
import org.team100.lib.geometry.OpenCVUtil;
import org.team100.lib.localization.map.FieldTag100;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;
import org.wpilib.vision.camera.OpenCvLoader;

/**
 * Project AprilTag corners into (u,v) camera coordinates, for testing.
 */
public class CornersFromPose {
    static {
        try {
            OpenCvLoader.forceLoad();
        } catch (IOException e) {
            throw new RuntimeException(e);
        }
    }

    // private final Random m_rand = new Random();
    private final DoubleSupplier m_noise;

    public CornersFromPose(DoubleSupplier noise) {
        m_noise = noise;
    }

    /** tag center in pixels */
    public double[] center(Camera camera, Pose3d cameraPose, FieldTag100 tag) {
        Translation3d centerLandmark = tag.getPose().getTranslation();
        MatOfPoint3f objectPts = new MatOfPoint3f(
                OpenCVUtil.point(centerLandmark));
        // these are camera to world, i.e. inverse of camera pose.
        Transform3d cameraToWorld = new Transform3d(cameraPose, new Pose3d());
        Vector<N3> ctwR = cameraToWorld.getRotation().toVector();
        Translation3d ctwT = cameraToWorld.getTranslation();
        Mat rvec = Mat.zeros(3, 1, CvType.CV_64F);
        rvec.put(0, 0, ctwR.get(0));
        rvec.put(1, 0, ctwR.get(1));
        rvec.put(2, 0, ctwR.get(2));
        Mat tvec = Mat.zeros(3, 1, CvType.CV_64F);
        tvec.put(0, 0, ctwT.getX());
        tvec.put(1, 0, ctwT.getY());
        tvec.put(2, 0, ctwT.getZ());
        Intrinsic intrinsic = Intrinsic.get(camera);
        Mat kMat = intrinsic.mat();
        MatOfDouble dMat = Distortion.get(camera).matOfDouble();
        MatOfPoint2f out = new MatOfPoint2f();
        Calib3d.projectPoints(objectPts, rvec, tvec, kMat, dMat, out);
        Point[] pts = out.toArray();

        if (pts[0].x < 0)
            return null;
        if (pts[0].y < 0)
            return null;
        if (pts[0].x > intrinsic.cx() * 2)
            return null;
        if (pts[0].y > intrinsic.cy() * 2)
            return null;

        // add a little bit of noise.
        return new double[] { pts[0].x + v(), pts[0].y + v() };
    }

    /**
     * Project the corners of the tag into the camera.
     * 
     * @param camera to obtain intrinsic and distortion
     * @return four (u,v) camera pixel pairs, starting in lower left, then
     *         counter-clockwise. Returns null if any corner is out of frame.
     */
    public double[] corners(Camera camera, Pose3d cameraPose, FieldTag100 tag) {
        Translation3d[] landmarks = tag.corners();
        MatOfPoint3f objectPts = new MatOfPoint3f(
                OpenCVUtil.point(landmarks[0]),
                OpenCVUtil.point(landmarks[1]),
                OpenCVUtil.point(landmarks[2]),
                OpenCVUtil.point(landmarks[3]));
        // these are camera to world, i.e. inverse of camera pose.
        Transform3d cameraToWorld = new Transform3d(cameraPose, new Pose3d());
        Vector<N3> ctwR = cameraToWorld.getRotation().toVector();
        Translation3d ctwT = cameraToWorld.getTranslation();
        Mat rvec = Mat.zeros(3, 1, CvType.CV_64F);
        rvec.put(0, 0, ctwR.get(0));
        rvec.put(1, 0, ctwR.get(1));
        rvec.put(2, 0, ctwR.get(2));
        Mat tvec = Mat.zeros(3, 1, CvType.CV_64F);
        tvec.put(0, 0, ctwT.getX());
        tvec.put(1, 0, ctwT.getY());
        tvec.put(2, 0, ctwT.getZ());
        Intrinsic intrinsic = Intrinsic.get(camera);
        Mat kMat = intrinsic.mat();
        MatOfDouble dMat = Distortion.get(camera).matOfDouble();
        MatOfPoint2f out = new MatOfPoint2f();
        Calib3d.projectPoints(objectPts, rvec, tvec, kMat, dMat, out);
        Point[] pts = out.toArray();
        // return null if any corner is out of view.
        for (int i = 0; i < 4; ++i) {
            if (pts[i].x < 0)
                return null;
            if (pts[i].y < 0)
                return null;
            if (pts[i].x > intrinsic.cx() * 2)
                return null;
            if (pts[i].y > intrinsic.cy() * 2)
                return null;
        }
        // add a little bit of noise.
        return new double[] {
                pts[0].x + v(), pts[0].y + v(),
                pts[1].x + v(), pts[1].y + v(),
                pts[2].x + v(), pts[2].y + v(),
                pts[3].x + v(), pts[3].y + v()
        };
    }

    /**
     * Pixel noise, representing the way the Apriltag detector fits corner points to
     * the image, which has some discretization noise at least.
     */
    private double v() {
        // std dev is one pixel.
        return m_noise.getAsDouble();
    }

}
