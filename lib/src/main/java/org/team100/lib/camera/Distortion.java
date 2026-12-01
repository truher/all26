package org.team100.lib.camera;

import java.io.IOException;
import java.util.EnumMap;
import java.util.Map;

import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.wpilib.vision.camera.OpenCvLoader;

/**
 * Camera distortion parameters.
 */
public class Distortion {
    static {
        try {
            OpenCvLoader.forceLoad();
        } catch (IOException e) {
            throw new RuntimeException(e);
        }
    }
    public static final Distortion DEFAULT = new Distortion(
            new double[] { 0.0, 0.0, 0.0, 0.0 });
    private static final Distortion COLOR_DETECTd = new Distortion(
            new double[] { -0.006934480214, -0.009133184923, 0.0006250697999, 0.001300785576 });
    private static final Distortion CAMERA_2Ad = new Distortion(
            new double[] {-0.0322, 0.0173, 0.0010, 0.0028});
    private static final Map<Camera, Distortion> distortions;

    static {
        distortions = new EnumMap<>(Camera.class);
        distortions.put(Camera.SIM0, DEFAULT);
        distortions.put(Camera.SIM1, DEFAULT);
        distortions.put(Camera.SIM2, DEFAULT);
        distortions.put(Camera.SIM3, DEFAULT);
        distortions.put(Camera.COLOR_DETECT_1, COLOR_DETECTd);
        distortions.put(Camera.CAMERA_2A, CAMERA_2Ad);
    }

    public static Distortion get(Camera camera) {
        Distortion d = distortions.get(camera);
        if (d == null) {
            System.out.printf("Unknown distortion for camera %s\n", camera);
            return DEFAULT;
        }
        return d;
    }

    private final double[] dist;
    private final Mat distMat;
    private final MatOfDouble distMatOfDouble;

    public Distortion(double[] dist) {
        this.dist = dist;
        this.distMat = new Mat(1, 4, CvType.CV_64FC1);
        distMat.put(0, 0, dist[0], dist[1], dist[2], dist[3]);
        this.distMatOfDouble = new MatOfDouble(dist);
    }

    public Mat mat() {
        return distMat;
    }

    public MatOfDouble matOfDouble() {
        return distMatOfDouble;
    }

    public double[] dist() {
        return dist;
    }

    public double k1() {
        return dist[0];
    }

    public double k2() {
        return dist[1];
    }

    public double p1() {
        return dist[2];
    }

    public double p2() {
        return dist[3];
    }

}
