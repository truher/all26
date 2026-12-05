package org.team100.lib.camera;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;

import org.junit.jupiter.api.Test;
import org.team100.lib.localization.network.BlipWithCorners;
import org.team100.lib.network.CameraReader;

public class GtsamCalibrationSolverTest {
    private static final boolean DEBUG = false;

    @Test
    void test0() {
        // the solver doesn't actually succeed with this little data; this is just to
        // see that it doesn't crash.
        GtsamCalibrationSolver solver = new GtsamCalibrationSolver();
        NoisyCalibration prior = new NoisyCalibration(
                new Calibration(1000, 1000, 0, 500, 500, 0, 0, 0, 0),
                new double[] { 100, 100, 0.1, 10, 10, 0.1, 0.1, 0.1, 0.1 });
        Camera camera = Camera.SIM0;

        // one camera frame
        BlipWithCorners blip1 = new BlipWithCorners(0, 0, 550, 550, 300, 800, 700, 700, 700, 400, 300, 300, null);
        BlipWithCorners[] blips = new BlipWithCorners[] {
                blip1, blip1, blip1, blip1, blip1, blip1, blip1, blip1, blip1, blip1 };
        CameraReader.Record<BlipWithCorners> record1 = new CameraReader.Record<>(camera, blips);

        // another camera frame
        BlipWithCorners blip2 = new BlipWithCorners(0, 0, 550, 550, 300, 800, 800, 800, 700, 400, 400, 400, null);
        BlipWithCorners[] blips2 = new BlipWithCorners[] {
                blip2, blip2, blip2, blip2, blip2, blip2, blip2, blip2, blip2, blip2 };
        CameraReader.Record<BlipWithCorners> record2 = new CameraReader.Record<>(camera, blips2);

        List<CameraReader.Record<BlipWithCorners>> records = List.of(record1, record2);
        GtsamCalibrationSolver.Result result = solver.solve(prior, records);
        NoisyCalibration cal = result.result();
        assertEquals(80, result.n());
        double rmse = result.rmse();
        double mae = result.mae();
        double p95 = result.p95();
        if (DEBUG) {
            System.out.println(cal);
            System.out.println(rmse);
            System.out.println(mae);
            System.out.println(p95);
        }
    }

}
