package org.team100.lib.localization.gtsam;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.team100.lib.camera.Camera;
import org.team100.lib.camera.Distortion;
import org.team100.lib.camera.Intrinsic;
import org.team100.lib.camera.Offset;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.map.FieldTagMap;
import org.team100.lib.localization.network.BlipWithCorners;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

public class TagToCorners {
    private final FieldTagMap m_layout;

    public TagToCorners(FieldTagMap layout) {
        m_layout = layout;
    }

    public List<Corners> convert(Camera camera, BlipWithCorners[] blips) {
        Transform3d offset = Offset.get(camera).offset();
        Intrinsic intrinsic = Intrinsic.get(camera);
        Distortion distortion = Distortion.get(camera);

        List<Corners> corners = new ArrayList<>();
        for (BlipWithCorners blip : blips) {
            double blipTimeSec = (double) blip.getTimestamp() / 1e6;
            int id = blip.getId();
            Translation2d[] pixels = blip.pixels();

            Optional<FieldTag100> tagOpt = m_layout.getTag(id);
            if (tagOpt.isEmpty()) {
                // This shouldn't happen, but it does.
                System.out.printf("WARNING: VisionDataProvider24: no tag for id %d\n", blip.getId());
                continue;
            }
            Translation3d[] landmarks = tagOpt.get().corners();

            for (int i = 0; i < 4; ++i) {
                corners.add(new Corners(
                        blipTimeSec,
                        landmarks[i],
                        pixels[i],
                        offset,
                        intrinsic,
                        distortion));
            }
        }
        return corners;
    }

}
