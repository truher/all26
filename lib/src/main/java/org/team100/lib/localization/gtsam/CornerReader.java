package org.team100.lib.localization.gtsam;

import java.util.ArrayList;
import java.util.List;

import org.team100.lib.localization.map.FieldTagMap;
import org.team100.lib.localization.network.BlipWithCorners;
import org.team100.lib.network.CameraReader;
import org.wpilib.util.struct.StructBuffer;

/**
 * Reads camera observations, produces corners for GTSAM
 */
public class CornerReader implements CornerSource {
    private static final boolean DEBUG = false;
    private final CameraReader<BlipWithCorners> m_reader;
    private final TagToCorners m_translator;
    private final CornerFilter m_filter;

    public CornerReader(FieldTagMap layout) {
        m_reader = new CameraReader<>(
                "vision", "blips_with_corners",
                StructBuffer.create(BlipWithCorners.struct));
        m_translator = new TagToCorners(layout);
        m_filter = new CornerFilter();
    }

    @Override
    public List<Correspondence> read() {
        return m_filter.filter(readAll());
    }

    @Override
    public void truncate() {
        m_reader.truncate();
    }

    /** List of seen tags. */
    public List<Correspondence> readAll() {
        List<CameraReader.Record<BlipWithCorners>> records = m_reader.getRecords();
        if (DEBUG)
            System.out.printf("#### CornerReader.readAll() records %d\n", records.size());
        List<Correspondence> measurements = new ArrayList<>();
        for (CameraReader.Record<BlipWithCorners> record : records) {
            measurements.addAll(m_translator.convert(record.camera(), record.values()));
        }
        if (DEBUG)
            System.out.printf("#### CornerReader.readAll() measurements %d\n", measurements.size());
        return measurements;
    }

}
