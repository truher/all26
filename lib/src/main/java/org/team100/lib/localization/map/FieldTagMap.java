package org.team100.lib.localization.map;

import java.io.IOException;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.Map;
import java.util.Optional;

import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.system.Filesystem;

/**
 * In WPILib, the AprilTag normal is "out of the page" along the x axis, so that
 * a robot facing a tag will have the opposite heading, i.e. the "front" of the
 * robot is facing the "front" of the tag.
 * 
 * The Apriltag3 library returns poses with normal "into the page" along z, so
 * that a camera squarely facing a tag will be "parallel" to that tag, but we
 * don't use that orientation.
 * 
 * This class used to flip the tag orientation so that x would be "into the
 * page", because I thought that was easier in 2024, but we don't do that
 * anymore.
 * 
 * This class used to "flip" the map depending on the alliance, but we don't do
 * that anymore.
 */
public class FieldTagMap {
    private static final String DEFAULT_FILENAME = "2026-rebuilt-andymark.json";

    /** Key: tag id */
    private final Map<Integer, FieldTag100> m_tags;
    private final double m_length;
    private final double m_width;

    /** For testing */
    public FieldTagMap(Map<Integer, FieldTag100> tags, double length, double width) {
        m_tags = tags;
        m_length = length;
        m_width = width;
    }

    private FieldTagMap(Field field) {
        this(makeTags(field), field.length, field.width);
    }

    /** For testing, file should be in the deploy directory. */
    public FieldTagMap(String filename) {
        this(getField(filename));
    }

    /** Load the default file from the deploy directory. */
    public FieldTagMap() {
        this(DEFAULT_FILENAME);
    }

    /** Tag for the given id, if present. */
    public Optional<FieldTag100> getTag(int id) {
        FieldTag100 t = m_tags.get(id);
        return Optional.ofNullable(t);
    }

    /** Pose of the given tag id, if present. */
    public Optional<Pose3d> getTagPose(int id) {
        return getTag(id).map(FieldTag100::getPose);
    }

    /** All the tags in the map. */
    public Iterable<FieldTag100> all() {
        return m_tags.values();
    }

    /** Length (along x) of the field. */
    public double length() {
        return m_length;
    }

    /** Width (along y) of the field. */
    public double width() {
        return m_width;
    }

    /** Return a valid Field, or throw. */
    private static Field getField(String filename) {
        try {
            Path path = Filesystem.getDeployDirectory().toPath().resolve(filename);
            Field field = Field.loadFromFile(path);
            if (field.getTags() == null)
                throw new IllegalArgumentException("null tags for path " + path);
            return field;
        } catch (IOException e) {
            throw new IllegalArgumentException("failed to load filename " + filename);
        }
    }

    private static Map<Integer, FieldTag100> makeTags(Field field) {
        Map<Integer, FieldTag100> tags = new HashMap<>();
        for (FieldTag t : field.getTags()) {
            tags.put(t.getID(),
                    new FieldTag100(t.getID(), t.getPose()));
        }
        return tags;
    }
}
