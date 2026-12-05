package org.team100.lib.targeting.network;

import java.nio.ByteBuffer;

import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.util.struct.Struct;

public class TargetStruct implements Struct<Target> {

    @Override
    public Class<Target> getTypeClass() {
        return Target.class;
    }

    @Override
    public String getTypeName() {
        return "Target";
    }

    @Override
    public int getSize() {
        return INT64_SIZE + Rotation3d.struct.getSize() + FLOAT_SIZE;
    }

    @Override
    public String getSchema() {
        return "int64 timestamp; Rotation3d sight; float range";
    }

    @Override
    public Struct<?>[] getNested() {
        return new Struct<?>[] { Rotation3d.struct };
    }

    @Override
    public Target unpack(ByteBuffer bb) {
        long timestamp = bb.getLong();
        Rotation3d sight = Rotation3d.struct.unpack(bb);
        float range = bb.getFloat();
        return new Target(timestamp, sight, range);
    }

    @Override
    public void pack(ByteBuffer bb, Target value) {
        bb.putLong(value.getTimestamp());
        Rotation3d.struct.pack(bb, value.sight());
        bb.putFloat(value.range());
    }

}
