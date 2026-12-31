package org.uowrum.app;

import java.nio.ByteBuffer;

/** The reconstruction core, apps/android/core.cpp. */
final class Core {
    static final int FAILED=-1,IDLE=0,STAGES=6,READY=7;
    static final int CLOUD=0,MESH=1,TEXTURED=2;

    static { System.loadLibrary("uowrum_app"); }

    /** Continues an interrupted run of the same photographs unless a fresh one is requested. */
    static native void start(String photos,String work,String temp,boolean fresh,boolean table);
    static native int stage();
    /** Whether the running or the last calculation belongs to this results folder. */
    static native boolean current(String work);
    static native int percent();
    static native String error();
    /** Seconds of every finished stage; the last one may still be running. */
    static native int[] seconds(String work);

    /** Newest finished result, zero without one. The buffers live until free. */
    static native long load(String work);
    static native ByteBuffer vertices(long model);
    static native ByteBuffer indices(long model);
    static native ByteBuffer image(long model);
    static native float[] frame(long model); // centre, radius
    static native int kind(long model);
    static native void free(long model);

    static boolean busy() { return stage()>IDLE && stage()<READY; }
}
