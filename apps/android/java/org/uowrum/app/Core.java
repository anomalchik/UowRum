package org.uowrum.app;

import java.nio.ByteBuffer;

/** The reconstruction core, apps/android/core.cpp. */
final class Core {
    static final int FAILED=-1,IDLE=0,STAGES=6,READY=7,MASKS=8;
    static final int CLOUD=0,MESH=1,TEXTURED=2;

    static { System.loadLibrary("uowrum_app"); }

    /** mode: object, turntable or environment. Continues an interrupted run of the same photographs unless a fresh one is requested. excluded: names of files to leave out. */
    static native void start(String photos,String work,String temp,boolean fresh,String mode,String[] excluded);
    static native int stage();
    /** Contents of a .uow file; here it is JSON in UTF-8. */
    static native byte[] read(String path);
    static native void write(String path,byte[] json);
    /** Converts the description left by a version before 0.7.2. */
    static native void modernize(String folder,String work);
    /** Writes the project with its results as NAME.uwz, unpack reads one into empty folders. They return when all is done. */
    static native void pack(String photos,String work,String mode,String[] excluded,String target,String temp,String language);
    /** Returns the name, the mode and the names of the photographs left out. */
    static native String[] unpack(String source,String photos,String work,String temp,String language);
    /** Percent of packing or unpacking. */
    static native int packed();
    /** What can be chosen for the stages, a list for the screen of parameters; quality: the present choice. Both are JSON. */
    static native String parameters(String mode);
    static native String quality(String work);
    /** Ready sets of values, a JSON list. */
    static native String presets();
    /** Masks for the chosen photographs: by the network, otherwise by the background of a turntable. They appear in target. */
    static native void mask(String photos,String work,String temp,String mode,String[] excluded,boolean neural,String target);
    /** The network that finds objects: address, size and whether it is installed, JSON. models: where networks are kept. */
    static native String network();
    static native void models(String folder);
    static native void install(String source,String language);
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

    /** Follows an object in the camera picture; one thread at a time. */
    static native long tracker();
    static native void forget(long tracker);
    /**
     * luma, w, h, stride: brightness as the sensor gives it; turn: degrees to make it upright; focal: in w;
     * rotation: of the phone; aim: the object is at x, y now, shares of the upright picture. Returns whether an object is chosen
     * and visible, positions of the camera and of the object, then the matrix from the world to the screen.
     */
    static native float[] track(long tracker,ByteBuffer luma,int w,int h,int stride,int turn,float focal,float[] rotation,boolean aim,float x,float y);

    /** Border of the object circled or touched by path; pairs of x, y as shares of the picture. Empty without one. */
    static native float[] outline(int[] argb,int w,int h,float[] path);

    /** Measures the turn of an object on a table, the arguments are the same. The phone must not move. */
    static native long spinner();
    static native void halt(long spinner);
    /** Returns whether the turn has begun, is visible, is complete; the angle; the shift in widths of the picture. */
    static native float[] spin(long spinner,ByteBuffer luma,int w,int h,int stride,int turn,float focal,float[] rotation);

    static boolean busy() { int s=stage();return s>IDLE && s<READY || s==MASKS; }
}
