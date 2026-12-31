package org.uowrum.app;

import android.content.Context;
import android.opengl.GLES11Ext;
import android.opengl.GLES30;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.view.Surface;
import com.google.ar.core.Anchor;
import com.google.ar.core.Camera;
import com.google.ar.core.Coordinates2d;
import com.google.ar.core.Frame;
import com.google.ar.core.HitResult;
import com.google.ar.core.Plane;
import com.google.ar.core.Pose;
import com.google.ar.core.Session;
import com.google.ar.core.TrackingState;
import com.google.ar.core.exceptions.CameraNotAvailableException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/** Camera picture of ARCore and the place of the object in the room. */
final class ArView extends GLSurfaceView implements GLSurfaceView.Renderer {
    /** What one frame tells about the phone; coordinates are metres, Y is up. */
    static final class State {
        boolean tracking;
        long time;
        float[] camera,target; // target is null until the object is chosen
        final float[] screen=new float[16]; // world to clip space
    }
    interface Listener {
        void ready(int texture);
        void frame(State state);
    }

    private static final String VERTEX="""
        #version 300 es
        layout(location=0) in vec2 position;
        layout(location=1) in vec2 uv;
        out vec2 where;
        void main() { where=uv;gl_Position=vec4(position,0.,1.); }
        """;
    private static final String FRAGMENT="""
        #version 300 es
        #extension GL_OES_EGL_image_external_essl3 : require
        precision mediump float;
        in vec2 where;
        out vec4 color;
        uniform samplerExternalOES image;
        void main() { color=vec4(texture(image,where).rgb,1.); }
        """;
    private final Listener listener;
    private final FloatBuffer corners=buffer(-1,-1,1,-1,-1,1,1,1),uv=buffer(0,0,0,0,0,0,0,0);
    private volatile Session session; // set only while it runs
    private volatile boolean choose;
    // Below: rendering thread only.
    private Anchor anchor;
    private int program,texture,width,height;
    private boolean resized,placed;

    ArView(Context context,Listener listener) {
        super(context);
        this.listener=listener;
        setEGLContextClientVersion(3);
        setPreserveEGLContextOnPause(true);
        setRenderer(this);
    }

    private static FloatBuffer buffer(float... values) {
        FloatBuffer b=ByteBuffer.allocateDirect(values.length*4).order(ByteOrder.nativeOrder()).asFloatBuffer();
        b.put(values).rewind();
        return b;
    }

    void run(Session running) { queueEvent(() -> resized=true);session=running; }
    /** After onPause no frame is being drawn, so the session may be paused. */
    void halt() { session=null; }
    /** The object is where the centre of the picture points now. */
    void choose() { choose=true; }

    @Override public void onSurfaceCreated(GL10 gl,EGLConfig config) {
        program=ModelView.program(VERTEX,FRAGMENT);
        int[] id=new int[1];
        GLES30.glGenTextures(1,id,0);
        texture=id[0];
        GLES30.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES,texture);
        GLES30.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES,GLES30.GL_TEXTURE_WRAP_S,GLES30.GL_CLAMP_TO_EDGE);
        GLES30.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES,GLES30.GL_TEXTURE_WRAP_T,GLES30.GL_CLAMP_TO_EDGE);
        GLES30.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES,GLES30.GL_TEXTURE_MIN_FILTER,GLES30.GL_LINEAR);
        GLES30.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES,GLES30.GL_TEXTURE_MAG_FILTER,GLES30.GL_LINEAR);
        int ready=texture;
        post(() -> listener.ready(ready));
    }

    @Override public void onSurfaceChanged(GL10 gl,int w,int h) {
        GLES30.glViewport(0,0,w,h);
        width=w;height=h;resized=true;
    }

    @Override public void onDrawFrame(GL10 gl) {
        GLES30.glClearColor(0,0,0,1);
        GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT);
        Session running=session;
        if (running==null || width==0) return;
        try {
            // The screen of the camera is always upright.
            if (resized) { running.setCameraTextureName(texture);running.setDisplayGeometry(Surface.ROTATION_0,width,height);resized=false;placed=false; }
            Frame frame=running.update();
            if (frame.getTimestamp()==0) return;
            background(frame);
            State state=new State();
            state.time=frame.getTimestamp();
            Camera camera=frame.getCamera();
            state.tracking=camera.getTrackingState()==TrackingState.TRACKING;
            if (state.tracking) {
                state.camera=camera.getPose().getTranslation();
                if (choose) aim(frame);
                float[] view=new float[16],projection=new float[16];
                camera.getViewMatrix(view,0);
                camera.getProjectionMatrix(projection,0,.02f,100);
                Matrix.multiplyMM(state.screen,0,projection,0,view,0);
            }
            if (anchor!=null) state.target=anchor.getPose().getTranslation();
            post(() -> listener.frame(state));
        } catch (CameraNotAvailableException|RuntimeException e) {
            // The next frame may work; a camera that has failed is reported by the camera callbacks.
            android.util.Log.w("UowRum","Frame",e);
        }
    }

    private void aim(Frame frame) {
        HitResult hit=null;
        for (HitResult h:frame.hitTest(width*.5f,height*.5f)) {
            // Planes are endless: beyond its measured part a floor would win over the object above it.
            if (h.getTrackable() instanceof Plane p && !p.isPoseInPolygon(h.getHitPose())) continue;
            if (h.getDistance()<.05f) continue;
            hit=h;
            break;
        }
        if (hit==null) return; // Keeps trying: the room is not measured yet.
        android.util.Log.i("UowRum","Aimed at "+hit.getTrackable().getClass().getSimpleName()+", "+hit.getDistance()+" m");
        choose=false;
        if (anchor!=null) anchor.detach();
        Pose at=hit.getHitPose();
        anchor=session==null?null:session.createAnchor(Pose.makeTranslation(at.getTranslation()));
    }

    private void background(Frame frame) {
        if (!placed || frame.hasDisplayGeometryChanged()) {
            corners.rewind();uv.rewind();
            frame.transformCoordinates2d(Coordinates2d.OPENGL_NORMALIZED_DEVICE_COORDINATES,corners,Coordinates2d.TEXTURE_NORMALIZED,uv);
            placed=true;
        }
        corners.rewind();uv.rewind();
        GLES30.glUseProgram(program);
        GLES30.glActiveTexture(GLES30.GL_TEXTURE0);
        GLES30.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES,texture);
        GLES30.glEnableVertexAttribArray(0);
        GLES30.glEnableVertexAttribArray(1);
        GLES30.glVertexAttribPointer(0,2,GLES30.GL_FLOAT,false,0,corners);
        GLES30.glVertexAttribPointer(1,2,GLES30.GL_FLOAT,false,0,uv);
        GLES30.glDrawArrays(GLES30.GL_TRIANGLE_STRIP,0,4);
    }
}
