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
import com.google.ar.core.PointCloud;
import com.google.ar.core.Pose;
import com.google.ar.core.Session;
import com.google.ar.core.TrackingState;
import com.google.ar.core.exceptions.CameraNotAvailableException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.util.Arrays;
import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/** Camera picture of ARCore and the place of the object in the room. */
final class ArView extends GLSurfaceView implements GLSurfaceView.Renderer {
    /** What one frame tells about the phone; coordinates are metres, Y is up. */
    static final class State {
        boolean tracking,metric; // metric: of ARCore
        long time;
        int pick; // number of the choice that target belongs to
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
    private volatile float[] choose; // x, y, number of the choice
    // Below: rendering thread only.
    private Anchor anchor;
    private int pick;
    private float[] spot; // the choice in work
    private final float[] seen=new float[16]; // the picture in which it was made
    private float far; // depth of the spot in it, zero if unknown
    private volatile boolean fixed;
    private int looked;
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
    /** The object is seen at x, y now, shares of the picture. */
    void choose(float x,float y,int pick) { fixed=false;choose=new float[]{x,y,pick}; }
    /** The series begins: the object stays where it is. */
    void fix() { fixed=true; }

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
                float[] view=new float[16],projection=new float[16];
                camera.getViewMatrix(view,0);
                camera.getProjectionMatrix(projection,0,.02f,100);
                Matrix.multiplyMM(state.screen,0,projection,0,view,0);
                aim(frame,state);
            }
            state.pick=pick;
            state.metric=true;
            if (anchor!=null) state.target=anchor.getPose().getTranslation();
            post(() -> listener.frame(state));
        } catch (CameraNotAvailableException|RuntimeException e) {
            // The next frame may work; a camera that has failed is reported by the camera callbacks.
            android.util.Log.w("UowRum","Frame",e);
        }
    }

    private void aim(Frame frame,State state) {
        float[] next=choose;
        if (next!=null) {
            if (choose==next) choose=null;
            if (anchor!=null) { anchor.detach();anchor=null; }
            spot=next;
            pick=(int)next[2];
            far=0;
            System.arraycopy(state.screen,0,seen,0,16);
        }
        if (spot==null || fixed && anchor!=null) return;
        // One measured point may belong to the floor behind the object: many of them are asked. Their
        // positions become better while the phone moves.
        float depth=0;
        int count=0;
        float x=2*spot[0]-1,y=1-2*spot[1];
        try (PointCloud cloud=frame.acquirePointCloud()) {
            FloatBuffer p=cloud.getPoints();
            float[] depths=new float[p.remaining()/4];
            for (int i=0;i<depths.length;++i) {
                float a=p.get(4*i),b=p.get(4*i+1),c=p.get(4*i+2),w=seen[3]*a+seen[7]*b+seen[11]*c+seen[15];
                if (w<.05f || p.get(4*i+3)<.05f) continue;
                float dx=(seen[0]*a+seen[4]*b+seen[8]*c+seen[12])/w-x,dy=(seen[1]*a+seen[5]*b+seen[9]*c+seen[13])/w-y;
                if (dx*dx+dy*dy*16/9<.09f) depths[count++]=w;
            }
            Arrays.sort(depths,0,count);
            if (count>=8) depth=depths[count/2];
        }
        float hit=0;
        String kind="none";
        if (far==0 && depth==0) for (HitResult h:frame.hitTest(width*spot[0],height*spot[1])) {
            // Planes are endless: beyond its measured part a floor would win over the object above it.
            if (h.getTrackable() instanceof Plane p && !p.isPoseInPolygon(h.getHitPose())) continue;
            if (h.getDistance()<.05f) continue;
            float[] p=h.getHitPose().getTranslation();
            hit=seen[3]*p[0]+seen[7]*p[1]+seen[11]*p[2]+seen[15];
            kind=h.getTrackable().getClass().getSimpleName();
            break;
        }
        if (++looked%30==0 || next!=null) android.util.Log.i("UowRum","Aim: "+count+" points, depth "+depth+", hit "+hit+" "+kind+", used "+far);
        if (depth==0) depth=hit;
        if (depth<=0 || far>0 && Math.abs(depth/far-1)<.03f) return;
        float[] at=GuideView.at(seen,x,y,depth);
        if (at==null || session==null) return;
        far=depth;
        if (anchor!=null) anchor.detach();
        anchor=session.createAnchor(Pose.makeTranslation(at));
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
