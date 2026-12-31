package org.uowrum.app;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.opengl.GLES30;
import android.opengl.GLSurfaceView;
import android.opengl.GLUtils;
import android.opengl.Matrix;
import android.os.Handler;
import android.os.Looper;
import android.os.Process;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import java.nio.ByteBuffer;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/** Slowly turning model. One finger rotates, two fingers zoom and move. */
final class ModelView extends GLSurfaceView implements GLSurfaceView.Renderer {
    private static final String VERTEX="""
        #version 300 es
        layout(location=0) in vec3 position;
        layout(location=1) in vec4 color;
        layout(location=2) in vec2 uv;
        uniform mat4 view,projection;
        uniform vec4 frame;
        uniform float point;
        out vec3 at,tint;
        out vec2 where;
        void main() {
            vec4 p=view*vec4((position-frame.xyz)/frame.w,1.);
            at=p.xyz;tint=color.rgb;where=uv;
            gl_Position=projection*p;
            gl_PointSize=clamp(point/-p.z,1.,12.);
        }
        """;
    private static final String FRAGMENT="""
        #version 300 es
        precision highp float;
        in vec3 at,tint;
        in vec2 where;
        out vec4 color;
        uniform int kind;
        uniform sampler2D image;
        void main() {
            vec3 n=normalize(cross(dFdx(at),dFdy(at)));
            color=vec4(kind==2?texture(image,where).rgb:kind==1?tint*(.35+.75*abs(n.z)):tint,1.);
        }
        """;
    private final Handler handler=new Handler(Looper.getMainLooper());
    private final ExecutorService loader=Executors.newSingleThreadExecutor();
    private final ScaleGestureDetector pinch;
    private String folder;
    private boolean turning,touched,moved;
    private float lastX,lastY;
    private int lastFingers;
    private volatile long cost;
    private volatile float yaw,pitch=20,zoom=1,moveX,moveY;
    // Below: rendering thread only.
    private int program,vertices,indices,texture,layout,count,kind=-1;
    private float[] frame={0,0,0,1};
    private float aspect=1,height=1;

    ModelView(Context context) {
        super(context);
        setEGLContextClientVersion(3);
        setEGLConfigChooser(8,8,8,0,24,0);
        setPreserveEGLContextOnPause(true);
        setRenderer(this);
        setRenderMode(RENDERMODE_WHEN_DIRTY);
        pinch=new ScaleGestureDetector(context,new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            @Override public boolean onScale(ScaleGestureDetector d) {
                zoom=Math.max(.2f,Math.min(40,zoom*d.getScaleFactor()));
                moved=true;
                return true;
            }
        });
    }

    void load(String work) {
        folder=work;
        loader.execute(() -> {
            long model=Core.load(work);
            // Decoding here keeps the picture moving.
            Bitmap image=model!=0 && Core.kind(model)==Core.TEXTURED?decode(Core.image(model)):null;
            queueEvent(() -> upload(model,image));
        });
    }

    private static Bitmap decode(ByteBuffer png) {
        byte[] bytes=new byte[png.remaining()];
        png.get(bytes);
        return BitmapFactory.decodeByteArray(bytes,0,bytes.length);
    }

    private static void fill(int target,int buffer,ByteBuffer data) {
        GLES30.glBindBuffer(target,buffer);
        GLES30.glBufferData(target,data.remaining(),data,GLES30.GL_STATIC_DRAW);
    }

    private void upload(long model,Bitmap image) {
        kind=-1;
        if (model==0) return;
        GLES30.glBindVertexArray(layout);
        ByteBuffer points=Core.vertices(model);
        fill(GLES30.GL_ARRAY_BUFFER,vertices,points);
        kind=Core.kind(model);
        int stride=kind==Core.TEXTURED?32:16;
        GLES30.glEnableVertexAttribArray(0);
        GLES30.glVertexAttribPointer(0,3,GLES30.GL_FLOAT,false,stride,0);
        if (kind==Core.TEXTURED) {
            GLES30.glDisableVertexAttribArray(1);
            GLES30.glEnableVertexAttribArray(2);
            GLES30.glVertexAttribPointer(2,2,GLES30.GL_FLOAT,false,stride,24);
        } else {
            GLES30.glDisableVertexAttribArray(2);
            GLES30.glEnableVertexAttribArray(1);
            GLES30.glVertexAttribPointer(1,4,GLES30.GL_UNSIGNED_BYTE,true,stride,12);
        }
        if (kind==Core.CLOUD) count=points.remaining()/stride;
        else {
            ByteBuffer data=Core.indices(model);
            fill(GLES30.GL_ELEMENT_ARRAY_BUFFER,indices,data);
            count=data.remaining()/4;
        }
        if (image!=null) {
            GLES30.glBindTexture(GLES30.GL_TEXTURE_2D,texture);
            GLUtils.texImage2D(GLES30.GL_TEXTURE_2D,0,image,0);
            GLES30.glGenerateMipmap(GLES30.GL_TEXTURE_2D);
            GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D,GLES30.GL_TEXTURE_MIN_FILTER,GLES30.GL_LINEAR_MIPMAP_LINEAR);
            image.recycle();
        }
        frame=Core.frame(model);
        Core.free(model);
        post(() -> moved=true);
    }

    private static int shader(int type,String source) {
        int shader=GLES30.glCreateShader(type);
        GLES30.glShaderSource(shader,source);
        GLES30.glCompileShader(shader);
        int[] ok=new int[1];
        GLES30.glGetShaderiv(shader,GLES30.GL_COMPILE_STATUS,ok,0);
        if (ok[0]==0) throw new IllegalStateException(GLES30.glGetShaderInfoLog(shader));
        return shader;
    }
    static int program(String vertex,String fragment) {
        int program=GLES30.glCreateProgram();
        GLES30.glAttachShader(program,shader(GLES30.GL_VERTEX_SHADER,vertex));
        GLES30.glAttachShader(program,shader(GLES30.GL_FRAGMENT_SHADER,fragment));
        GLES30.glLinkProgram(program);
        return program;
    }
    private int uniform(String name) { return GLES30.glGetUniformLocation(program,name); }

    @Override public void onSurfaceCreated(GL10 gl,EGLConfig config) {
        Process.setThreadPriority(Process.THREAD_PRIORITY_DISPLAY);
        program=program(VERTEX,FRAGMENT);
        int[] ids=new int[2];
        GLES30.glGenBuffers(2,ids,0);
        vertices=ids[0];indices=ids[1];
        GLES30.glGenTextures(1,ids,0);
        texture=ids[0];
        GLES30.glGenVertexArrays(1,ids,0);
        layout=ids[0];
        kind=-1;
        GLES30.glEnable(GLES30.GL_DEPTH_TEST);
        GLES30.glClearColor(.09f,.09f,.1f,1);
        // A new context has lost the model.
        handler.post(() -> { if (folder!=null) load(folder); });
    }

    @Override public void onSurfaceChanged(GL10 gl,int w,int h) {
        GLES30.glViewport(0,0,w,h);
        aspect=(float)w/h;height=h;
    }

    @Override public void onDrawFrame(GL10 gl) {
        long begin=System.nanoTime();
        draw();
        GLES30.glFinish();
        cost=(System.nanoTime()-begin)/1000000;
    }

    private void draw() {
        GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT|GLES30.GL_DEPTH_BUFFER_BIT);
        if (kind<0) return;
        float distance=2.8f/zoom*Math.max(1,1/aspect);
        float[] view=new float[16],projection=new float[16];
        Matrix.setIdentityM(view,0);
        Matrix.translateM(view,0,moveX*distance,moveY*distance,-distance);
        Matrix.rotateM(view,0,pitch,1,0,0);
        Matrix.rotateM(view,0,yaw,0,1,0);
        Matrix.perspectiveM(projection,0,45,aspect,distance*.05f,distance+40);
        GLES30.glUseProgram(program);
        GLES30.glUniformMatrix4fv(uniform("view"),1,false,view,0);
        GLES30.glUniformMatrix4fv(uniform("projection"),1,false,projection,0);
        GLES30.glUniform4fv(uniform("frame"),1,frame,0);
        GLES30.glUniform1f(uniform("point"),height*(count<100000?.008f:.004f));
        GLES30.glUniform1i(uniform("kind"),kind);
        GLES30.glBindTexture(GLES30.GL_TEXTURE_2D,texture);
        GLES30.glBindVertexArray(layout);
        if (kind==Core.CLOUD) GLES30.glDrawArrays(GLES30.GL_POINTS,0,count);
        else GLES30.glDrawElements(GLES30.GL_TRIANGLES,count,GLES30.GL_UNSIGNED_INT,0);
    }

    private void turn() {
        // Few frames during the calculation leave the graphics processor to it. Hot phones draw slowly:
        // pauses grow with the time of a frame, otherwise the whole system waits for this view.
        long delay=Math.min(5000,Core.busy()?Math.max(100,cost*8):Math.max(33,cost*2));
        if (!touched) yaw+=Math.min(delay,100)*.012f;
        if (!touched || moved) requestRender();
        moved=false;
        handler.postDelayed(this::turn,delay);
    }

    @Override public void onResume() { super.onResume();if (!turning) { turning=moved=true;turn(); } }
    @Override public void onPause() { turning=false;handler.removeCallbacksAndMessages(null);super.onPause(); }

    @Override public boolean onTouchEvent(MotionEvent e) {
        pinch.onTouchEvent(e);
        touched=true;
        float x=0,y=0;
        int fingers=e.getPointerCount();
        for (int i=0;i<fingers;++i) { x+=e.getX(i)/fingers;y+=e.getY(i)/fingers; }
        boolean move=e.getActionMasked()==MotionEvent.ACTION_MOVE;
        if (move && fingers==lastFingers) {
            if (fingers==1) {
                yaw+=(x-lastX)*.25f;
                pitch=Math.max(-90,Math.min(90,pitch+(y-lastY)*.25f));
            } else {
                moveX+=(x-lastX)/getHeight()*.83f;
                moveY-=(y-lastY)/getHeight()*.83f;
            }
            moved=true;
        }
        lastX=x;lastY=y;
        lastFingers=move || e.getActionMasked()==MotionEvent.ACTION_DOWN?fingers:0;
        return true;
    }
}
