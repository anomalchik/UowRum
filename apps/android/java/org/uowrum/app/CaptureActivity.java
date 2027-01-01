package org.uowrum.app;

import android.Manifest;
import android.annotation.SuppressLint;
import android.app.Activity;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.graphics.Bitmap;
import android.graphics.ImageDecoder;
import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.graphics.SurfaceTexture;
import android.graphics.YuvImage;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureFailure;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.CaptureResult;
import android.hardware.camera2.TotalCaptureResult;
import android.hardware.camera2.params.MeteringRectangle;
import android.hardware.camera2.params.OutputConfiguration;
import android.hardware.camera2.params.SessionConfiguration;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.ExifInterface;
import android.media.Image;
import android.media.ImageReader;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;
import android.util.Range;
import android.util.Size;
import android.util.SizeF;
import android.view.Gravity;
import android.view.HapticFeedbackConstants;
import android.view.Surface;
import android.view.TextureView;
import android.view.View;
import android.view.WindowManager;
import android.widget.FrameLayout;
import android.widget.ImageView;
import android.widget.TextView;
import android.widget.Toast;
import java.io.File;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.file.Files;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * The white button starts a series and pauses it: then the object may be chosen again, for example closer. The series is taken from the places shown around the
 * object, one photograph from each; with a turntable at equal angles or intervals. Or every photograph
 * is taken by hand.
 */
public final class CaptureActivity extends Activity implements SensorEventListener,TextureView.SurfaceTextureListener {
    private static final int AUTO=0,TIME=1,MANUAL=2;
    private static final long PAUSE=700,INTERVAL=2000; // milliseconds
    private static final double BLUR=8,STILL=.06,CALM=.1; // pixels of the photograph; radians per second

    private final Handler main=new Handler(Looper.getMainLooper());
    private Project project;
    private FrameLayout root;
    private FrameLayout.LayoutParams frame;
    private TextureView preview;
    private boolean aimed;
    private GuideView.State before;
    // The core follows the object in small pictures of the camera.
    private ImageReader eyes;
    private HandlerThread follower,senses;
    private long tracker,spinner;
    private float[] stand; // rotation of the phone in front of the turntable
    private float[] recent;
    private long recentTime;
    private float turning; // widths of the picture per second
    private boolean turned360,spinning;
    private volatile boolean restart;
    private volatile float[] aim; // x, y, number of the choice
    private int followed; // follower thread: the choice in work
    private int picks,picked; // number of choices; the current one, zero without
    private final float[][] turns=new float[64][];
    private final long[] moments=new long[64];
    private int turned;
    private double speed; // of the camera around the object, radians per second
    private GuideView guide;
    private static final int DARK=0xff202224;
    private TextView hint,light;
    private ImageView gallery;
    private int pictures; // number of the last thumbnail
    private boolean peeking; // the photographs are looked at, the camera will go on
    private SensorManager sensors;
    private HandlerThread thread,writer;
    private Handler background;
    private CameraDevice device;
    private CameraCaptureSession session;
    private ImageReader reader;
    // Every photograph is a request of its own: only these get the full processing of the camera and
    // their own exposure. Without compression it does not stop the video for 0.6 s as JPEG does.
    private boolean plain=true;
    private volatile double shotTime;
    private volatile int shotIso;
    // One press or one place is one file: some cameras send full pictures on their own.
    private final AtomicBoolean wanted=new AtomicBoolean();
    private CameraCharacteristics camera;
    private int count;
    private int mode;
    private volatile boolean running;
    private boolean paused;
    private ShutterView shutter;
    private boolean closing;
    private boolean saving;
    private long last;
    private double rate;
    private volatile double exposure=.02;
    private volatile int sensitivity; // zero if the camera does not tell it
    private volatile int boosted=100,flicker; // percent after the sensor; frequency of the mains in the light
    private int least=1,most=1,boostMost=100;
    private volatile double lit,shotLit; // brightness of the video now and at the last shot
    private volatile double lift=1; // what photographs need to be as bright as the video
    private boolean manual;
    private double pace; // pixels per second at the last decision
    private volatile boolean focused;

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        project=Project.find(this,getIntent().getStringExtra("project"));
        if (project==null) { finish();return; }
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        sensors=getSystemService(SensorManager.class);
        count=project.list().size();
        root=new FrameLayout(this);
        root.setBackgroundColor(0xff000000);
        root.setFitsSystemWindows(true);
        preview=new TextureView(this);
        int width=getResources().getDisplayMetrics().widthPixels;
        int edge=Ui.px(this,16),row=Ui.px(this,84),bar=Ui.px(this,48),panel=row+bar+2*edge;
        // The picture stands on the buttons, the advice has the place above it.
        frame=new FrameLayout.LayoutParams(width,width*4/3,Gravity.BOTTOM);
        frame.bottomMargin=panel;
        root.addView(preview,frame);
        guide=new GuideView(this,this::pick);
        root.addView(guide,frame);
        int gap=Ui.px(this,16);
        hint=Ui.text(this,"",17,Ui.TEXT);
        hint.setGravity(Gravity.CENTER);
        hint.setShadowLayer(6,0,0,0xff000000);
        hint.setPadding(gap,gap,gap,gap);
        root.addView(hint,new FrameLayout.LayoutParams(-1,-2,Gravity.TOP));
        light=Ui.text(this,"",15,Ui.TEXT);
        light.setShadowLayer(6,0,0,0xff000000);
        FrameLayout.LayoutParams low=new FrameLayout.LayoutParams(-2,-2,Gravity.BOTTOM|Gravity.CENTER_HORIZONTAL);
        low.bottomMargin=panel+Ui.px(this,8);
        root.addView(light,low);
        int small=Ui.px(this,56),side=Ui.px(this,40);
        gallery=new ImageView(this);
        gallery.setScaleType(ImageView.ScaleType.CENTER_CROP);
        gallery.setBackground(Ui.plate(this,DARK,10));
        gallery.setClipToOutline(true);
        gallery.setContentDescription(Text.get(this,"shots"));
        gallery.setOnClickListener(v -> browse());
        place(gallery,small,Gravity.START,side,bar+edge+(row-small)/2);
        shutter=new ShutterView(this);
        shutter.setContentDescription(Text.get(this,"shoot"));
        shutter.setOnClickListener(v -> press());
        place(shutter,row,Gravity.CENTER_HORIZONTAL,0,bar+edge);
        ImageView ready=Ui.icon(this,R.drawable.check,Text.get(this,"ready"),this::complete);
        ready.setBackground(Ui.plate(this,DARK,28));
        place(ready,small,Gravity.END,side,bar+edge+(row-small)/2);
        // The guides need an object, surroundings have none.
        if (project.scene) mode=MANUAL;
        int[] modes=project.scene?new int[]{MANUAL}:project.table?new int[]{MANUAL,AUTO,TIME}:new int[]{MANUAL,AUTO};
        String[] names=new String[modes.length];
        for (int k=0;k<modes.length;++k) names[k]=Text.get(this,modes[k]==MANUAL?"manual":modes[k]==TIME?"by_time":project.table?"by_angle":"pairs_auto");
        root.addView(new ModeBar(this,names,project.scene?0:1,k -> {
            mode=modes[k];
            running=paused=false;
            picked=0;
            show();
        }),new FrameLayout.LayoutParams(-1,bar,Gravity.BOTTOM));
        setContentView(root);
        show();
        if (checkSelfPermission(Manifest.permission.CAMERA)!=PackageManager.PERMISSION_GRANTED)
            requestPermissions(new String[]{Manifest.permission.CAMERA},1);
    }

    private void press() {
        if (closing) return;
        if (mode==MANUAL) { take(-1);return; }
        if (running) { running=false;paused=true;show();return; }
        running=true;
        paused=false;
        last=0;
        restart=true;
        // Without a choice the object is in the middle.
        if (!project.table && picked==0) choose(.5f,.5f,false);
        show();
        guide.begin();
    }

    /** The series is over: back to the project. */
    private void complete() {
        closing=true;
        running=false;
        // The last photograph may still be on its way.
        if (saving) { main.postDelayed(this::complete,100);return; }
        finish();
    }

    /** Photographs taken so far; the object and its places stay for the return. */
    private void browse() {
        if (closing || count==0) return;
        if (running) { running=false;paused=true;show(); }
        peeking=true;
        startActivityForResult(new Intent(this,ReviewActivity.class).putExtra("project",project.id).putExtra("camera",true),1);
    }
    @Override protected void onActivityResult(int request,int result,Intent data) { if (result==RESULT_OK) complete(); }

    private void thumbnail(File photo) {
        int number=++pictures;
        new Thread(() -> {
            Bitmap b=null;
            try {
                if (photo!=null) b=ImageDecoder.decodeBitmap(ImageDecoder.createSource(photo),(decoder,info,source) ->
                    decoder.setTargetSampleSize(Math.max(1,Math.min(info.getSize().getWidth(),info.getSize().getHeight())/200)));
            } catch (IOException e) {
                Log.w("UowRum",photo.getName(),e);
            }
            Bitmap ready=b;
            main.post(() -> { if (number==pictures) gallery.setImageBitmap(ready); });
        },"thumbnail").start();
    }

    private void choose(float x,float y,boolean outlined) {
        picked=++picks;
        aimed=false;
        guide.choose(picked,outlined);
        aim=new float[]{x,y,picked};
    }

    /** The user has circled the object with a finger or touched it. */
    private void pick(float[] path) {
        if (thread==null || closing || running) return;
        float x=0,y=0,left=1,right=0,top=1,bottom=0;
        for (int i=0;i<path.length;i+=2) {
            left=Math.min(left,path[i]);right=Math.max(right,path[i]);
            top=Math.min(top,path[i+1]);bottom=Math.max(bottom,path[i+1]);
        }
        x=(left+right)/2;y=(top+bottom)/2;
        // A line along a part: its middle lies on the part, the middle of its bounds may not.
        int end=path.length-2;
        if (end>2 && Math.hypot(path[end]-path[0],path[end+1]-path[1])>.5*Math.hypot(right-left,bottom-top)) {
            x=path[end/4*2];y=path[end/4*2+1];
        }
        paused=false;
        choose(x,y,true);
        int number=picked;
        Bitmap picture=Bitmap.createBitmap(240,320,Bitmap.Config.ARGB_8888);
        preview.getBitmap(picture);
        outline(picture,path,number);
    }
    private void outline(Bitmap picture,float[] path,int number) {
        new Thread(() -> {
            int w=picture.getWidth(),h=picture.getHeight();
            int[] pixels=new int[w*h];
            picture.getPixels(pixels,0,w,0,0,w,h);
            long began=System.nanoTime();
            float[] found=Core.outline(pixels,w,h,path);
            Log.i("UowRum","Outline of "+found.length/2+" points from "+path.length/2+", "+(System.nanoTime()-began)/1000000+" ms");
            main.post(() -> {
                guide.outline(number,found);
                if (number==picked) guide.performHapticFeedback(HapticFeedbackConstants.VIRTUAL_KEY);
            });
        },"outline").start();
    }

    private void place(View v,int size,int side,int margin,int bottom) {
        FrameLayout.LayoutParams p=new FrameLayout.LayoutParams(size,size,Gravity.BOTTOM|side);
        p.setMargins(margin,0,margin,bottom);
        root.addView(v,p);
    }

    @Override public void onRequestPermissionsResult(int code,String[] names,int[] results) {
        if (results.length>0 && results[0]!=PackageManager.PERMISSION_GRANTED) { say(Text.get(this,"need_camera"));finish(); }
        // Otherwise onResume follows and opens the camera.
    }

    @Override protected void onResume() { super.onResume();resumeCamera(); }
    private void resumeCamera() {
        if (project==null || closing || checkSelfPermission(Manifest.permission.CAMERA)!=PackageManager.PERMISSION_GRANTED) return;
        thread=new HandlerThread("camera");
        thread.start();
        background=new Handler(thread.getLooper());
        writer=new HandlerThread("writer");
        writer.start();
        List<File> photos=project.list();
        count=photos.size();
        thumbnail(photos.isEmpty()?null:photos.get(photos.size()-1));
        running=false;
        if (follower==null) startFollower();
        peeking=false;
        show();
        Sensor gyroscope=sensors.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
        if (gyroscope!=null) sensors.registerListener(this,gyroscope,SensorManager.SENSOR_DELAY_GAME);
        if (preview.isAvailable()) open();
        else preview.setSurfaceTextureListener(this);
    }

    private void startFollower() {
        Sensor turn=sensors.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR);
        if (turn==null) turn=sensors.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR);
        picked=0;
        paused=false;
        guide.forget();
        // Its own thread: saving a photograph must not delay the rotation.
        senses=new HandlerThread("senses");
        senses.start();
        if (turn!=null) sensors.registerListener(history,turn,5000,new Handler(senses.getLooper()));
        follower=new HandlerThread("follower");
        follower.start();
        if (!project.table) tracker=Core.tracker();
        stand=null;
        aimed=false;
        aim=null;
    }

    @Override protected void onPause() { pauseCamera();if (!peeking) stopFollower();super.onPause(); }
    @Override protected void onDestroy() { stopFollower();super.onDestroy(); }
    private void pauseCamera() {
        if (sensors!=null) sensors.unregisterListener(this);
        session=null;
        before=null;
        if (device!=null) { device.close();device=null; }
        if (thread!=null) {
            // A photograph being saved is finished first.
            thread.quitSafely();
            try { thread.join(3000); } catch (InterruptedException e) { Thread.currentThread().interrupt(); }
            thread=null;
            writer.quitSafely();
            try { writer.join(3000); } catch (InterruptedException e) { Thread.currentThread().interrupt(); }
        }
        if (eyes!=null) {
            ImageReader old=eyes;
            eyes=null;
            old.setOnImageAvailableListener(null,null);
            if (follower!=null) new Handler(follower.getLooper()).post(old::close);
            else old.close();
        }
        if (reader!=null) { reader.close();reader=null; }
        saving=false;
        wanted.set(false);
    }
    private void stopFollower() {
        if (follower!=null) {
            sensors.unregisterListener(history);
            follower.quitSafely();
            try { follower.join(); } catch (InterruptedException e) { Thread.currentThread().interrupt(); }
            follower=null;
            try { if (tape!=null) tape.close(); } catch (IOException e) { Log.w("UowRum","Tape",e); }
            tape=null;taped=0;
            senses.quit();
            if (tracker!=0) Core.forget(tracker);
            if (spinner!=0) Core.halt(spinner);
            tracker=spinner=0;
        }
    }

    private void frame(GuideView.State state) {
        if (thread==null) return;
        boolean found=picked!=0 && state.pick==picked && state.target!=null;
        guide.place(state);
        aimed=found && guide.held();
        double distance=guide.distance();
        // Over a tenth of a second: between two frames the noise is larger than the motion.
        if (!state.tracking || distance==0) { before=null;speed=0; }
        else if (before==null) before=state;
        else if (state.time-before.time>100000000L) {
            double x=state.camera[0]-before.camera[0],y=state.camera[1]-before.camera[1],z=state.camera[2]-before.camera[2];
            speed=Math.sqrt(x*x+y*y+z*z)/distance/((state.time-before.time)/1e9);
            before=state;
        }
        if (!running && picked==0) decide();
        else if (!aimed) {
            // Nothing to hold on to in this picture, try the next one. The phone has moved: only the middle is known.
            if (!found && state.pick==picked) choose(.5f,.5f,false);
            advise(dim?"hint_dark":"hint_search");
        } else if (!state.tracking) advise("hint_lost");
        else decide();
    }

    private final SensorEventListener history=new SensorEventListener() {
        @Override public void onAccuracyChanged(Sensor sensor,int accuracy) {}
        @Override public void onSensorChanged(SensorEvent e) {
            float[] q=new float[4];
            SensorManager.getQuaternionFromVector(q,e.values);
            synchronized (turns) {
                turns[turned%turns.length]=q;
                moments[turned++%turns.length]=e.timestamp;
            }
        }
    };

    /** Rotation of the phone at a moment, null if it is not known. */
    private float[] rotationAt(long time) {
        float[] a=null,b=null;
        double part=0;
        synchronized (turns) {
            // Old data would move the object away.
            if (turned==0 || time-moments[(turned-1)%turns.length]>40000000) return null;
            for (int k=turned-1;k>=Math.max(0,turned-turns.length);--k) {
                a=turns[k%turns.length];
                long at=moments[k%turns.length];
                if (at<=time || b==null && k==Math.max(0,turned-turns.length)) {
                    if (b!=null) part=(double)(time-at)/Math.max(1,moments[(k+1)%turns.length]-at);
                    break;
                }
                b=a;
            }
        }
        if (a==null) return null;
        float[] q=a.clone(),r=new float[9];
        if (b!=null) {
            double sign=a[0]*b[0]+a[1]*b[1]+a[2]*b[2]+a[3]*b[3]<0?-1:1,p=Math.max(0,Math.min(1,part)),length=0;
            for (int k=0;k<4;++k) { q[k]=(float)(a[k]*(1-p)+sign*b[k]*p);length+=q[k]*q[k]; }
            for (int k=0;k<4;++k) q[k]/=(float)Math.sqrt(length);
        }
        SensorManager.getRotationMatrixFromVector(r,new float[]{q[1],q[2],q[3],q[0]});
        return r;
    }

    // Follower thread.
    private void look(ImageReader source) {
        try (Image image=source.acquireLatestImage()) {
            if (image==null) return;
            long time=image.getTimestamp();
            Integer clock=camera.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE);
            if (clock==null || clock!=CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME) time+=SystemClock.elapsedRealtimeNanos()-System.nanoTime();
            // The middle of the picture: half of the exposure and of the reading of the sensor later.
            float[] rotation=rotationAt(time+(long)(exposure*5e8)+8000000);
            if (rotation==null) { Log.w("UowRum","No rotation");return; }
            float[] lenses=camera.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS);
            SizeF size=camera.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE);
            Integer turn=camera.get(CameraCharacteristics.SENSOR_ORIENTATION);
            float focal=lenses==null || lenses.length==0 || size==null || size.getWidth()<=0?.75f:lenses[0]/size.getWidth();
            Image.Plane plane=image.getPlanes()[0];
            lit=brightness(plane.getBuffer(),image.getWidth(),image.getHeight(),plane.getRowStride());
            dim=lit<16;
            if (project.table) {
                turnTable(image,plane,turn==null?90:turn,focal,rotation,time);
                return;
            }
            float[] spot=aim;
            boolean now=spot!=null;
            if (now) { followed=(int)spot[2];if (aim==spot) aim=null; }
            record(plane,image.getWidth(),image.getHeight(),turn==null?90:turn,focal,rotation,time,now?spot:null);
            long began=System.nanoTime();
            float[] s=Core.track(tracker,plane.getBuffer(),image.getWidth(),image.getHeight(),plane.getRowStride(),turn==null?90:turn,focal,rotation,now,now?spot[0]:0,now?spot[1]:0);
            long spent=(System.nanoTime()-began)/1000000;
            GuideView.State state=new GuideView.State();
            state.time=time;
            state.pick=followed;
            state.tracking=s[1]>0;
            state.camera=Arrays.copyOfRange(s,2,5);
            if (s[0]>0) state.target=Arrays.copyOfRange(s,5,8);
            System.arraycopy(s,8,state.screen,0,16);
            if (++looked%30==0 || state.tracking!=visible) Log.i("UowRum","Follow "+state.tracking+" "+spent+" ms, focal "+focal+
                ", camera "+Arrays.toString(state.camera)+", object "+Arrays.toString(state.target));
            visible=state.tracking;
            main.post(() -> frame(state));
        } catch (IllegalStateException e) {
            // The screen is being closed.
        }
    }
    private volatile boolean dim; // too dark to see details
    private static double brightness(ByteBuffer data,int w,int h,int stride) {
        long sum=0;
        int n=0;
        for (int y=0;y<h;y+=16) for (int x=0;x<w;x+=16,++n) sum+=data.get(y*stride+x)&255;
        return (double)sum/n;
    }
    // For tuning on a computer: input of the tracker, only if the folder "track" has been created by hand.
    private java.io.DataOutputStream tape;
    private long taped;
    private void record(Image.Plane plane,int w,int h,int turn,float focal,float[] rotation,long time,float[] spot) {
        File folder=new File(getFilesDir(),"track");
        if (!folder.isDirectory() || taped>1200000000L) return;
        try {
            if (spot!=null) {
                if (tape!=null) tape.close();
                taped=0;
                tape=new java.io.DataOutputStream(new java.io.BufferedOutputStream(new java.io.FileOutputStream(new File(folder,time+".raw")),1<<20));
            }
            if (tape==null) return;
            tape.writeInt(w);tape.writeInt(h);tape.writeInt(turn);tape.writeFloat(focal);tape.writeLong(time);
            for (float f:rotation) tape.writeFloat(f);
            tape.writeFloat(spot==null?-1:spot[0]);tape.writeFloat(spot==null?-1:spot[1]);
            ByteBuffer data=plane.getBuffer().duplicate();
            byte[] row=new byte[w];
            for (int y=0;y<h;++y) { data.position(y*plane.getRowStride());data.get(row);tape.write(row); }
            taped+=w*h;
        } catch (IOException e) {
            Log.w("UowRum","Tape",e);
            tape=null;
        }
    }
    private static double degrees(double cosine) { return Math.toDegrees(Math.acos(Math.max(-1,Math.min(1,cosine)))); }

    private void turnTable(Image image,Image.Plane plane,int turn,float focal,float[] rotation,long time) {
        if (!running) {
            main.post(() -> { if (thread!=null) decide(); });
            return;
        }
        if (restart) { restart=false;stand=null; }
        // Gravity shows a slow inclination; the direction drifts by itself, so only quick turns count.
        boolean moved=stand==null || degrees(stand[6]*rotation[6]+stand[7]*rotation[7]+stand[8]*rotation[8])>2;
        if (recent==null || time-recentTime>1000000000L) { recent=rotation;recentTime=time; }
        double trace=0;
        for (int k=0;k<9;++k) trace+=recent[k]*rotation[k];
        moved|=degrees((trace-1)/2)>2.5;
        if (moved) {
            // Another height of the phone is another ring.
            if (spinner!=0) Core.halt(spinner);
            spinner=Core.spinner();
            stand=recent=rotation;
            recentTime=time;
        }
        float[] s=Core.spin(spinner,plane.getBuffer(),image.getWidth(),image.getHeight(),plane.getRowStride(),turn,focal,rotation);
        double seconds=Math.max(.001,(time-lookedAt)/1e9);
        lookedAt=time;
        if (++looked%30==0) Log.i("UowRum","Turn "+Arrays.toString(s)+", moved "+moved+", "+seconds+" s");
        boolean again=moved;
        main.post(() -> {
            if (thread==null) return;
            if (!running) return;
            if (again) guide.begin();
            spinning=s[0]>0;
            visible=s[1]>0;
            turned360=s[2]>0;
            turning=(float)(s[4]/seconds);
            guide.turn(s[3]);
            decide();
        });
    }
    private long lookedAt;
    private int looked;
    private boolean visible;

    @Override public void onSurfaceTextureAvailable(SurfaceTexture t,int w,int h) { if (thread!=null) open(); }
    @Override public void onSurfaceTextureSizeChanged(SurfaceTexture t,int w,int h) {}
    @Override public boolean onSurfaceTextureDestroyed(SurfaceTexture t) { return true; }
    @Override public void onSurfaceTextureUpdated(SurfaceTexture t) {}

    private static Size largest(Size[] sizes,int limit) {
        Size best=null;
        for (Size s:sizes) if (Math.abs(s.getWidth()*3-s.getHeight()*4)<=16 && (long)s.getWidth()*s.getHeight()<=limit &&
            (best==null || s.getWidth()>best.getWidth())) best=s;
        if (best==null) throw new IllegalStateException("4:3");
        return best;
    }

    @SuppressLint("MissingPermission")
    private void open() {
        try {
            CameraManager cameras=getSystemService(CameraManager.class);
            String id=null;
            for (String c:cameras.getCameraIdList()) {
                CameraCharacteristics info=cameras.getCameraCharacteristics(c);
                Integer facing=info.get(CameraCharacteristics.LENS_FACING);
                if (facing!=null && facing==CameraCharacteristics.LENS_FACING_BACK) { id=c;camera=info;break; }
            }
            if (id==null) throw new IllegalStateException("LENS_FACING_BACK");
            int[] abilities=camera.get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES);
            Range<Integer> range=camera.get(CameraCharacteristics.SENSOR_INFO_SENSITIVITY_RANGE);
            manual=range!=null && abilities!=null && Arrays.stream(abilities).anyMatch(a -> a==CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_MANUAL_SENSOR);
            // More only multiplies the noise.
            most=manual?Math.min(range.getUpper(),6400):1;
            least=manual?range.getLower():1;
            Range<Integer> after=camera.get(CameraCharacteristics.CONTROL_POST_RAW_SENSITIVITY_BOOST_RANGE);
            boostMost=after==null?100:Math.min(after.getUpper(),400);
            StreamConfigurationMap map=camera.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
            Size photo=largest(map.getOutputSizes(ImageFormat.JPEG),17000000);
            Size whole=largest(map.getOutputSizes(ImageFormat.YUV_420_888),17000000);
            if (whole.getWidth()<photo.getWidth()) plain=false;
            Log.i("UowRum","Photographs "+photo+", without compression "+whole+" "+plain);
            reader=ImageReader.newInstance(photo.getWidth(),photo.getHeight(),plain?ImageFormat.YUV_420_888:ImageFormat.JPEG,3);
            reader.setOnImageAvailableListener(this::store,background);
            Size screen=largest(map.getOutputSizes(SurfaceTexture.class),1600000);
            preview.getSurfaceTexture().setDefaultBufferSize(screen.getWidth(),screen.getHeight());
            Size small=largest(map.getOutputSizes(ImageFormat.YUV_420_888),400000);
            eyes=ImageReader.newInstance(small.getWidth(),small.getHeight(),ImageFormat.YUV_420_888,2);
            eyes.setOnImageAvailableListener(this::look,new Handler(follower.getLooper()));
            Surface surface=new Surface(preview.getSurfaceTexture());
            cameras.openCamera(id,new CameraDevice.StateCallback() {
                @Override public void onOpened(CameraDevice d) { main.post(() -> connect(d,surface)); }
                @Override public void onDisconnected(CameraDevice d) { d.close(); }
                @Override public void onError(CameraDevice d,int error) { d.close();fail("error "+error); }
            },background);
        } catch (CameraAccessException|RuntimeException e) {
            fail(e.getMessage());
        }
    }

    private void connect(CameraDevice opened,Surface surface) {
        if (thread==null || reader==null) { opened.close();return; }
        device=opened;
        try {
            CaptureRequest.Builder stream=opened.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            stream.addTarget(surface);
            List<OutputConfiguration> outputs=new ArrayList<>(List.of(new OutputConfiguration(surface),new OutputConfiguration(reader.getSurface())));
            stream.addTarget(eyes.getSurface());
            outputs.add(new OutputConfiguration(eyes.getSurface()));
            // Stabilized pictures would not agree with the sensors.
            stream.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE,CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF);
            stream.set(CaptureRequest.CONTROL_AF_MODE,CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE);
            // The object is in the middle; a window or a monitor behind it must not make it dark.
            Rect whole=camera.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE);
            if (whole!=null) {
                MeteringRectangle[] middle={new MeteringRectangle(whole.width()*3/10,whole.height()*3/10,whole.width()*4/10,whole.height()*4/10,MeteringRectangle.METERING_WEIGHT_MAX)};
                Integer light=camera.get(CameraCharacteristics.CONTROL_MAX_REGIONS_AE),focus=camera.get(CameraCharacteristics.CONTROL_MAX_REGIONS_AF);
                if (light!=null && light>0) stream.set(CaptureRequest.CONTROL_AE_REGIONS,middle);
                if (focus!=null && focus>0) stream.set(CaptureRequest.CONTROL_AF_REGIONS,middle);
            }
            opened.createCaptureSession(new SessionConfiguration(SessionConfiguration.SESSION_REGULAR,
                outputs,background::post,
                new CameraCaptureSession.StateCallback() {
                    @Override public void onConfigured(CameraCaptureSession s) {
                        try {
                            s.setRepeatingRequest(stream.build(),watcher,background);
                            main.post(() -> { if (device==opened) session=s; });
                        } catch (CameraAccessException|IllegalStateException e) {
                            // The screen has just been closed.
                        }
                    }
                    @Override public void onConfigureFailed(CameraCaptureSession s) {
                        if (!plain) { fail("configuration");return; }
                        main.post(() -> {
                            if (thread==null || isFinishing()) return;
                            pauseCamera();
                            plain=false;
                            resumeCamera();
                        });
                    }
                }));
        } catch (CameraAccessException|RuntimeException e) {
            fail(e.getMessage());
        }
    }

    private final CameraCaptureSession.CaptureCallback watcher=new CameraCaptureSession.CaptureCallback() {
        @Override public void onCaptureCompleted(CameraCaptureSession s,CaptureRequest r,TotalCaptureResult result) {
            Long moment=result.get(CaptureResult.SENSOR_TIMESTAMP);
            if (moment!=null) {
                if (streamed!=0 && moment-streamed>120000000L) Log.w("UowRum","Video stopped for "+(moment-streamed)/1000000+" ms, "+(System.currentTimeMillis()-last)+" ms after a shot");
                streamed=moment;
            }
            Long time=result.get(CaptureResult.SENSOR_EXPOSURE_TIME);
            if (time!=null) exposure=time/1e9;
            Integer iso=result.get(CaptureResult.SENSOR_SENSITIVITY);
            if (iso!=null) sensitivity=iso;
            Integer boost=result.get(CaptureResult.CONTROL_POST_RAW_SENSITIVITY_BOOST),lamp=result.get(CaptureResult.STATISTICS_SCENE_FLICKER);
            boosted=boost==null?100:boost;
            flicker=lamp==null?0:lamp==CaptureResult.STATISTICS_SCENE_FLICKER_50HZ?50:lamp==CaptureResult.STATISTICS_SCENE_FLICKER_60HZ?60:0;
            Integer focus=result.get(CaptureResult.CONTROL_AF_STATE);
            focused=focus==null || focus==CaptureResult.CONTROL_AF_STATE_PASSIVE_FOCUSED ||
                focus==CaptureResult.CONTROL_AF_STATE_FOCUSED_LOCKED || focus==CaptureResult.CONTROL_AF_STATE_INACTIVE;
        }
    };

    @Override public void onAccuracyChanged(Sensor sensor,int accuracy) {}
    @Override public void onSensorChanged(SensorEvent e) {
        double now=Math.sqrt(e.values[0]*e.values[0]+e.values[1]*e.values[1]+e.values[2]*e.values[2]);
        // Rises at once and falls slowly, so a shake is not missed between two events.
        rate=Math.max(now,rate*.85);
    }

    private void decide() {
        long since=System.currentTimeMillis()-last;
        // The focal length of a phone camera is about 0.75 of the width of its photograph.
        double moving=reader==null?1e9:(rate+speed)*.75*reader.getWidth()+turning*reader.getHeight();
        pace=moving;
        Shutter plan=plan();
        double blur=moving*(plan==null?exposure:plan.seconds);
        light.setText(plan!=null?Ui.exposure(plan.seconds,plan.total()):sensitivity==0?"":Ui.exposure(exposure,sensitivity));
        int spot=mode==AUTO && running && (!project.table || spinning && visible)?guide.due():-1;
        if (spot<0) arrived=0;
        else if (arrived==0) arrived=System.currentTimeMillis();
        // In a dark room a hand is never steady enough: a slightly blurred photograph is better than none.
        boolean steady=blur<(arrived>0 && System.currentTimeMillis()-arrived>1500?2:1)*BLUR;
        boolean due=running && (mode==TIME?since>=INTERVAL:spot>=0 && since>=PAUSE);
        if (mode==TIME) steady&=rate<STILL;
        if (!project.table && mode==AUTO) {
            // The phone has to stop first; a trembling hand gets a wider limit after a while.
            double limit=arrived>0 && System.currentTimeMillis()-arrived>1500?2:1;
            if (rate>limit*CALM || speed>limit*CALM) calm=0;
            else if (calm==0) calm=System.currentTimeMillis();
            steady&=calm>0 && System.currentTimeMillis()-calm>=200;
        }
        if (running && System.currentTimeMillis()-told>1000) {
            told=System.currentTimeMillis();
            Log.i("UowRum","Waiting, place "+spot+", nearest "+guide.nearest()+", blur "+blur+", exposure "+exposure+", rate "+rate+", speed "+speed+", focused "+focused);
        }
        boolean centred=mode!=AUTO || guide.centred();
        if (due && steady && focused && centred) take(spot);
        String key;
        if (mode==MANUAL) key="hint_manual";
        else if (!running) key=project.table?"hint_begin":paused?"hint_paused":picked!=0?"hint_chosen":"hint_target";
        else if (!project.table) key=guide.left()==0?"hint_all":!centred?"hint_centre":spot>=0 && !steady?"hint_steady":"hint_orbit";
        else if (mode==TIME) key=rate<STILL?"hint_table":"hint_moved";
        else key=!spinning?"hint_spin":!visible?"hint_unseen":turned360?"hint_ring":spot>=0 && !steady?"hint_slower":"hint_turning";
        advise(key);
    }
    private void advise(String key) {
        String title=Text.get(this,"phone_photos",count);
        if (project.table && running && spinning && mode==AUTO) title+="   ·   "+Math.round(guide.degrees())+"°";
        hint.setText(title+"\n"+Text.get(this,key));
    }

    private long told,arrived,calm;
    private volatile long streamed;

    /** Exposure of a photograph taken now, null if the camera chooses it. */
    private Shutter plan() {
        return !manual || sensitivity==0?null:Shutter.plan(exposure*sensitivity*boosted/100*lift,pace,flicker,least,most,boostMost);
    }
    private void best(CaptureRequest.Builder still,CaptureRequest.Key<Integer> key,CameraCharacteristics.Key<int[]> modes,int value) {
        int[] all=camera.get(modes);
        if (all!=null && Arrays.stream(all).anyMatch(m -> m==value)) still.set(key,value);
    }

    private void show() {
        shutter.running(running);
        guide.show(mode!=AUTO?GuideView.NONE:project.table?GuideView.RING:GuideView.GLOBE);
        decide();
    }

    /** place: of the guide, -1 without one. */
    private void take(int place) {
        if (session==null || saving || reader==null) return;
        try {
            Shutter plan=plan();
            shotTime=plan==null?exposure:plan.seconds;
            shotIso=plan==null?sensitivity:plan.total();
            shotLit=lit;
            CaptureRequest.Builder still=device.createCaptureRequest(CameraDevice.TEMPLATE_STILL_CAPTURE);
            still.addTarget(reader.getSurface());
            still.set(CaptureRequest.CONTROL_AF_MODE,CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE);
            best(still,CaptureRequest.NOISE_REDUCTION_MODE,CameraCharacteristics.NOISE_REDUCTION_AVAILABLE_NOISE_REDUCTION_MODES,CaptureRequest.NOISE_REDUCTION_MODE_HIGH_QUALITY);
            best(still,CaptureRequest.EDGE_MODE,CameraCharacteristics.EDGE_AVAILABLE_EDGE_MODES,CaptureRequest.EDGE_MODE_HIGH_QUALITY);
            best(still,CaptureRequest.TONEMAP_MODE,CameraCharacteristics.TONEMAP_AVAILABLE_TONE_MAP_MODES,CaptureRequest.TONEMAP_MODE_HIGH_QUALITY);
            best(still,CaptureRequest.COLOR_CORRECTION_ABERRATION_MODE,CameraCharacteristics.COLOR_CORRECTION_AVAILABLE_ABERRATION_MODES,CaptureRequest.COLOR_CORRECTION_ABERRATION_MODE_HIGH_QUALITY);
            if (plan!=null) {
                still.set(CaptureRequest.CONTROL_ENABLE_ZSL,false); // a picture taken before would have another exposure
                still.set(CaptureRequest.CONTROL_AE_MODE,CaptureRequest.CONTROL_AE_MODE_OFF);
                still.set(CaptureRequest.SENSOR_EXPOSURE_TIME,(long)(plan.seconds*1e9));
                still.set(CaptureRequest.SENSOR_SENSITIVITY,plan.iso);
                if (boostMost>100) still.set(CaptureRequest.CONTROL_POST_RAW_SENSITIVITY_BOOST,plan.boost);
            }
            if (!plain) {
                still.set(CaptureRequest.JPEG_QUALITY,(byte)96);
                // All photographs keep the axes of the sensor; the turn is only written to EXIF.
                still.set(CaptureRequest.JPEG_ORIENTATION,0);
            }
            wanted.set(true);
            session.capture(still.build(),new CameraCaptureSession.CaptureCallback() {
                @Override public void onCaptureFailed(CameraCaptureSession s,CaptureRequest r,CaptureFailure f) { wanted.set(false);main.post(() -> saving=false); }
            },background);
            saving=true;
            last=System.currentTimeMillis();
            Log.i("UowRum","Shot, mode "+mode+", place "+place+", exposure "+shotTime+" of "+exposure+", sensitivity "+shotIso+" of "+sensitivity+" x "+boosted+", flicker "+flicker+", speed "+speed+", rate "+rate);
            guide.shot(place);
            guide.performHapticFeedback(HapticFeedbackConstants.VIRTUAL_KEY);
        } catch (CameraAccessException|IllegalStateException e) {
            wanted.set(false);
            fail(e.getMessage());
        }
    }

    // Camera thread. The picture is given back at once: while it is held, the video waits.
    private void store(ImageReader source) {
        try (Image image=source.acquireNextImage()) {
            if (image==null || !wanted.getAndSet(false)) return;
            int w=image.getWidth(),h=image.getHeight();
            byte[] bytes;
            Log.i("UowRum","Photograph after "+(System.currentTimeMillis()-last)+" ms");
            boolean ready=image.getFormat()==ImageFormat.JPEG;
            if (ready) {
                ByteBuffer data=image.getPlanes()[0].getBuffer();
                bytes=new byte[data.remaining()];
                data.get(bytes);
            } else {
                bytes=copy(image);
                // The exposure alone does not tell how bright the processing makes a picture.
                double got=brightness(ByteBuffer.wrap(bytes),w,h,w),wanted=shotLit;
                if (manual && wanted>20 && wanted<200 && got>5) lift=Math.max(.5,Math.min(3,lift*Math.max(.5,Math.min(2,Math.pow(wanted/got,1.5)))));
                Log.i("UowRum","Brightness "+got+" of "+wanted+", lift "+lift);
            }
            new Handler(writer.getLooper()).post(() -> save(bytes,ready,w,h));
        } catch (RuntimeException e) {
            fail(e.getMessage());
        }
    }
    private void save(byte[] bytes,boolean ready,int w,int h) {
        File target=new File(project.photos(),"IMG_"+new SimpleDateFormat("yyyyMMdd_HHmmss_SSS",Locale.ROOT).format(new Date())+".jpg");
        // Files from another folder would keep its permissions and stay invisible for the computer.
        File fresh=new File(project.photos(),"shot.tmp");
        try {
            if (ready) Files.write(fresh.toPath(),bytes);
            else try (java.io.OutputStream out=new java.io.BufferedOutputStream(new java.io.FileOutputStream(fresh),1<<16)) {
                if (!new YuvImage(bytes,ImageFormat.NV21,w,h,null).compressToJpeg(new Rect(0,0,w,h),96,out)) throw new IOException("JPEG");
            }
            describe(fresh,w,h);
            Files.move(fresh.toPath(),target.toPath());
            main.post(() -> { ++count;saving=false;thumbnail(target); });
        } catch (IOException|RuntimeException e) {
            fresh.delete();
            fail(e.getMessage());
        }
    }

    private static byte[] copy(Image image) {
        int w=image.getWidth(),h=image.getHeight();
        byte[] all=new byte[w*h*3/2];
        Image.Plane[] planes=image.getPlanes();
        ByteBuffer luma=planes[0].getBuffer();
        for (int y=0;y<h;++y) { luma.position(y*planes[0].getRowStride());luma.get(all,y*w,w); }
        // Order of NV21: V before U.
        for (int k=1;k<3;++k) {
            ByteBuffer data=planes[k].getBuffer();
            int step=planes[k].getPixelStride(),stride=planes[k].getRowStride();
            byte[] row=new byte[(w/2-1)*step+1];
            for (int y=0;y<h/2;++y) {
                data.position(y*stride);
                data.get(row);
                for (int x=0,to=w*h+y*w+2-k;x<w/2;++x,to+=2) all[to]=row[x*step];
            }
        }
        return all;
    }

    // The core needs the camera and its angle of view; not every camera driver writes them.
    private void describe(File photo,int width,int height) throws IOException {
        ExifInterface exif=new ExifInterface(photo);
        float[] lenses=camera.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS);
        SizeF sensor=camera.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE);
        if (lenses!=null && lenses.length>0 && sensor!=null && sensor.getWidth()>0) {
            double diagonal=sensor.getWidth()*Math.hypot(width,height)/width;
            exif.setAttribute(ExifInterface.TAG_FOCAL_LENGTH,Math.round(lenses[0]*1000)+"/1000");
            exif.setAttribute(ExifInterface.TAG_FOCAL_LENGTH_IN_35MM_FILM,String.valueOf(Math.round(lenses[0]*43.267/diagonal)));
        }
        if (exif.getAttributeDouble(ExifInterface.TAG_EXPOSURE_TIME,0)==0) {
            exif.setAttribute(ExifInterface.TAG_EXPOSURE_TIME,String.valueOf(shotTime));
            exif.setAttribute(ExifInterface.TAG_ISO_SPEED_RATINGS,String.valueOf(shotIso));
            exif.setAttribute(ExifInterface.TAG_DATETIME,new SimpleDateFormat("yyyy:MM:dd HH:mm:ss",Locale.ROOT).format(new Date()));
        }
        exif.setAttribute(ExifInterface.TAG_MAKE,Build.MANUFACTURER);
        exif.setAttribute(ExifInterface.TAG_MODEL,Build.MODEL);
        Integer turn=camera.get(CameraCharacteristics.SENSOR_ORIENTATION);
        int value=turn==null?ExifInterface.ORIENTATION_NORMAL:turn==90?ExifInterface.ORIENTATION_ROTATE_90:
            turn==180?ExifInterface.ORIENTATION_ROTATE_180:turn==270?ExifInterface.ORIENTATION_ROTATE_270:ExifInterface.ORIENTATION_NORMAL;
        exif.setAttribute(ExifInterface.TAG_ORIENTATION,String.valueOf(value));
        exif.saveAttributes();
    }

    private void say(String message) { Toast.makeText(this,message,Toast.LENGTH_LONG).show(); }
    private void fail(String reason) {
        main.post(() -> {
            if (isFinishing()) return;
            say(Text.get(this,"err_camera",reason));
            finish();
        });
    }
}
