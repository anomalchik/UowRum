package org.uowrum.app;

import android.Manifest;
import android.annotation.SuppressLint;
import android.app.Activity;
import android.content.Context;
import android.content.pm.PackageManager;
import android.graphics.ImageFormat;
import android.graphics.SurfaceTexture;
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
import android.util.Log;
import android.util.Size;
import android.util.SizeF;
import android.view.Gravity;
import android.view.HapticFeedbackConstants;
import android.view.Surface;
import android.view.TextureView;
import android.view.View;
import android.view.WindowManager;
import android.widget.FrameLayout;
import android.widget.TextView;
import android.widget.Toast;
import com.google.ar.core.ArCoreApk;
import com.google.ar.core.Config;
import com.google.ar.core.Session;
import com.google.ar.core.SharedCamera;
import com.google.ar.core.exceptions.UnavailableApkTooOldException;
import com.google.ar.core.exceptions.UnavailableException;
import java.io.File;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.file.Files;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.EnumSet;
import java.util.List;
import java.util.Locale;

/**
 * Takes the series itself: on the way around an object whenever a new side is seen and the phone is
 * steady, with a turntable at equal intervals while the phone stands still.
 */
public final class CaptureActivity extends Activity implements SensorEventListener,TextureView.SurfaceTextureListener,ArView.Listener {
    private static final double STEP=9; // degrees between photographs
    private static final long PAUSE=700,INTERVAL=2000; // milliseconds
    private static final double BLUR=3,STILL=.06; // pixels; radians per second

    private final Handler main=new Handler(Looper.getMainLooper());
    private final float[] rotation=new float[9];
    private Project project;
    private FrameLayout root;
    private FrameLayout.LayoutParams frame;
    private TextureView preview;
    private ArView view; // null: guidance by the gyroscope
    private Session ar;
    private int texture;
    private boolean asked,aimed;
    private ArView.State before;
    private double speed; // of the camera around the object, radians per second
    private GuideView guide;
    private TextView hint,automatic;
    private SensorManager sensors;
    private HandlerThread thread;
    private Handler background;
    private CameraDevice device;
    private CameraCaptureSession session;
    private ImageReader reader;
    private CameraCharacteristics camera;
    private int count;
    private boolean auto,saving;
    private long last;
    private double rate;
    private volatile double exposure=.02;
    private volatile boolean focused;

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        project=Project.find(this,getIntent().getStringExtra("project"));
        if (project==null) { finish();return; }
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        sensors=getSystemService(SensorManager.class);
        count=project.list().size();
        auto=!project.table;
        root=new FrameLayout(this);
        root.setBackgroundColor(0xff000000);
        root.setFitsSystemWindows(true);
        preview=new TextureView(this);
        int width=getResources().getDisplayMetrics().widthPixels;
        frame=new FrameLayout.LayoutParams(width,width*4/3,Gravity.CENTER);
        if (project.table) root.addView(preview,frame);
        else {
            view=new ArView(this,this);
            root.addView(view,frame);
        }
        guide=new GuideView(this);
        guide.setVisibility(project.table?View.INVISIBLE:View.VISIBLE);
        root.addView(guide,frame);
        int gap=Ui.px(this,16);
        hint=Ui.text(this,"",17,Ui.TEXT);
        hint.setGravity(Gravity.CENTER);
        hint.setShadowLayer(6,0,0,0xff000000);
        hint.setPadding(gap,gap,gap,gap);
        root.addView(hint,new FrameLayout.LayoutParams(-1,-2,Gravity.TOP));
        View shutter=new View(this);
        shutter.setBackground(Ui.plate(this,0xffffffff,36));
        shutter.setContentDescription(Text.get(this,"shoot"));
        shutter.setOnClickListener(v -> { if (view!=null && !aimed) view.choose();else take(); });
        place(root,shutter,Ui.px(this,72),Ui.px(this,72),Gravity.CENTER_HORIZONTAL);
        automatic=Ui.button(this,Text.get(this,"pairs_auto"),Ui.CARD,() -> { auto=!auto;last=System.currentTimeMillis();show(); });
        place(root,automatic,-2,-2,Gravity.START);
        place(root,Ui.button(this,Text.get(this,"ready"),Ui.CARD,this::finish),-2,-2,Gravity.END);
        setContentView(root);
        show();
        if (checkSelfPermission(Manifest.permission.CAMERA)!=PackageManager.PERMISSION_GRANTED)
            requestPermissions(new String[]{Manifest.permission.CAMERA},1);
    }

    private void place(FrameLayout root,View v,int w,int h,int side) {
        FrameLayout.LayoutParams p=new FrameLayout.LayoutParams(w,h,Gravity.BOTTOM|side);
        int gap=Ui.px(this,20);
        p.setMargins(gap,0,gap,h>0?gap:gap+Ui.px(this,12));
        root.addView(v,p);
    }

    @Override public void onRequestPermissionsResult(int code,String[] names,int[] results) {
        if (results.length>0 && results[0]!=PackageManager.PERMISSION_GRANTED) { say(Text.get(this,"need_camera"));finish(); }
        // Otherwise onResume follows and opens the camera.
    }

    @Override protected void onResume() { super.onResume();resumeCamera(); }
    private void resumeCamera() {
        if (project==null || checkSelfPermission(Manifest.permission.CAMERA)!=PackageManager.PERMISSION_GRANTED) return;
        if (view!=null && !prepare()) return;
        thread=new HandlerThread("camera");
        thread.start();
        background=new Handler(thread.getLooper());
        Sensor turn=sensors.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR);
        if (turn==null) turn=sensors.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR);
        if (turn!=null && view==null) sensors.registerListener(this,turn,SensorManager.SENSOR_DELAY_GAME);
        Sensor gyroscope=sensors.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
        if (gyroscope!=null) sensors.registerListener(this,gyroscope,SensorManager.SENSOR_DELAY_GAME);
        if (view!=null) {
            view.onResume();
            if (texture!=0) open();
        } else if (preview.isAvailable()) open();
        else preview.setSurfaceTextureListener(this);
    }

    @Override protected void onPause() { pauseCamera();super.onPause(); }
    private void pauseCamera() {
        if (sensors!=null) sensors.unregisterListener(this);
        session=null;
        before=null;
        if (view!=null && thread!=null) {
            view.halt();
            view.onPause();
            if (ar!=null) ar.pause();
        }
        if (device!=null) { device.close();device=null; }
        if (thread!=null) {
            // A photograph being saved is finished first.
            thread.quitSafely();
            try { thread.join(3000); } catch (InterruptedException e) { Thread.currentThread().interrupt(); }
            thread=null;
        }
        if (reader!=null) { reader.close();reader=null; }
        saving=false;
    }

    @Override protected void onDestroy() {
        if (ar!=null) ar.close();
        super.onDestroy();
    }

    /** False while Google Play installs ARCore; this screen resumes afterwards. */
    private boolean prepare() {
        if (ar!=null) return true;
        try {
            // An installed service is tried even on a phone that Google has not certified.
            boolean installed=true;
            try { getPackageManager().getPackageInfo("com.google.ar.core",0); }
            catch (PackageManager.NameNotFoundException e) { installed=false; }
            if (!installed && install()) return false;
            try { ar=new Session(this,EnumSet.of(Session.Feature.SHARED_CAMERA)); }
            catch (UnavailableApkTooOldException e) {
                if (install()) return false;
                throw e;
            }
            Config config=ar.getConfig().setFocusMode(Config.FocusMode.AUTO).setUpdateMode(Config.UpdateMode.LATEST_CAMERA_IMAGE)
                .setLightEstimationMode(Config.LightEstimationMode.DISABLED).setPlaneFindingMode(Config.PlaneFindingMode.HORIZONTAL);
            if (ar.isDepthModeSupported(Config.DepthMode.AUTOMATIC)) config.setDepthMode(Config.DepthMode.AUTOMATIC);
            ar.configure(config);
        } catch (UnavailableException|RuntimeException|LinkageError e) {
            forget(e);
        }
        return true;
    }

    private boolean install() throws UnavailableException {
        boolean first=!asked;
        asked=true;
        return ArCoreApk.getInstance().requestInstall(this,first)==ArCoreApk.InstallStatus.INSTALL_REQUESTED;
    }

    /** Continue with the gyroscope. */
    private void forget(Throwable reason) {
        Log.w("UowRum","ARCore",reason);
        say(Text.get(this,"no_ar",reason.getClass().getSimpleName()));
        root.removeView(view);
        view=null;
        if (ar!=null) { ar.close();ar=null; }
        guide.reset();
        root.addView(preview,0,frame);
    }
    private void retry(Throwable reason) {
        main.post(() -> {
            if (view==null || thread==null || isFinishing()) return;
            pauseCamera();
            forget(reason);
            resumeCamera();
        });
    }

    @Override public void ready(int id) { texture=id;if (view!=null && thread!=null && device==null && reader==null) open(); }
    @Override public void frame(ArView.State state) {
        if (view==null || thread==null) return;
        guide.place(state);
        aimed=state.target!=null;
        double distance=guide.distance();
        if (state.tracking && before!=null && before.tracking && state.time>before.time && distance>0) {
            double x=state.camera[0]-before.camera[0],y=state.camera[1]-before.camera[1],z=state.camera[2]-before.camera[2];
            speed=Math.max(Math.sqrt(x*x+y*y+z*z)/distance/((state.time-before.time)/1e9),speed*.7);
        }
        before=state;
        if (!state.tracking) hint.setText(Text.get(this,"hint_tracking"));
        else if (!aimed) hint.setText(Text.get(this,"hint_target"));
        else decide();
    }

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
            if (view!=null) {
                id=ar.getCameraConfig().getCameraId();
                camera=cameras.getCameraCharacteristics(id);
            }
            if (id==null) throw new IllegalStateException("LENS_FACING_BACK");
            StreamConfigurationMap map=camera.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
            Size photo=largest(map.getOutputSizes(ImageFormat.JPEG),17000000);
            reader=ImageReader.newInstance(photo.getWidth(),photo.getHeight(),ImageFormat.JPEG,2);
            reader.setOnImageAvailableListener(this::store,background);
            if (view!=null) {
                SharedCamera shared=ar.getSharedCamera();
                shared.setAppSurfaces(id,List.of(reader.getSurface()));
                cameras.openCamera(id,shared.createARDeviceStateCallback(new CameraDevice.StateCallback() {
                    @Override public void onOpened(CameraDevice d) { main.post(() -> share(d)); }
                    @Override public void onDisconnected(CameraDevice d) { d.close(); }
                    @Override public void onError(CameraDevice d,int error) { d.close();retry(new IllegalStateException("camera "+error)); }
                },background),background);
                return;
            }
            Size screen=largest(map.getOutputSizes(SurfaceTexture.class),1600000);
            preview.getSurfaceTexture().setDefaultBufferSize(screen.getWidth(),screen.getHeight());
            Surface surface=new Surface(preview.getSurfaceTexture());
            cameras.openCamera(id,new CameraDevice.StateCallback() {
                @Override public void onOpened(CameraDevice d) { main.post(() -> connect(d,surface)); }
                @Override public void onDisconnected(CameraDevice d) { d.close(); }
                @Override public void onError(CameraDevice d,int error) { d.close();fail("error "+error); }
            },background);
        } catch (CameraAccessException|RuntimeException e) {
            if (view!=null) retry(e);
            else fail(e.getMessage());
        }
    }

    /** ARCore and full size photographs use the same camera. */
    private void share(CameraDevice opened) {
        if (thread==null || reader==null || view==null) { opened.close();return; }
        device=opened;
        try {
            SharedCamera shared=ar.getSharedCamera();
            ar.setCameraTextureName(texture);
            CaptureRequest.Builder stream=opened.createCaptureRequest(CameraDevice.TEMPLATE_RECORD);
            List<OutputConfiguration> outputs=new ArrayList<>();
            for (Surface s:shared.getArCoreSurfaces()) { stream.addTarget(s);outputs.add(new OutputConfiguration(s)); }
            outputs.add(new OutputConfiguration(reader.getSurface()));
            opened.createCaptureSession(new SessionConfiguration(SessionConfiguration.SESSION_REGULAR,outputs,background::post,
                shared.createARSessionStateCallback(new CameraCaptureSession.StateCallback() {
                    @Override public void onConfigured(CameraCaptureSession s) {
                        try { s.setRepeatingRequest(stream.build(),watcher,background); }
                        catch (CameraAccessException|IllegalStateException e) { retry(e); }
                    }
                    // ARCore takes over the stream once it runs.
                    @Override public void onActive(CameraCaptureSession s) {
                        main.post(() -> {
                            if (device!=opened || session!=null || view==null) return;
                            try {
                                ar.resume();
                                shared.setCaptureCallback(watcher,background);
                                session=s;
                                view.run(ar);
                            } catch (Exception|LinkageError e) {
                                retry(e);
                            }
                        });
                    }
                    @Override public void onConfigureFailed(CameraCaptureSession s) { retry(new IllegalStateException("configuration")); }
                },background)));
        } catch (CameraAccessException|RuntimeException e) {
            retry(e);
        }
    }

    private void connect(CameraDevice opened,Surface surface) {
        if (thread==null || reader==null) { opened.close();return; }
        device=opened;
        try {
            CaptureRequest.Builder stream=opened.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            stream.addTarget(surface);
            stream.set(CaptureRequest.CONTROL_AF_MODE,CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE);
            opened.createCaptureSession(new SessionConfiguration(SessionConfiguration.SESSION_REGULAR,
                List.of(new OutputConfiguration(surface),new OutputConfiguration(reader.getSurface())),background::post,
                new CameraCaptureSession.StateCallback() {
                    @Override public void onConfigured(CameraCaptureSession s) {
                        try {
                            s.setRepeatingRequest(stream.build(),watcher,background);
                            main.post(() -> { if (device==opened) session=s; });
                        } catch (CameraAccessException|IllegalStateException e) {
                            // The screen has just been closed.
                        }
                    }
                    @Override public void onConfigureFailed(CameraCaptureSession s) { fail("configuration"); }
                }));
        } catch (CameraAccessException|RuntimeException e) {
            fail(e.getMessage());
        }
    }

    private final CameraCaptureSession.CaptureCallback watcher=new CameraCaptureSession.CaptureCallback() {
        @Override public void onCaptureCompleted(CameraCaptureSession s,CaptureRequest r,TotalCaptureResult result) {
            Long time=result.get(CaptureResult.SENSOR_EXPOSURE_TIME);
            if (time!=null) exposure=time/1e9;
            Integer focus=result.get(CaptureResult.CONTROL_AF_STATE);
            focused=focus==null || focus==CaptureResult.CONTROL_AF_STATE_PASSIVE_FOCUSED ||
                focus==CaptureResult.CONTROL_AF_STATE_FOCUSED_LOCKED || focus==CaptureResult.CONTROL_AF_STATE_INACTIVE;
        }
    };

    @Override public void onAccuracyChanged(Sensor sensor,int accuracy) {}
    @Override public void onSensorChanged(SensorEvent e) {
        if (e.sensor.getType()==Sensor.TYPE_GYROSCOPE) {
            double now=Math.sqrt(e.values[0]*e.values[0]+e.values[1]*e.values[1]+e.values[2]*e.values[2]);
            // Rises at once and falls slowly, so a shake is not missed between two events.
            rate=Math.max(now,rate*.85);
            return;
        }
        SensorManager.getRotationMatrixFromVector(rotation,e.values);
        if (view!=null) return;
        guide.turn(rotation);
        decide();
    }

    private void decide() {
        long since=System.currentTimeMillis()-last;
        // The focal length of a phone camera is about 0.75 of the width of its photograph.
        boolean steady=project.table?rate<STILL:reader!=null && (rate+(view==null?0:speed))*exposure*.75*reader.getWidth()<BLUR;
        boolean due=project.table?since>=INTERVAL:since>=PAUSE && (count==0 || guide.fresh()>=STEP);
        if (auto && due && steady && focused) take();
        String key=project.table?(steady?"hint_table":"hint_moved"):auto && due && !steady?"hint_steady":"hint_orbit";
        hint.setText(Text.get(this,"phone_photos",count)+"\n"+Text.get(this,key));
    }

    private void show() {
        automatic.setBackground(Ui.plate(this,auto?Ui.PRIMARY:Ui.CARD,8));
        hint.setText(Text.get(this,"phone_photos",count));
    }

    private void take() {
        if (session==null || saving || reader==null) return;
        try {
            CaptureRequest.Builder still=device.createCaptureRequest(CameraDevice.TEMPLATE_STILL_CAPTURE);
            still.addTarget(reader.getSurface());
            still.set(CaptureRequest.CONTROL_AF_MODE,CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE);
            still.set(CaptureRequest.JPEG_QUALITY,(byte)96);
            // All photographs keep the axes of the sensor; the turn is only written to EXIF.
            still.set(CaptureRequest.JPEG_ORIENTATION,0);
            session.capture(still.build(),new CameraCaptureSession.CaptureCallback() {
                @Override public void onCaptureFailed(CameraCaptureSession s,CaptureRequest r,CaptureFailure f) { main.post(() -> saving=false); }
            },background);
            saving=true;
            last=System.currentTimeMillis();
            guide.shot();
            guide.performHapticFeedback(HapticFeedbackConstants.VIRTUAL_KEY);
        } catch (CameraAccessException|IllegalStateException e) {
            fail(e.getMessage());
        }
    }

    // Camera thread.
    private void store(ImageReader source) {
        File target=new File(project.photos(),"IMG_"+new SimpleDateFormat("yyyyMMdd_HHmmss_SSS",Locale.ROOT).format(new Date())+".jpg");
        File fresh=new File(getCacheDir(),"shot.jpg");
        try (Image image=source.acquireNextImage()) {
            if (image==null) return;
            ByteBuffer data=image.getPlanes()[0].getBuffer();
            byte[] bytes=new byte[data.remaining()];
            data.get(bytes);
            Files.write(fresh.toPath(),bytes);
            describe(fresh,image.getWidth(),image.getHeight());
            Files.move(fresh.toPath(),target.toPath());
            main.post(() -> { ++count;saving=false; });
        } catch (IOException|RuntimeException e) {
            fresh.delete();
            fail(e.getMessage());
        }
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
