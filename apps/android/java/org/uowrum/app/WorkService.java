package org.uowrum.app;

import android.app.Notification;
import android.app.NotificationChannel;
import android.app.NotificationManager;
import android.app.PendingIntent;
import android.app.Service;
import android.content.ContentValues;
import android.content.Context;
import android.content.Intent;
import android.content.pm.ServiceInfo;
import android.net.Uri;
import android.os.Environment;
import android.os.Handler;
import android.os.IBinder;
import android.os.Looper;
import android.os.PowerManager;
import android.provider.MediaStore;
import android.util.Log;
import java.io.File;
import java.io.OutputStream;
import java.nio.file.Files;

/** Keeps the calculation alive while the screen is off or another application is open. */
public final class WorkService extends Service {
    private static final String CHANNEL="progress";
    private final Handler handler=new Handler(Looper.getMainLooper());
    private PowerManager.WakeLock lock;
    private Project project;

    static void start(Context c,Project p,boolean fresh) {
        c.startForegroundService(new Intent(c,WorkService.class).putExtra("project",p.id).putExtra("fresh",fresh));
    }
    static void mask(Context c,Project p,boolean neural) {
        c.startForegroundService(new Intent(c,WorkService.class).putExtra("project",p.id).putExtra("masks",neural?1:2));
    }

    @Override public int onStartCommand(Intent intent,int flags,int id) {
        getSystemService(NotificationManager.class).createNotificationChannel(
            new NotificationChannel(CHANNEL,Text.get(this,"processing"),NotificationManager.IMPORTANCE_LOW));
        Core.models(new File(getFilesDir(),"models").getPath());
        if (lock==null) project=Project.find(this,intent.getStringExtra("project"));
        startForeground(1,notification(),ServiceInfo.FOREGROUND_SERVICE_TYPE_SPECIAL_USE);
        if (lock==null) {
            if (project==null) { stopSelf();return START_NOT_STICKY; }
            lock=getSystemService(PowerManager.class).newWakeLock(PowerManager.PARTIAL_WAKE_LOCK,"uowrum:work");
            lock.acquire();
            int masks=intent.getIntExtra("masks",0);
            if (masks>0) Core.mask(project.photos().getPath(),project.work().getPath(),getCacheDir().getPath(),project.mode,project.excluded.toArray(new String[0]),masks==1,project.masks().getPath());
            else Core.start(project.photos().getPath(),project.work().getPath(),getCacheDir().getPath(),intent.getBooleanExtra("fresh",false),project.mode,project.excluded.toArray(new String[0]));
            handler.post(this::watch);
        }
        return START_NOT_STICKY;
    }

    private Notification notification() {
        int stage=Core.stage();
        String text=stage==Core.READY?Text.get(this,"ready"):stage==Core.FAILED?Text.get(this,"phone_failed",Core.error()):
            stage==Core.MASKS?Text.get(this,"masks_percent",Core.percent()):stage==Core.IDLE?Text.get(this,"processing"):Text.get(this,"stage_percent",Text.stage(this,stage),Core.percent());
        return new Notification.Builder(this,CHANNEL).setSmallIcon(R.drawable.cube).setContentTitle("UowRum").setContentText(text)
            .setOnlyAlertOnce(true).setContentIntent(PendingIntent.getActivity(this,0,new Intent(this,ProjectActivity.class).putExtra("project",project==null?"":project.id),
                PendingIntent.FLAG_IMMUTABLE|PendingIntent.FLAG_UPDATE_CURRENT)).build();
    }

    private void watch() {
        getSystemService(NotificationManager.class).notify(1,notification());
        if (Core.busy()) {
            handler.postDelayed(this::watch,1000);
            return;
        }
        new Thread(() -> {
            if (Core.stage()==Core.READY) export();
            handler.post(() -> {
                stopForeground(STOP_FOREGROUND_DETACH);
                stopSelf();
            });
        }).start();
    }

    private void export() {
        ContentValues values=new ContentValues();
        values.put(MediaStore.Downloads.DISPLAY_NAME,project.name.replaceAll("[^\\p{L}\\p{N}]+","-")+"-"+System.currentTimeMillis()/1000+".glb");
        values.put(MediaStore.Downloads.MIME_TYPE,"model/gltf-binary");
        values.put(MediaStore.Downloads.RELATIVE_PATH,Environment.DIRECTORY_DOWNLOADS+"/UowRum");
        try {
            Uri target=getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI,values);
            try (OutputStream out=getContentResolver().openOutputStream(target)) {
                Files.copy(new File(project.work(),"export/model.glb").toPath(),out);
            }
        } catch (Exception e) {
            Log.e("UowRum","Cannot copy the model to Downloads",e);
        }
    }

    @Override public void onDestroy() {
        if (lock!=null) lock.release();
        super.onDestroy();
    }

    @Override public IBinder onBind(Intent intent) { return null; }
}
