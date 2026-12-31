package org.uowrum.app;

import android.Manifest;
import android.app.Activity;
import android.content.Intent;
import android.graphics.Color;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.Process;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.TextView;
import java.util.Locale;

/** The model on the whole screen with the list of stages above it. */
public final class MainActivity extends Activity {
    private final Handler handler=new Handler(Looper.getMainLooper());
    private ModelView model;
    private TextView text;
    private Button button;
    private int shown=-1,percent=-1;
    private long processor;
    private boolean blink;

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        FrameLayout root=new FrameLayout(this);
        model=new ModelView(this);
        root.addView(model);
        int gap=Math.round(16*getResources().getDisplayMetrics().density);
        text=new TextView(this);
        text.setTextColor(Color.WHITE);
        text.setTextSize(16);
        text.setShadowLayer(6,0,0,Color.BLACK);
        text.setPadding(gap,gap,gap,gap);
        root.addView(text,new FrameLayout.LayoutParams(-1,-2,Gravity.TOP));
        button=new Button(this);
        FrameLayout.LayoutParams place=new FrameLayout.LayoutParams(-2,-2,Gravity.BOTTOM|Gravity.CENTER_HORIZONTAL);
        place.bottomMargin=gap;
        root.addView(button,place);
        root.setFitsSystemWindows(true);
        button.setOnClickListener(v -> {
            // The core has no cancellation points inside a stage. Finished stages stay on disk.
            if (Core.busy()) { finishAndRemoveTask();Process.killProcess(Process.myPid()); }
            else WorkService.start(this,finished()==Core.STAGES);
        });
        setContentView(root);
        requestPermissions(new String[]{Manifest.permission.POST_NOTIFICATIONS},1);
        command(getIntent());
    }

    @Override protected void onNewIntent(Intent intent) { super.onNewIntent(intent);command(intent); }

    // adb shell am start -n org.uowrum.app/.MainActivity --ez start true [--ez fresh true]
    private void command(Intent intent) {
        if (intent.getBooleanExtra("start",false) && !Core.busy()) WorkService.start(this,intent.getBooleanExtra("fresh",false));
        intent.removeExtra("start");
    }

    private int finished() {
        int count=Core.seconds(WorkService.work(this).getPath()).length;
        return Core.busy()?count-1:count;
    }
    private static String time(int seconds) { return String.format(Locale.ROOT,"%d:%02d",seconds/60,seconds%60); }

    // Some steps cannot tell their progress. The mark blinks only while the calculation really works.
    private String mark() {
        long time=Process.getElapsedCpuTime();
        if (time-processor>300 || percent!=Core.percent()) blink=!blink;
        processor=time;percent=Core.percent();
        return blink?"▶ ":"▷ ";
    }

    private void refresh() {
        int[] seconds=Core.seconds(WorkService.work(this).getPath());
        String[] files=WorkService.photos(this).list((folder,name) -> !name.toLowerCase(java.util.Locale.ROOT).endsWith("_msk.png"));
        int photos=files==null?0:files.length,done=finished();
        StringBuilder list=new StringBuilder(photos>0?Text.get(this,"phone_photos",photos):
            Text.get(this,"phone_empty",WorkService.photos(this)));
        for (int i=0;i<seconds.length;++i) {
            list.append('\n').append(i<done?"✓ ":mark());
            list.append(i<done?Text.stage(this,i+1):Text.get(this,"stage_percent",Text.stage(this,i+1),Core.percent()));
            list.append("   ").append(time(seconds[i]));
        }
        if (Core.stage()==Core.FAILED) list.append('\n').append(Text.get(this,"phone_failed",Core.error()));
        if (done==Core.STAGES) {
            int total=0;
            for (int s:seconds) total+=s;
            list.append('\n').append(Text.get(this,"ready")).append("   ").append(time(total));
        }
        text.setText(list);
        button.setText(Text.get(this,Core.busy()?"stop":done==Core.STAGES?"phone_rebuild":done>0?"phone_continue":"phone_build"));
        button.setVisibility(Core.busy() || photos>1?View.VISIBLE:View.GONE);
        if (Core.busy()) getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        else getWindow().clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        if (done!=shown) {
            shown=done;
            model.load(WorkService.work(this).getPath());
        }
        handler.postDelayed(this::refresh,500);
    }

    @Override protected void onResume() { super.onResume();model.onResume();refresh(); }
    @Override protected void onPause() { handler.removeCallbacksAndMessages(null);model.onPause();super.onPause(); }
}
