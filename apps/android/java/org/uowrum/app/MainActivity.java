package org.uowrum.app;

import android.Manifest;
import android.app.Activity;
import android.content.Intent;
import android.content.pm.PackageInfo;
import android.content.pm.PackageManager;
import android.graphics.Bitmap;
import android.graphics.ImageDecoder;
import android.graphics.Outline;
import android.os.Bundle;
import android.view.Gravity;
import android.view.View;
import android.view.ViewOutlineProvider;
import android.widget.FrameLayout;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import java.io.File;
import java.io.IOException;
import java.text.DateFormat;
import java.util.Date;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** The list of projects. */
public final class MainActivity extends Activity {
    private final ExecutorService loader=Executors.newSingleThreadExecutor();
    private LinearLayout list;

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        Project.adopt(this);
        FrameLayout root=new FrameLayout(this);
        root.setBackgroundColor(Ui.BACK);
        root.setFitsSystemWindows(true);
        LinearLayout page=Ui.column(this);
        LinearLayout bar=Ui.bar(this,Ui.text(this,"UowRum",20,Ui.TEXT),false);
        try {
            // Builds of one version differ only by the time of installation.
            PackageInfo info=getPackageManager().getPackageInfo(getPackageName(),0);
            TextView version=Ui.text(this,info.versionName+"   ·   "+DateFormat.getDateTimeInstance(DateFormat.SHORT,DateFormat.SHORT).format(new Date(info.lastUpdateTime)),13,Ui.DIM);
            version.setPadding(0,0,Ui.px(this,12),0);
            bar.addView(version);
        } catch (PackageManager.NameNotFoundException e) {
            throw new IllegalStateException(e);
        }
        page.addView(bar);
        ScrollView scroll=new ScrollView(this);
        list=Ui.column(this);
        int gap=Ui.px(this,16);
        // The last card must not hide under the button.
        list.setPadding(gap,0,gap,Ui.px(this,96));
        scroll.addView(list);
        page.addView(scroll,new LinearLayout.LayoutParams(-1,0,1));
        root.addView(page);
        ImageView add=Ui.icon(this,R.drawable.plus,Text.get(this,"new_project"),
            () -> startActivity(new Intent(this,ModeActivity.class)));
        add.setBackground(Ui.plate(this,Ui.PRIMARY,16));
        add.setElevation(Ui.px(this,6));
        FrameLayout.LayoutParams place=new FrameLayout.LayoutParams(Ui.px(this,60),Ui.px(this,60),Gravity.BOTTOM|Gravity.END);
        place.setMargins(0,0,gap,gap);
        root.addView(add,place);
        setContentView(root);
        requestPermissions(new String[]{Manifest.permission.POST_NOTIFICATIONS},1);
        command(getIntent());
    }

    @Override protected void onNewIntent(Intent intent) { super.onNewIntent(intent);command(intent); }

    // adb shell am start -n org.uowrum.app/.MainActivity --ez start true [--ez fresh true] [--es project ID]
    private void command(Intent intent) {
        if (!intent.getBooleanExtra("start",false)) return;
        intent.removeExtra("start");
        Project p=Project.find(this,intent.getStringExtra("project"));
        List<Project> all=Project.all(this);
        if (p==null && !all.isEmpty()) p=all.get(0);
        if (p==null) return;
        if (!Core.busy()) WorkService.start(this,p,intent.getBooleanExtra("fresh",false));
        ProjectActivity.open(this,p);
    }

    @Override protected void onResume() {
        super.onResume();
        list.removeAllViews();
        List<Project> projects=Project.all(this);
        if (projects.isEmpty()) {
            TextView empty=Ui.text(this,Text.get(this,"no_projects"),16,Ui.DIM);
            empty.setGravity(Gravity.CENTER);
            list.addView(empty,Ui.below(this,160));
        }
        for (Project p:projects) list.addView(card(p),Ui.below(this,12));
    }

    private View card(Project p) {
        List<File> photos=p.list();
        String work=p.work().getPath();
        int done=Core.seconds(work).length;
        String state=Core.busy() && Core.current(work)?Text.get(this,"processing"):
            done==Core.STAGES?Text.get(this,"ready"):done>0?Text.stage(this,done):Text.get(this,"not_built");
        View card=Ui.tile(this,p.table?R.drawable.scan_table:R.drawable.scan_object,p.name,
            Text.get(this,"phone_photos",photos.size())+"   ·   "+state,() -> ProjectActivity.open(this,p));
        if (!photos.isEmpty()) {
            ImageView picture=(ImageView)((LinearLayout)card).getChildAt(0);
            loader.execute(() -> {
                try {
                    Bitmap small=ImageDecoder.decodeBitmap(ImageDecoder.createSource(photos.get(0)),(decoder,info,source) ->
                        decoder.setTargetSampleSize(Math.max(1,Math.min(info.getSize().getWidth(),info.getSize().getHeight())/300)));
                    runOnUiThread(() -> {
                        picture.setScaleType(ImageView.ScaleType.CENTER_CROP);
                        picture.setImageBitmap(small);
                        picture.setClipToOutline(true);
                        picture.setOutlineProvider(new ViewOutlineProvider() {
                            @Override public void getOutline(View v,Outline o) { o.setRoundRect(0,0,v.getWidth(),v.getHeight(),Ui.px(v.getContext(),6)); }
                        });
                    });
                } catch (IOException e) {
                    // A damaged photograph is reported by the calculation; here the picture of the mode stays.
                }
            });
        }
        return card;
    }

    @Override protected void onDestroy() { loader.shutdownNow();super.onDestroy(); }
}
