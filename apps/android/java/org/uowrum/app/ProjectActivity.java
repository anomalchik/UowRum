package org.uowrum.app;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.ClipData;
import android.content.Context;
import android.content.Intent;
import android.database.Cursor;
import android.net.Uri;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.Process;
import android.provider.OpenableColumns;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.PopupMenu;
import android.widget.TextView;
import android.widget.Toast;
import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.file.Files;
import java.nio.file.StandardCopyOption;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.json.JSONException;
import org.json.JSONObject;

/** One project: where to take photographs from, then the model with the list of stages above it. */
public final class ProjectActivity extends Activity {
    private static final int IMPORT=1,NETWORK=2;
    private final Handler handler=new Handler(Looper.getMainLooper());
    private Project project;
    private ModelView model;
    private TextView title,text,button;
    private LinearLayout sources;
    private int shown=-1,percent=-1;
    private long processor;
    private boolean blink;
    private volatile String copying;
    private volatile boolean packing;
    private boolean masking; // new masks are to be shown
    private volatile File packed; // waits until the screen is visible
    private ImageView share;

    static void open(Context c,Project p) { c.startActivity(new Intent(c,ProjectActivity.class).putExtra("project",p.id)); }

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        project=Project.find(this,getIntent().getStringExtra("project"));
        if (project==null) { finish();return; }
        Core.models(new File(getFilesDir(),"models").getPath());
        FrameLayout root=new FrameLayout(this);
        root.setBackgroundColor(Ui.BACK);
        root.setFitsSystemWindows(true);
        model=new ModelView(this);
        root.addView(model);
        int gap=Ui.px(this,16);
        LinearLayout page=Ui.column(this);
        title=Ui.text(this,project.name,20,Ui.TEXT);
        LinearLayout bar=Ui.bar(this,title,true);
        ImageView more=Ui.icon(this,R.drawable.more,Text.get(this,"settings"),() -> {});
        more.setOnClickListener(this::menu);
        share=Ui.icon(this,R.drawable.share,Text.get(this,"share"),this::share);
        bar.addView(share,new LinearLayout.LayoutParams(Ui.px(this,48),Ui.px(this,48)));
        bar.addView(more,new LinearLayout.LayoutParams(Ui.px(this,48),Ui.px(this,48)));
        page.addView(bar);
        text=Ui.text(this,"",15,Ui.TEXT);
        text.setShadowLayer(6,0,0,0xff000000);
        text.setPadding(Ui.px(this,20),0,gap,0);
        page.addView(text);
        sources=Ui.column(this);
        sources.setPadding(gap,0,gap,0);
        sources.addView(Ui.tile(this,R.drawable.photo,Text.get(this,"import_photos"),Text.get(this,"import_photos_hint"),this::pick),Ui.below(this,12));
        sources.addView(Ui.tile(this,R.drawable.camera,Text.get(this,"shoot"),
            Text.get(this,project.scene?"shoot_scene_hint":project.table?"shoot_table_hint":"shoot_hint"),this::shoot),Ui.below(this,12));
        page.addView(sources);
        root.addView(page,new FrameLayout.LayoutParams(-1,-2,Gravity.TOP));
        button=Ui.button(this,"",Ui.PRIMARY,this::act);
        FrameLayout.LayoutParams place=new FrameLayout.LayoutParams(-2,-2,Gravity.BOTTOM|Gravity.CENTER_HORIZONTAL);
        place.bottomMargin=gap;
        root.addView(button,place);
        setContentView(root);
    }

    private String work() { return project.work().getPath(); }
    /** The calculation of this very project is running. */
    private boolean working() { return Core.busy() && Core.current(work()); }

    private void act() {
        // The core has no cancellation points inside a stage. Finished stages stay on disk.
        if (working()) { finishAndRemoveTask();Process.killProcess(Process.myPid()); }
        else if (Core.busy()) say(Text.get(this,"phone_busy"));
        else WorkService.start(this,project,finished()==Core.STAGES);
    }

    private void share() {
        if (copying!=null) return;
        if (working()) { say(Text.get(this,"share_busy"));return; }
        Project now=Project.find(this,project.id);
        if (now==null) return;
        copying="";
        packing=true;
        new Thread(() -> {
            try {
                packed=now.pack(this);
            } catch (RuntimeException e) {
                runOnUiThread(() -> say(Text.get(this,"err_share",e.getMessage())));
            }
            packing=false;
            copying=null;
        },"pack").start();
    }

    private void menu(View anchor) {
        PopupMenu menu=new PopupMenu(this,anchor);
        boolean free=!working() && copying==null;
        // An empty project has the same choices as large tiles.
        if (free && sources.getVisibility()!=View.VISIBLE) {
            menu.getMenu().add(Text.get(this,"import_photos")).setOnMenuItemClickListener(i -> { pick();return true; });
            menu.getMenu().add(Text.get(this,"shoot")).setOnMenuItemClickListener(i -> { shoot();return true; });
        }
        if (copying==null && !project.list().isEmpty()) menu.getMenu().add(Text.get(this,"view_photos")).setOnMenuItemClickListener(i -> {
            startActivity(new Intent(this,ReviewActivity.class).putExtra("project",project.id));
            return true;
        });
        if (!project.list().isEmpty()) menu.getMenu().add(Text.get(this,"parameters")).setOnMenuItemClickListener(i -> {
            startActivity(new Intent(this,ParametersActivity.class).putExtra("project",project.id));
            return true;
        });
        if (free && !Core.busy() && project.list().size()>2) {
            menu.getMenu().add(Text.get(this,"create_masks")).setOnMenuItemClickListener(i -> { masks();return true; });
            if (project.masked()) menu.getMenu().add(Text.get(this,"remove_masks")).setOnMenuItemClickListener(i -> {
                new AlertDialog.Builder(this).setMessage(Text.get(this,"remove_masks_hint")).setNegativeButton(Text.get(this,"cancel"),null)
                    .setPositiveButton(Text.get(this,"remove"),(d,w) -> { if (!working()) for (File f:project.list()) project.maskOf(f).delete(); }).show();
                return true;
            });
        }
        menu.getMenu().add(Text.get(this,"rename")).setOnMenuItemClickListener(i -> { rename();return true; });
        if (free) menu.getMenu().add(Text.get(this,"remove")).setOnMenuItemClickListener(i -> { remove();return true; });
        menu.show();
    }

    /** Only a turntable has a still background to subtract. */
    private void masks() {
        if (!project.table) { network();return; }
        new AlertDialog.Builder(this).setTitle(Text.get(this,"mask_method"))
            .setItems(new String[]{Text.get(this,"subtract_background"),Text.get(this,"neural_network")},(d,i) -> {
                if (i==0) startMasks(false);
                else network();
            }).show();
    }
    private void startMasks(boolean neural) {
        Project now=Project.find(this,project.id);
        if (now==null || Core.busy()) return;
        masking=true;
        WorkService.mask(this,now,neural);
    }
    private void network() {
        JSONObject about;
        try { about=new JSONObject(Core.network()); } catch (JSONException e) { throw new IllegalStateException(e); }
        if (about.optBoolean("ready")) { startMasks(true);return; }
        new AlertDialog.Builder(this).setTitle(Text.get(this,"network_file")).setMessage(Text.get(this,"network_needed",about.optLong("size")/1000000))
            .setNegativeButton(Text.get(this,"cancel"),null)
            .setNeutralButton(Text.get(this,"choose_file"),(d,w) ->
                startActivityForResult(new Intent(Intent.ACTION_OPEN_DOCUMENT).addCategory(Intent.CATEGORY_OPENABLE).setType("*/*"),NETWORK))
            .setPositiveButton(Text.get(this,"download"),(d,w) -> fetch(about.optLong("size"),() -> {
                HttpURLConnection link=(HttpURLConnection)new URL(about.optString("url")).openConnection();
                link.setConnectTimeout(15000);
                link.setReadTimeout(30000);
                if (link.getResponseCode()!=200) throw new IOException("HTTP "+link.getResponseCode());
                return link.getInputStream();
            })).show();
    }
    private interface Source { InputStream open() throws IOException; }
    /** Brings the network from anywhere; the core checks it. */
    private void fetch(long size,Source source) {
        if (copying!=null) return;
        copying=Text.get(this,"downloading",0);
        new Thread(() -> {
            File file=new File(getCacheDir(),"network.tmp");
            String problem=null;
            try (InputStream in=source.open();OutputStream out=Files.newOutputStream(file.toPath())) {
                byte[] part=new byte[1<<16];
                long got=0;
                for (int n;(n=in.read(part))>0 && got<=size;) {
                    out.write(part,0,n);
                    got+=n;
                    copying=Text.get(this,"downloading",Math.min(100,100*got/size));
                }
            } catch (IOException|RuntimeException e) {
                problem=Text.get(this,"err_download",e.getMessage());
            }
            if (problem==null) try {
                Core.install(file.getPath(),Text.language(this));
            } catch (RuntimeException e) {
                problem=e.getMessage();
            }
            file.delete();
            copying=null;
            String message=problem;
            runOnUiThread(() -> {
                if (message!=null) say(message);
                else { say(Text.get(this,"model_installed"));startMasks(true); }
            });
        },"network").start();
    }

    private void rename() {
        EditText field=new EditText(this);
        field.setText(project.name);
        field.setSingleLine();
        field.selectAll();
        new AlertDialog.Builder(this).setTitle(Text.get(this,"rename")).setView(field)
            .setNegativeButton(Text.get(this,"cancel"),null)
            .setPositiveButton(Text.get(this,"save"),(d,w) -> {
                String name=field.getText().toString().trim();
                if (name.isEmpty()) return;
                project.name=name;
                // The screen of the photographs may have changed the rest of the description.
                Project now=Project.find(this,project.id);
                if (now!=null) { project.excluded.clear();project.excluded.addAll(now.excluded); }
                project.save();
                title.setText(name);
            }).show();
    }

    private void remove() {
        new AlertDialog.Builder(this).setMessage(Text.get(this,"delete_project",project.name))
            .setNegativeButton(Text.get(this,"cancel"),null)
            .setPositiveButton(Text.get(this,"remove"),(d,w) -> {
                if (working()) return;
                new Thread(project::delete).start();
                finish();
            }).show();
    }

    private void shoot() { startActivity(new Intent(this,CaptureActivity.class).putExtra("project",project.id)); }

    private void pick() {
        // Unlike the photo picker, documents keep their names.
        Intent intent=new Intent(Intent.ACTION_OPEN_DOCUMENT).addCategory(Intent.CATEGORY_OPENABLE).setType("image/*")
            .putExtra(Intent.EXTRA_MIME_TYPES,new String[]{"image/jpeg","image/png"}).putExtra(Intent.EXTRA_ALLOW_MULTIPLE,true);
        startActivityForResult(intent,IMPORT);
    }

    @Override protected void onActivityResult(int request,int result,Intent data) {
        super.onActivityResult(request,result,data);
        if (request==NETWORK && result==RESULT_OK && data!=null && data.getData()!=null) {
            long size;
            try { size=new JSONObject(Core.network()).getLong("size"); } catch (JSONException e) { throw new IllegalStateException(e); }
            fetch(size,() -> getContentResolver().openInputStream(data.getData()));
            return;
        }
        if (request!=IMPORT || result!=RESULT_OK || data==null || copying!=null) return;
        List<Uri> files=new ArrayList<>();
        ClipData many=data.getClipData();
        if (many!=null) for (int i=0;i<many.getItemCount();++i) files.add(many.getItemAt(i).getUri());
        else if (data.getData()!=null) files.add(data.getData());
        copying=Text.get(this,"copying",0,files.size());
        new Thread(() -> {
            try {
                for (int i=0;i<files.size();++i) {
                    copy(files.get(i));
                    copying=Text.get(this,"copying",i+1,files.size());
                }
            } catch (IOException|RuntimeException e) {
                runOnUiThread(() -> say(Text.get(this,"err_copy",e.getMessage())));
            }
            copying=null;
        }).start();
    }

    private void copy(Uri source) throws IOException {
        String name=null;
        long size=-1;
        try (Cursor c=getContentResolver().query(source,new String[]{OpenableColumns.DISPLAY_NAME,OpenableColumns.SIZE},null,null,null)) {
            if (c!=null && c.moveToFirst()) { name=c.getString(0);size=c.isNull(1)?-1:c.getLong(1); }
        }
        if (name==null) throw new IOException(source.toString());
        name=name.replaceAll("[/\\\\:|]","_");
        // Masks are made by the program itself.
        if (Project.isMask(name)) return;
        if (!name.toLowerCase(Locale.ROOT).matches(".*\\.(jpe?g|png)")) name+="image/png".equals(getContentResolver().getType(source))?".png":".jpg";
        File target=new File(project.photos(),name);
        // The same photograph chosen again is skipped, another one with the same name stays beside.
        int dot=name.lastIndexOf('.');
        for (int k=2;target.exists();++k) {
            if (target.length()==size) return;
            target=new File(project.photos(),name.substring(0,dot)+"-"+k+name.substring(dot));
        }
        File fresh=new File(project.photos(),"import.tmp");
        try (InputStream in=getContentResolver().openInputStream(source)) {
            if (in==null) throw new IOException(name);
            Files.copy(in,fresh.toPath(),StandardCopyOption.REPLACE_EXISTING);
            Files.move(fresh.toPath(),target.toPath(),StandardCopyOption.REPLACE_EXISTING);
        } finally {
            fresh.delete();
        }
    }

    private void say(String message) { Toast.makeText(this,message,Toast.LENGTH_LONG).show(); }

    private int finished() {
        int count=Core.seconds(work()).length;
        return working() && Core.stage()!=Core.MASKS?count-1:count;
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
        if (masking && Core.stage()!=Core.MASKS) {
            if (Core.stage()==Core.FAILED) { masking=false;say(Text.get(this,"masks_failed",Core.error())); }
            else if (project.masks().isDirectory()) {
                masking=false;
                startActivity(new Intent(this,ReviewActivity.class).putExtra("project",project.id).putExtra("masks",true));
            }
        }
        boolean working=working();
        int[] seconds=Core.seconds(work());
        int photos=project.list().size(),done=finished();
        StringBuilder list=new StringBuilder();
        if (packing) list.append(Text.get(this,"packing",Core.packed()));
        else if (copying!=null) list.append(copying);
        else if (working && Core.stage()==Core.MASKS) list.append(Text.get(this,"masks_percent",Core.percent()));
        else if (photos>0) list.append(Text.get(this,"phone_photos",photos));
        for (int i=0;i<seconds.length;++i) {
            list.append('\n').append(i<done?"✓ ":mark());
            list.append(i<done?Text.stage(this,i+1):Text.get(this,"stage_percent",Text.stage(this,i+1),Core.percent()));
            list.append("   ").append(time(seconds[i]));
        }
        if (Core.stage()==Core.FAILED && Core.current(work())) list.append('\n').append(Text.get(this,"phone_failed",Core.error()));
        if (done==Core.STAGES) {
            int total=0;
            for (int s:seconds) total+=s;
            list.append('\n').append(Text.get(this,"ready")).append("   ").append(time(total));
        }
        text.setText(list);
        share.setVisibility(photos>0?View.VISIBLE:View.GONE);
        if (packed!=null) {
            File file=packed;
            packed=null;
            startActivity(ShareProvider.send(this,file));
        }
        sources.setVisibility(photos==0 && copying==null && done==0?View.VISIBLE:View.GONE);
        button.setText(Text.get(this,working?"stop":done==Core.STAGES?"phone_rebuild":done>0?"phone_continue":"phone_build"));
        button.setVisibility(working || (photos>1 && copying==null)?View.VISIBLE:View.GONE);
        if (working || packing) getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        else getWindow().clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        if (done!=shown) {
            shown=done;
            model.load(work());
        }
        handler.postDelayed(this::refresh,500);
    }

    @Override protected void onResume() { super.onResume();if (model!=null) { model.onResume();refresh(); } }
    @Override protected void onPause() { handler.removeCallbacksAndMessages(null);if (model!=null) model.onPause();super.onPause(); }
}
