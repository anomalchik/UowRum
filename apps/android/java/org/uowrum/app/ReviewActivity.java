package org.uowrum.app;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Intent;
import android.graphics.Bitmap;
import android.graphics.ImageDecoder;
import android.media.ExifInterface;
import android.os.Bundle;
import android.util.LruCache;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.widget.BaseAdapter;
import android.widget.FrameLayout;
import android.widget.GridView;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.TextView;
import java.io.File;
import java.io.IOException;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** Photographs of the project: look at them, remove the bad ones, take more. */
public final class ReviewActivity extends Activity {
    private final ExecutorService loader=Executors.newFixedThreadPool(3);
    private final LruCache<String,Bitmap> small=new LruCache<>(200);
    private Project project;
    private List<File> photos;
    private TextView title;
    private FrameLayout large;
    private ImageView picture;
    private TextView number;
    private int shown;

    private final BaseAdapter adapter=new BaseAdapter() {
        @Override public int getCount() { return photos.size(); }
        @Override public Object getItem(int i) { return photos.get(i); }
        @Override public long getItemId(int i) { return i; }
        @Override public View getView(int i,View old,ViewGroup parent) {
            ImageView v=old==null?new ImageView(ReviewActivity.this):(ImageView)old;
            if (old==null) {
                v.setScaleType(ImageView.ScaleType.CENTER_CROP);
                v.setBackgroundColor(Ui.CARD);
                // The grid measures the first cell before it knows its own width.
                v.setLayoutParams(new GridView.LayoutParams(-1,getResources().getDisplayMetrics().widthPixels*4/9));
            }
            load(photos.get(i),v,300);
            return v;
        }
    };

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        project=Project.find(this,getIntent().getStringExtra("project"));
        if (project==null) { finish();return; }
        photos=project.list();
        FrameLayout root=new FrameLayout(this);
        root.setBackgroundColor(Ui.BACK);
        root.setFitsSystemWindows(true);
        LinearLayout page=Ui.column(this);
        title=Ui.text(this,"",20,Ui.TEXT);
        page.addView(Ui.bar(this,title,true));
        int gap=Ui.px(this,3),edge=Ui.px(this,16);
        GridView grid=new GridView(this);
        grid.setNumColumns(3);
        grid.setHorizontalSpacing(gap);
        grid.setVerticalSpacing(gap);
        grid.setAdapter(adapter);
        grid.setOnItemClickListener((parent,v,i,id) -> open(i));
        page.addView(grid,new LinearLayout.LayoutParams(-1,0,1));
        LinearLayout actions=new LinearLayout(this);
        actions.setPadding(edge,edge,edge,edge);
        LinearLayout.LayoutParams half=new LinearLayout.LayoutParams(0,-2,1),other=new LinearLayout.LayoutParams(0,-2,1);
        other.leftMargin=edge;
        boolean camera=getIntent().getBooleanExtra("camera",false);
        actions.addView(Ui.button(this,Text.get(this,"shoot_more"),camera?Ui.PRIMARY:Ui.CARD,() -> {
            // The camera may be waiting behind this screen.
            if (!camera) startActivity(new Intent(this,CaptureActivity.class).putExtra("project",project.id));
            finish();
        }),half);
        if (!camera) actions.addView(Ui.button(this,Text.get(this,"ready"),Ui.PRIMARY,this::finish),other);
        page.addView(actions);
        root.addView(page);

        large=new FrameLayout(this);
        large.setBackgroundColor(0xff000000);
        large.setVisibility(View.GONE);
        picture=new ImageView(this);
        picture.setScaleType(ImageView.ScaleType.FIT_CENTER);
        large.addView(picture,new FrameLayout.LayoutParams(-1,-1));
        // The left and the right half of the picture go through the series.
        picture.setOnTouchListener((v,e) -> {
            if (e.getAction()==android.view.MotionEvent.ACTION_UP) {
                v.performClick();
                open(shown+(e.getX()<v.getWidth()/2f?-1:1));
            }
            return true;
        });
        number=Ui.text(this,"",16,Ui.TEXT);
        number.setShadowLayer(6,0,0,0xff000000);
        LinearLayout bar=new LinearLayout(this);
        bar.setGravity(Gravity.CENTER_VERTICAL);
        int side=Ui.px(this,48);
        bar.addView(Ui.icon(this,R.drawable.back,Text.get(this,"close"),this::close),new LinearLayout.LayoutParams(side,side));
        bar.addView(number,new LinearLayout.LayoutParams(0,-2,1));
        bar.addView(Ui.icon(this,R.drawable.trash,Text.get(this,"remove"),this::remove),new LinearLayout.LayoutParams(side,side));
        large.addView(bar,new FrameLayout.LayoutParams(-1,-2,Gravity.TOP));
        root.addView(large);
        setContentView(root);
        refresh();
    }

    private void refresh() {
        title.setText(Text.get(this,"phone_photos",photos.size()));
        adapter.notifyDataSetChanged();
    }

    private void open(int i) {
        if (i<0 || i>=photos.size()) return;
        shown=i;
        String light=exposure(photos.get(i));
        number.setText(i+1+" / "+photos.size()+(light.isEmpty()?"":"   ·   "+light));
        picture.setImageDrawable(null);
        large.setVisibility(View.VISIBLE);
        load(photos.get(i),picture,1600);
    }
    private static String exposure(File photo) {
        try {
            ExifInterface exif=new ExifInterface(photo);
            return Ui.exposure(exif.getAttributeDouble(ExifInterface.TAG_EXPOSURE_TIME,0),exif.getAttributeInt(ExifInterface.TAG_ISO_SPEED_RATINGS,0));
        } catch (IOException e) {
            return "";
        }
    }
    private void close() { large.setVisibility(View.GONE); }
    @Override public void onBackPressed() {
        if (large.getVisibility()==View.VISIBLE) close();
        else super.onBackPressed();
    }

    private void remove() {
        File file=photos.get(shown);
        new AlertDialog.Builder(this).setMessage(Text.get(this,"delete_photo"))
            .setNegativeButton(Text.get(this,"cancel"),null)
            .setPositiveButton(Text.get(this,"remove"),(d,w) -> {
                if (Core.busy() && Core.current(project.work().getPath())) return;
                String name=file.getName();
                new File(file.getParentFile(),name.substring(0,name.lastIndexOf('.'))+"_msk.png").delete();
                file.delete();
                photos=project.list();
                refresh();
                if (photos.isEmpty()) close();
                else open(Math.min(shown,photos.size()-1));
            }).show();
    }

    /** side: the least size of the picture in pixels. */
    private void load(File file,ImageView v,int side) {
        String key=side+file.getName();
        v.setTag(key);
        Bitmap ready=small.get(key);
        if (ready!=null) { v.setImageBitmap(ready);return; }
        v.setImageDrawable(null);
        loader.execute(() -> {
            if (!key.equals(v.getTag())) return;
            try {
                Bitmap b=ImageDecoder.decodeBitmap(ImageDecoder.createSource(file),(decoder,info,source) ->
                    decoder.setTargetSampleSize(Math.max(1,Math.min(info.getSize().getWidth(),info.getSize().getHeight())/side)));
                runOnUiThread(() -> {
                    if (side<1000) small.put(key,b);
                    if (key.equals(v.getTag())) v.setImageBitmap(b);
                });
            } catch (IOException e) {
                android.util.Log.w("UowRum",file.getName(),e);
            }
        });
    }

    @Override protected void onDestroy() { loader.shutdownNow();super.onDestroy(); }
}
