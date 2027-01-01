package org.uowrum.app;

import android.app.Activity;
import android.app.AlertDialog;
import android.graphics.Bitmap;
import android.graphics.ImageDecoder;
import android.media.ExifInterface;
import android.os.Bundle;
import android.util.LruCache;
import android.view.Gravity;
import android.view.HapticFeedbackConstants;
import android.view.MotionEvent;
import android.view.View;
import android.view.ViewConfiguration;
import android.view.ViewGroup;
import android.widget.BaseAdapter;
import android.widget.FrameLayout;
import android.widget.GridView;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.TextView;
import android.widget.Toast;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** Photographs of the project: look at them, remove the bad ones. A long press starts a choice of several, moving on without lifting the finger extends it. */
public final class ReviewActivity extends Activity {
    private final ExecutorService loader=Executors.newFixedThreadPool(3);
    private final LruCache<String,Bitmap> small=new LruCache<>(200);
    private Project project;
    private List<File> photos;
    private final Set<File> chosen=new HashSet<>();
    private final Set<String> broken=new HashSet<>();
    private Map<String,Integer> poses=new HashMap<>();
    private Badge sign;
    private TextView title;
    private ImageView leave,ready,all,trash,cover;
    private boolean fresh,covered; // new masks wait for a decision; masks are shown
    private FrameLayout large;
    private ImageView picture;
    private TextView number;
    private int shown;

    private final BaseAdapter adapter=new BaseAdapter() {
        @Override public int getCount() { return photos.size(); }
        @Override public Object getItem(int i) { return photos.get(i); }
        @Override public long getItemId(int i) { return i; }
        @Override public View getView(int i,View old,ViewGroup parent) {
            Cell cell=old==null?new Cell():(Cell)old;
            load(photos.get(i),cell.image,300);
            cell.choose(!chosen.isEmpty(),chosen.contains(photos.get(i)));
            describe(cell.badge,photos.get(i));
            cell.image.setAlpha(project.excluded.contains(photos.get(i).getName())?.48f:1);
            cell.badge.setOnClickListener(v -> { if (chosen.isEmpty()) use(photos.get(i));else toggle(i); });
            return cell;
        }
    };

    private final class Cell extends FrameLayout {
        final ImageView image=new ImageView(ReviewActivity.this),mark=new ImageView(ReviewActivity.this);
        final Badge badge=new Badge(ReviewActivity.this);
        Cell() {
            super(ReviewActivity.this);
            image.setScaleType(ImageView.ScaleType.CENTER_CROP);
            image.setBackgroundColor(Ui.CARD);
            addView(image,new LayoutParams(-1,-1));
            int size=Ui.px(getContext(),24),gap=Ui.px(getContext(),6),thin=Ui.px(getContext(),4);
            mark.setPadding(thin,thin,thin,thin);
            LayoutParams p=new LayoutParams(size,size,Gravity.TOP|Gravity.END);
            p.setMargins(gap,gap,gap,gap);
            addView(mark,p);
            // The place for a finger is larger than the plate.
            int air=Ui.px(getContext(),10);
            badge.setPadding(air,air,gap,gap);
            addView(badge,new LayoutParams(Ui.px(getContext(),46)+air+gap,Ui.px(getContext(),24)+air+gap,Gravity.BOTTOM|Gravity.END));
            // The grid measures the first cell before it knows its own width.
            setLayoutParams(new GridView.LayoutParams(-1,getResources().getDisplayMetrics().widthPixels*4/9));
        }
        void choose(boolean choosing,boolean on) {
            mark.setVisibility(choosing?View.VISIBLE:View.GONE);
            mark.setBackground(Ui.plate(getContext(),on?Ui.ACCENT:0x80000000,12));
            mark.setImageResource(on?R.drawable.check:0);
            image.setScaleX(on?.86f:1);
            image.setScaleY(on?.86f:1);
            setActivated(on);
        }
    }

    /** Holding a photograph and moving chooses all up to the finger; a quick movement scrolls as usual. */
    private final class Grid extends GridView {
        private static final int HOLD=200; // ms, once the choice has begun
        private final int slop=ViewConfiguration.get(ReviewActivity.this).getScaledTouchSlop();
        private final Runnable hold=this::begin,roll=this::roll;
        private final Set<File> before=new HashSet<>();
        private boolean sweeping,adding;
        private float x,y,downX,downY;
        private int anchor,last;

        Grid() { super(ReviewActivity.this); }

        private void begin() {
            anchor=pointToPosition((int)downX,(int)downY);
            if (anchor==INVALID_POSITION) return;
            // The photograph under the finger decides whether the others are added or taken back.
            adding=!chosen.contains(photos.get(anchor));
            before.clear();
            before.addAll(chosen);
            last=INVALID_POSITION;
            sweeping=true;
            performHapticFeedback(HapticFeedbackConstants.LONG_PRESS);
            MotionEvent stop=MotionEvent.obtain(0,0,MotionEvent.ACTION_CANCEL,x,y,0);
            super.dispatchTouchEvent(stop);
            stop.recycle();
            extend();
            roll();
        }
        private void extend() {
            // The finger may leave the grid or stand between two photographs.
            int i=pointToPosition((int)Math.max(0,Math.min(getWidth()-1,x)),(int)Math.max(0,Math.min(getHeight()-1,y)));
            if (i==INVALID_POSITION || i==last) return;
            last=i;
            chosen.clear();
            chosen.addAll(before);
            List<File> range=photos.subList(Math.min(anchor,i),Math.max(anchor,i)+1);
            if (adding) chosen.addAll(range);
            else range.forEach(chosen::remove);
            show();
        }
        /** Near the upper and the lower edge the grid moves by itself, the faster the closer. */
        private void roll() {
            if (!sweeping) return;
            int edge=Ui.px(getContext(),72);
            float beyond=y<edge?y-edge:y>getHeight()-edge?y-getHeight()+edge:0;
            if (beyond!=0) {
                scrollListBy(Math.round(Math.max(-1,Math.min(1,beyond/edge))*Ui.px(getContext(),14)));
                extend();
            }
            postOnAnimation(roll);
        }
        private void finish() {
            removeCallbacks(hold);
            removeCallbacks(roll);
            sweeping=false;
        }

        @Override public boolean dispatchTouchEvent(MotionEvent e) {
            x=e.getX();y=e.getY();
            switch (e.getActionMasked()) {
                case MotionEvent.ACTION_DOWN:
                    finish();
                    downX=x;downY=y;
                    postDelayed(hold,chosen.isEmpty()?ViewConfiguration.getLongPressTimeout():HOLD);
                    break;
                case MotionEvent.ACTION_MOVE:
                    if (sweeping) { extend();return true; }
                    if (Math.hypot(x-downX,y-downY)>slop) removeCallbacks(hold);
                    break;
                case MotionEvent.ACTION_POINTER_DOWN:
                    removeCallbacks(hold);
                    break;
                case MotionEvent.ACTION_UP:
                case MotionEvent.ACTION_CANCEL:
                    boolean mine=sweeping;
                    finish();
                    if (mine) return true;
                    break;
            }
            return sweeping || super.dispatchTouchEvent(e);
        }
        @Override protected void onDetachedFromWindow() { finish();super.onDetachedFromWindow(); }
    }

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
        LinearLayout top=Ui.bar(this,title,false);
        int gap=Ui.px(this,3),key=Ui.px(this,48);
        top.setPadding(Ui.px(this,4),0,Ui.px(this,4),0);
        leave=Ui.icon(this,R.drawable.back,Text.get(this,"close"),this::onBackPressed);
        top.addView(leave,0,new LinearLayout.LayoutParams(key,key));
        boolean camera=getIntent().getBooleanExtra("camera",false);
        fresh=getIntent().getBooleanExtra("masks",false) && project.masks().isDirectory();
        covered=fresh || project.masked();
        cover=Ui.icon(this,R.drawable.mask,Text.get(this,"masks"),() -> {
            covered=!covered;
            small.evictAll();
            refresh();
            if (large.getVisibility()==View.VISIBLE) open(shown);
        });
        ready=Ui.icon(this,R.drawable.check,Text.get(this,"ready"),() -> {
            if (fresh) {
                try { project.acceptMasks(); } catch (IOException e) { Toast.makeText(this,Text.get(this,"err_copy",e.getMessage()),Toast.LENGTH_LONG).show();return; }
                fresh=false;
                say("masks_applied");
            }
            // Then the camera is not needed any more either.
            if (camera) setResult(RESULT_OK);
            finish();
        });
        all=Ui.icon(this,R.drawable.select_all,Text.get(this,"select_all"),() -> {
            if (chosen.size()==photos.size()) chosen.clear();
            else chosen.addAll(photos);
            refresh();
        });
        trash=Ui.icon(this,R.drawable.trash,Text.get(this,"remove"),() -> remove(new ArrayList<>(chosen)));
        for (ImageView v:new ImageView[]{cover,ready,all,trash}) top.addView(v,new LinearLayout.LayoutParams(key,key));
        page.addView(top);
        GridView grid=new Grid();
        grid.setNumColumns(3);
        grid.setHorizontalSpacing(gap);
        grid.setVerticalSpacing(gap);
        grid.setAdapter(adapter);
        grid.setOnItemClickListener((parent,v,i,id) -> { if (chosen.isEmpty()) open(i);else toggle(i); });
        page.addView(grid,new LinearLayout.LayoutParams(-1,0,1));
        root.addView(page);

        large=new FrameLayout(this);
        large.setBackgroundColor(0xff000000);
        large.setVisibility(View.GONE);
        picture=new ImageView(this);
        picture.setScaleType(ImageView.ScaleType.FIT_CENTER);
        large.addView(picture,new FrameLayout.LayoutParams(-1,-1));
        // The left and the right half of the picture go through the series.
        picture.setOnTouchListener((v,e) -> {
            if (e.getAction()==MotionEvent.ACTION_UP) {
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
        bar.addView(Ui.icon(this,R.drawable.trash,Text.get(this,"remove"),() -> remove(List.of(photos.get(shown)))),new LinearLayout.LayoutParams(side,side));
        large.addView(bar,new FrameLayout.LayoutParams(-1,-2,Gravity.TOP));
        sign=new Badge(this);
        int air=Ui.px(this,16);
        sign.setPadding(air,air,air,air);
        sign.setOnClickListener(v -> use(photos.get(shown)));
        large.addView(sign,new FrameLayout.LayoutParams(Ui.px(this,70)+2*air,Ui.px(this,36)+2*air,Gravity.BOTTOM|Gravity.CENTER_HORIZONTAL));
        root.addView(large);
        setContentView(root);
        refresh();
    }

    private void describe(Badge badge,File photo) {
        String name=photo.getName();
        badge.show(!project.excluded.contains(name),broken.contains(name),poses.getOrDefault(name,0));
    }
    /** Takes a photograph out of the calculation or returns it. */
    private void use(File photo) {
        String name=photo.getName();
        if (Core.busy() && Core.current(project.work().getPath())) { say("photos_busy");return; }
        if (broken.contains(name)) { say("bad_file");return; }
        if (!project.excluded.remove(name)) project.excluded.add(name);
        project.save();
        refresh();
        say(project.excluded.contains(name)?"shot_excluded":"shot_used");
    }
    private void say(String key) {
        if (toast!=null) toast.cancel();
        toast=Toast.makeText(this,Text.get(this,key),Toast.LENGTH_SHORT);
        toast.show();
    }
    private Toast toast;

    private void toggle(int i) {
        File f=photos.get(i);
        if (!chosen.remove(f)) chosen.add(f);
        refresh();
    }

    private void refresh() {
        poses=project.poses();
        show();
    }
    private void show() {
        boolean choosing=!chosen.isEmpty();
        if (large.getVisibility()==View.VISIBLE && shown<photos.size()) describe(sign,photos.get(shown));
        cover.setVisibility(!choosing && (fresh || project.masked())?View.VISIBLE:View.GONE);
        cover.setAlpha(covered?1:.45f);
        title.setText(choosing?Text.get(this,"photos_chosen",chosen.size()):fresh?Text.get(this,"masks_check"):Text.get(this,"phone_photos",photos.size()));
        leave.setImageResource(choosing?R.drawable.cross:R.drawable.back);
        leave.setContentDescription(Text.get(this,choosing?"deselect":"close"));
        ready.setVisibility(choosing?View.GONE:View.VISIBLE);
        for (ImageView v:new ImageView[]{all,trash}) v.setVisibility(choosing?View.VISIBLE:View.GONE);
        adapter.notifyDataSetChanged();
    }

    private void open(int i) {
        if (i<0 || i>=photos.size()) return;
        shown=i;
        String light=exposure(photos.get(i));
        number.setText(i+1+" / "+photos.size()+(light.isEmpty()?"":"   ·   "+light));
        describe(sign,photos.get(i));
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
        else if (!chosen.isEmpty()) { chosen.clear();refresh(); }
        else {
            if (fresh) { project.discardMasks();say("masks_discarded"); }
            super.onBackPressed();
        }
    }

    private void remove(List<File> files) {
        if (Core.busy() && Core.current(project.work().getPath())) {
            say("photos_busy");
            return;
        }
        new AlertDialog.Builder(this).setMessage(files.size()==1?Text.get(this,"delete_photo"):Text.get(this,"delete_photos",files.size()))
            .setNegativeButton(Text.get(this,"cancel"),null)
            .setPositiveButton(Text.get(this,"remove"),(d,w) -> {
                if (Core.busy() && Core.current(project.work().getPath())) return;
                for (File file:files) {
                    String name=file.getName();
                    new File(file.getParentFile(),name.substring(0,name.lastIndexOf('.'))+"_msk.png").delete();
                    file.delete();
                }
                for (File file:files) project.excluded.remove(file.getName());
                project.save();
                chosen.clear();
                photos=project.list();
                refresh();
                if (large.getVisibility()!=View.VISIBLE) return;
                if (photos.isEmpty()) close();
                else open(Math.min(shown,photos.size()-1));
            }).show();
    }

    /** The left out parts are red, as on the desktop. */
    private static Bitmap shade(Bitmap photo,File source,File mask) throws IOException {
        if (!mask.exists()) return photo;
        // The mask has the orientation of the file, the decoded photograph is upright.
        Bitmap flat=ImageDecoder.decodeBitmap(ImageDecoder.createSource(mask),(decoder,info,from) -> {
            decoder.setAllocator(ImageDecoder.ALLOCATOR_SOFTWARE);
            decoder.setTargetSampleSize(Math.max(1,Math.max(info.getSize().getWidth(),info.getSize().getHeight())/Math.max(photo.getWidth(),photo.getHeight())));
        });
        int orientation=new ExifInterface(source).getAttributeInt(ExifInterface.TAG_ORIENTATION,ExifInterface.ORIENTATION_NORMAL);
        android.graphics.Matrix turn=new android.graphics.Matrix();
        if (orientation==ExifInterface.ORIENTATION_ROTATE_90) turn.postRotate(90);
        if (orientation==ExifInterface.ORIENTATION_ROTATE_180) turn.postRotate(180);
        if (orientation==ExifInterface.ORIENTATION_ROTATE_270) turn.postRotate(270);
        flat=Bitmap.createBitmap(flat,0,0,flat.getWidth(),flat.getHeight(),turn,true);
        flat=Bitmap.createScaledBitmap(flat,photo.getWidth(),photo.getHeight(),true);
        Bitmap result=photo.copy(Bitmap.Config.ARGB_8888,true);
        int w=result.getWidth();
        int[] a=new int[w],m=new int[w];
        for (int y=0;y<result.getHeight();++y) {
            result.getPixels(a,0,w,0,y,w,1);
            flat.getPixels(m,0,w,0,y,w,1);
            for (int x=0;x<w;++x) if ((m[x]&255)<128) {
                int c=a[x];
                a[x]=0xff000000|((c>>16&255)+2*225)/3<<16|((c>>8&255)+2*50)/3<<8|((c&255)+2*50)/3;
            }
            result.setPixels(a,0,w,0,y,w,1);
        }
        return result;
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
                Bitmap shade=covered?shade(b,file,Project.maskIn(fresh?project.masks():project.photos(),file)):b;
                runOnUiThread(() -> {
                    if (side<1000) small.put(key,shade);
                    if (key.equals(v.getTag())) v.setImageBitmap(shade);
                });
            } catch (IOException e) {
                android.util.Log.w("UowRum",file.getName(),e);
                if (file.exists()) runOnUiThread(() -> { if (broken.add(file.getName())) refresh(); });
            }
        });
    }

    @Override protected void onDestroy() { loader.shutdownNow();super.onDestroy(); }
}
