package org.uowrum.app;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.PorterDuff;
import android.graphics.drawable.Drawable;
import android.view.View;

/** State of a photograph as in the desktop window: whether it is used and whether its camera has been placed. */
final class Badge extends View {
    private final Paint paint=new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Drawable check,cross,camera;
    private boolean used,broken;
    private int pose;

    Badge(Context c) {
        super(c);
        check=c.getDrawable(R.drawable.check).mutate();
        cross=c.getDrawable(R.drawable.cross).mutate();
        camera=c.getDrawable(R.drawable.camera).mutate();
    }

    /** pose: as in Project.poses, zero if it is not known. */
    void show(boolean used,boolean broken,int pose) {
        this.used=used;this.broken=broken;this.pose=pose;
        setContentDescription(words());
        invalidate();
    }
    String words() {
        return Text.get(getContext(),broken?"bad_file":used?"shot_used":"shot_excluded")+"   \u00b7   "+
            Text.get(getContext(),pose==1?"pose_ok":pose==-1?"pose_none":pose==2?"pose_stale":"pose_unknown");
    }

    @Override protected void onDraw(Canvas canvas) {
        float w=getWidth()-getPaddingLeft()-getPaddingRight(),h=getHeight()-getPaddingTop()-getPaddingBottom(),line=Ui.px(getContext(),1)/2f;
        canvas.translate(getPaddingLeft(),getPaddingTop());
        paint.setStyle(Paint.Style.FILL);
        paint.setColor(0xff171a1e);
        canvas.drawRoundRect(line,line,w-line,h-line,h/5,h/5,paint);
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(2*line);
        paint.setColor(0xffbfc5cb);
        canvas.drawRoundRect(line,line,w-line,h-line,h/5,h/5,paint);
        picture(canvas,used && !broken?check:cross,broken?0xffe58d83:used?0xff80c99e:0xffa2a4a7,w*.27f,h);
        picture(canvas,camera,pose==1?0xff80c99e:pose==-1?0xfff18680:pose==2?0xffffc06a:0xffc3c7cd,w*.73f,h);
    }
    private static void picture(Canvas canvas,Drawable d,int color,float x,float h) {
        int half=Math.round(h*.37f),y=Math.round(h/2);
        d.setColorFilter(color,PorterDuff.Mode.SRC_IN);
        d.setBounds(Math.round(x)-half,y-half,Math.round(x)+half,y+half);
        d.draw(canvas);
    }
}
