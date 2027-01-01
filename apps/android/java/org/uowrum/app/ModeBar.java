package org.uowrum.app;

import android.animation.ValueAnimator;
import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.Typeface;
import android.view.HapticFeedbackConstants;
import android.view.MotionEvent;
import android.view.VelocityTracker;
import android.view.View;
import android.view.ViewConfiguration;
import android.view.animation.DecelerateInterpolator;
import java.util.Locale;
import java.util.function.IntConsumer;

/** Names of the modes in a row: the chosen one is always in the middle, a touch or a swipe moves them. */
final class ModeBar extends View {
    private final String[] names;
    private final float[] middles; // of the names along the row
    private final IntConsumer chosen;
    private final Paint paint=new Paint(Paint.ANTI_ALIAS_FLAG);
    private final int slop;
    private ValueAnimator motion;
    private VelocityTracker velocity;
    private float shift; // place of the row that is in the middle of the view
    private float downX,downShift;
    private boolean dragged;
    private int current;

    ModeBar(Context c,String[] titles,int first,IntConsumer chosen) {
        super(c);
        this.chosen=chosen;
        names=new String[titles.length];
        middles=new float[titles.length];
        slop=ViewConfiguration.get(c).getScaledTouchSlop();
        paint.setTextSize(Ui.px(c,16));
        paint.setTypeface(Typeface.create("sans-serif-medium",Typeface.NORMAL));
        paint.setTextAlign(Paint.Align.CENTER);
        float x=0;
        for (int i=0;i<names.length;++i) {
            names[i]=titles[i].toUpperCase(Locale.getDefault());
            float half=paint.measureText(names[i])/2;
            middles[i]=x+half;
            x+=2*half+Ui.px(c,24);
        }
        current=first;
        shift=middles[first];
        setContentDescription(titles[first]);
    }

    @Override protected void onDraw(Canvas canvas) {
        float y=getHeight()/2f-(paint.ascent()+paint.descent())/2;
        int near=nearest(shift);
        for (int i=0;i<names.length;++i) {
            paint.setColor(i==near?Ui.ACCENT:Ui.TEXT);
            canvas.drawText(names[i],getWidth()/2f+middles[i]-shift,y,paint);
        }
    }

    private int nearest(float x) {
        int best=0;
        for (int i=1;i<middles.length;++i) if (Math.abs(middles[i]-x)<Math.abs(middles[best]-x)) best=i;
        return best;
    }

    private void select(int i) {
        if (motion!=null) motion.cancel();
        motion=ValueAnimator.ofFloat(shift,middles[i]);
        motion.setDuration(200);
        motion.setInterpolator(new DecelerateInterpolator());
        motion.addUpdateListener(a -> { shift=(float)a.getAnimatedValue();invalidate(); });
        motion.start();
        if (i==current) return;
        current=i;
        setContentDescription(names[i]);
        performHapticFeedback(HapticFeedbackConstants.VIRTUAL_KEY);
        chosen.accept(i);
    }

    @Override public boolean onTouchEvent(MotionEvent e) {
        switch (e.getActionMasked()) {
            case MotionEvent.ACTION_DOWN:
                if (motion!=null) motion.cancel();
                velocity=VelocityTracker.obtain();
                velocity.addMovement(e);
                downX=e.getX();downShift=shift;dragged=false;
                return true;
            case MotionEvent.ACTION_MOVE:
                velocity.addMovement(e);
                if (!dragged && Math.abs(e.getX()-downX)>slop) dragged=true;
                if (dragged) {
                    shift=Math.max(middles[0],Math.min(middles[middles.length-1],downShift+downX-e.getX()));
                    invalidate();
                }
                return true;
            case MotionEvent.ACTION_UP:
                if (dragged) {
                    velocity.computeCurrentVelocity(1000);
                    float speed=velocity.getXVelocity();
                    int to=nearest(shift);
                    // A short quick swipe is one step.
                    if (to==current && Math.abs(speed)>Ui.px(getContext(),250)) to=Math.max(0,Math.min(names.length-1,current+(speed<0?1:-1)));
                    select(to);
                } else {
                    // Halves of the gaps belong to the names next to them.
                    float x=shift+e.getX()-getWidth()/2f,gap=Ui.px(getContext(),12);
                    int to=nearest(x);
                    for (int i=0;i<names.length;++i) if (Math.abs(x-middles[i])<=paint.measureText(names[i])/2+gap) to=i;
                    select(to);
                }
                release();
                return true;
            case MotionEvent.ACTION_CANCEL:
                select(current);
                release();
                return true;
            default:
                return true;
        }
    }
    private void release() { if (velocity!=null) { velocity.recycle();velocity=null; } }

    /** For a screen reader, which cannot point at a name. */
    @Override public boolean performClick() {
        super.performClick();
        select((current+1)%names.length);
        return true;
    }
}
