package org.uowrum.app;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.view.View;
import java.util.ArrayList;
import java.util.List;

/**
 * A globe of viewpoints around the object, drawn over the camera picture. The camera looks at the
 * object, so the turn of the phone alone tells from which side it is seen; no position is needed.
 */
final class GuideView extends View {
    private static final float REACH=12; // degrees covered by one photograph
    private final Paint paint=new Paint(Paint.ANTI_ALIAS_FLAG);
    private final List<float[]> cells=new ArrayList<>();
    private final List<float[]> shots=new ArrayList<>();
    private float[] turn; // device to world, rows
    private long flash;

    GuideView(Context c) {
        super(c);
        int[] heights={15,40,65},counts={24,18,10};
        for (int r=0;r<heights.length;++r) for (int i=0;i<counts[r];++i) {
            double up=Math.toRadians(heights[r]),around=2*Math.PI*i/counts[r];
            cells.add(new float[]{(float)(Math.cos(up)*Math.cos(around)),(float)(Math.cos(up)*Math.sin(around)),(float)Math.sin(up)});
        }
        cells.add(new float[]{0,0,1});
    }

    void turn(float[] rotation) { turn=rotation.clone();postInvalidateOnAnimation(); }

    /** Side from which the camera sees the object. */
    private float[] side() { return new float[]{turn[2],turn[5],turn[8]}; }
    private static double angle(float[] a,float[] b) {
        return Math.toDegrees(Math.acos(Math.max(-1,Math.min(1,a[0]*b[0]+a[1]*b[1]+a[2]*b[2]))));
    }
    private double nearest(float[] direction) {
        double best=180;
        for (float[] s:shots) best=Math.min(best,angle(s,direction));
        return best;
    }
    /** Degrees to the closest side already photographed. */
    double fresh() { return turn==null?0:nearest(side()); }
    void shot() { if (turn!=null) shots.add(side());flash=System.currentTimeMillis();invalidate(); }

    @Override protected void onDraw(Canvas canvas) {
        float width=getWidth(),middle=getHeight()*.5f;
        long since=System.currentTimeMillis()-flash;
        if (since<180) { canvas.drawColor((int)(160*(1-since/180f))<<24|0xffffff);postInvalidateOnAnimation(); }
        if (turn==null) return;
        for (float[] p:cells) {
            // World to device; the object is three globe radii in front of the camera.
            float x=turn[0]*p[0]+turn[3]*p[1]+turn[6]*p[2],y=turn[1]*p[0]+turn[4]*p[1]+turn[7]*p[2],z=turn[2]*p[0]+turn[5]*p[1]+turn[8]*p[2];
            float scale=width*1.05f/(3-z);
            boolean front=z>0;
            paint.setColor(nearest(p)<REACH?Ui.GREEN:0xffffffff);
            paint.setAlpha(front?230:60);
            canvas.drawCircle(width/2+x*scale,middle-y*scale,width*(front?.013f:.007f),paint);
        }
    }
}
