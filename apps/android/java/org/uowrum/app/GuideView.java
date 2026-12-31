package org.uowrum.app;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.opengl.Matrix;
import android.view.View;
import java.util.ArrayList;
import java.util.List;

/**
 * A globe of viewpoints around the object, drawn over the camera picture. ARCore tells where the
 * phone and the object are. Without it the camera is assumed to look at the object, so the turn of
 * the phone alone tells from which side it is seen.
 */
final class GuideView extends View {
    private static final float REACH=12; // degrees covered by one photograph
    private final Paint paint=new Paint(Paint.ANTI_ALIAS_FLAG);
    private final List<float[]> cells=new ArrayList<>();
    private final List<float[]> shots=new ArrayList<>();
    private float[] turn; // device to world, rows
    private ArView.State place;
    private boolean aiming;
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
    void place(ArView.State state) { place=state.tracking && state.target!=null?state:null;aiming=state.target==null;invalidate(); }
    /** Sides photographed with another way of tracking have other axes. */
    void reset() { turn=null;place=null;aiming=false;shots.clear();invalidate(); }

    /** Side from which the camera sees the object. */
    private float[] side() {
        if (place==null) return turn==null?null:new float[]{turn[2],turn[5],turn[8]};
        // Here Z is up, in ARCore it is Y.
        float x=place.camera[0]-place.target[0],y=place.target[2]-place.camera[2],z=place.camera[1]-place.target[1];
        float length=Math.max(1e-6f,(float)Math.sqrt(x*x+y*y+z*z));
        return new float[]{x/length,y/length,z/length};
    }
    /** Metres from the camera to the object, zero if unknown. */
    double distance() {
        if (place==null) return 0;
        float x=place.camera[0]-place.target[0],y=place.camera[1]-place.target[1],z=place.camera[2]-place.target[2];
        return Math.sqrt(x*x+y*y+z*z);
    }
    private static double angle(float[] a,float[] b) {
        return Math.toDegrees(Math.acos(Math.max(-1,Math.min(1,a[0]*b[0]+a[1]*b[1]+a[2]*b[2]))));
    }
    private double nearest(float[] direction) {
        double best=180;
        for (float[] s:shots) best=Math.min(best,angle(s,direction));
        return best;
    }
    /** Degrees to the closest side already photographed. */
    double fresh() { float[] s=side();return s==null?0:nearest(s); }
    void shot() { float[] s=side();if (s!=null) shots.add(s);flash=System.currentTimeMillis();invalidate(); }

    @Override protected void onDraw(Canvas canvas) {
        float width=getWidth(),middle=getHeight()*.5f;
        long since=System.currentTimeMillis()-flash;
        if (since<180) { canvas.drawColor((int)(160*(1-since/180f))<<24|0xffffff);postInvalidateOnAnimation(); }
        if (aiming) {
            paint.setColor(0xffffffff);
            paint.setStyle(Paint.Style.STROKE);
            paint.setStrokeWidth(width*.006f);
            canvas.drawCircle(width/2,middle,width*.06f,paint);
            paint.setStyle(Paint.Style.FILL);
            return;
        }
        if (place!=null) { globe(canvas,width);return; }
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

    private void globe(Canvas canvas,float width) {
        float[] side=side(),at=new float[4],clip=new float[4];
        float radius=(float)distance()*.33f;
        for (float[] p:cells) {
            at[0]=place.target[0]+radius*p[0];at[1]=place.target[1]+radius*p[2];at[2]=place.target[2]-radius*p[1];at[3]=1;
            Matrix.multiplyMV(clip,0,place.screen,0,at,0);
            if (clip[3]<=0) continue;
            boolean front=side[0]*p[0]+side[1]*p[1]+side[2]*p[2]>.2f;
            paint.setColor(nearest(p)<REACH?Ui.GREEN:0xffffffff);
            paint.setAlpha(front?230:60);
            canvas.drawCircle((clip[0]/clip[3]+1)*.5f*width,(1-clip[1]/clip[3])*.5f*getHeight(),width*(front?.013f:.007f),paint);
        }
    }
}
