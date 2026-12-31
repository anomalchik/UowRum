package org.uowrum.app;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.opengl.Matrix;
import android.view.View;
import java.util.ArrayList;
import java.util.List;

/**
 * Places to photograph from, drawn over the camera picture: a globe that stands around the object, or
 * a ring that turns with the table. Every place is photographed once.
 */
final class GuideView extends View {
    static final int GLOBE=0,RING=1,NONE=2;
    private static final int SLOTS=60;
    private static final double CATCH=9,CATCH_TURN=2,APART=5; // degrees
    private static final int NEXT=0xffff9a3c;
    private final Paint paint=new Paint(Paint.ANTI_ALIAS_FLAG);
    private final List<float[]> cells=new ArrayList<>();
    private final List<float[]> taken=new ArrayList<>();
    private int kind;
    private boolean active;
    private boolean[] done=new boolean[0];
    private ArView.State place;
    private float radius;
    private double north,angle; // of the globe; of the turntable, radians
    private long flash;

    GuideView(Context c) {
        super(c);
        int[] heights={8,24,40,56,72},counts={36,34,28,20,10};
        for (int r=0;r<heights.length;++r) for (int i=0;i<counts[r];++i) {
            double up=Math.toRadians(heights[r]),around=2*Math.PI*i/counts[r];
            cells.add(new float[]{(float)(Math.cos(up)*Math.cos(around)),(float)(Math.cos(up)*Math.sin(around)),(float)Math.sin(up)});
        }
        cells.add(new float[]{0,0,1});
    }

    /** What to show; nothing is photographed until begin. */
    void show(int what) { kind=what;active=false;place=null;invalidate(); }
    void begin() {
        active=true;place=null;radius=0;angle=0;
        taken.clear();
        done=new boolean[kind==RING?SLOTS:cells.size()];
        invalidate();
    }

    void place(ArView.State state) {
        place=active && state.tracking && state.target!=null?state:null;
        // The size and the direction are chosen once: the globe must not follow the phone.
        if (place!=null && radius==0) {
            radius=(float)distance()*.33f;
            north=0;
            float[] s=side();
            north=Math.atan2(s[1],s[0]);
        }
        invalidate();
    }
    void turn(double turned) { angle=turned;invalidate(); }
    double degrees() { return Math.abs(Math.toDegrees(angle)); }

    /** Side from which the camera sees the object, in the axes of the globe. */
    private float[] side() {
        // Here Z is up, in ARCore it is Y.
        double x=place.camera[0]-place.target[0],y=place.target[2]-place.camera[2],z=place.camera[1]-place.target[1];
        double length=Math.max(1e-6,Math.sqrt(x*x+y*y+z*z)),c=Math.cos(north),s=Math.sin(north);
        return new float[]{(float)((c*x+s*y)/length),(float)((c*y-s*x)/length),(float)(z/length)};
    }
    /** Distance from the camera to the object, zero if unknown. */
    double distance() {
        if (place==null) return 0;
        float x=place.camera[0]-place.target[0],y=place.camera[1]-place.target[1],z=place.camera[2]-place.target[2];
        return Math.sqrt(x*x+y*y+z*z);
    }
    private static double between(float[] a,float[] b) {
        return Math.toDegrees(Math.acos(Math.max(-1,Math.min(1,a[0]*b[0]+a[1]*b[1]+a[2]*b[2]))));
    }
    /** Closest place, only among those not photographed yet if asked; -1 if nothing is known. */
    private int closest(boolean fresh) {
        if (!active || kind==GLOBE && place==null) return -1;
        int best=-1;
        double least=1e9;
        for (int k=0;k<done.length;++k) if (!fresh || !done[k]) {
            double d=away(k);
            if (d<least) { least=d;best=k; }
        }
        return best;
    }
    private double away(int k) {
        return kind==RING?Math.abs(Math.toDegrees(Math.IEEEremainder(2*Math.PI*k/SLOTS+angle,2*Math.PI))):between(side(),cells.get(k));
    }

    /** The place where the camera is now if it still has to be photographed, otherwise -1. */
    int due() {
        int k=closest(false);
        if (k<0 || done[k] || away(k)>(kind==RING?CATCH_TURN:CATCH)) return -1;
        // On the border of two places there would be two equal photographs.
        if (kind==GLOBE) for (float[] s:taken) if (between(s,side())<APART) return -1;
        return k;
    }
    /** Degrees to the closest place, for the log. */
    double nearest() { int k=closest(false);return k<0?-1:away(k); }
    int left() {
        int n=0;
        for (boolean d:done) if (!d) ++n;
        return n;
    }
    void shot(int k) {
        if (k>=0) done[k]=true;
        if (kind==GLOBE && place!=null) taken.add(side());
        flash=System.currentTimeMillis();
        invalidate();
    }

    @Override protected void onDraw(Canvas canvas) {
        float width=getWidth(),middle=getHeight()*.5f;
        long since=System.currentTimeMillis()-flash;
        if (since<180) { canvas.drawColor((int)(160*(1-since/180f))<<24|0xffffff);postInvalidateOnAnimation(); }
        if (kind==NONE) return;
        if (kind==RING) {
            if (!active) return;
            int next=closest(true);
            for (int k=0;k<SLOTS;++k) {
                double at=2*Math.PI*k/SLOTS+angle;
                float depth=(float)Math.cos(at);
                dot(canvas,k,next,width*(.5f+.42f*(float)Math.sin(at)),getHeight()*.82f+width*.1f*depth,width*(.009f+.003f*depth),depth>0?230:110);
            }
        } else if (place==null) {
            paint.setColor(0xffffffff);
            paint.setStyle(Paint.Style.STROKE);
            paint.setStrokeWidth(width*.006f);
            canvas.drawCircle(width/2,middle,width*.06f,paint);
            paint.setStyle(Paint.Style.FILL);
        } else globe(canvas,width);
    }

    private void dot(Canvas canvas,int k,int next,float x,float y,float size,int alpha) {
        paint.setColor(done[k]?Ui.GREEN:k==next?NEXT:0xffffffff);
        paint.setAlpha(k==next?255:alpha);
        canvas.drawCircle(x,y,k==next?2*size:size,paint);
    }

    private void globe(Canvas canvas,float width) {
        float[] side=side(),at=new float[4],clip=new float[4];
        float c=(float)Math.cos(north),s=(float)Math.sin(north);
        int next=closest(true);
        for (int k=0;k<cells.size();++k) {
            float[] p=cells.get(k);
            float x=c*p[0]-s*p[1],y=s*p[0]+c*p[1];
            at[0]=place.target[0]+radius*x;at[1]=place.target[1]+radius*p[2];at[2]=place.target[2]-radius*y;at[3]=1;
            Matrix.multiplyMV(clip,0,place.screen,0,at,0);
            if (clip[3]<=0) continue;
            boolean front=side[0]*p[0]+side[1]*p[1]+side[2]*p[2]>.2f;
            dot(canvas,k,next,(clip[0]/clip[3]+1)*.5f*width,(1-clip[1]/clip[3])*.5f*getHeight(),width*(front?.0105f:.005f),front?230:60);
        }
    }
}
