package org.uowrum.app;

import android.annotation.SuppressLint;
import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.Path;
import android.opengl.Matrix;
import android.view.MotionEvent;
import android.view.View;
import java.util.ArrayList;
import java.util.List;

/**
 * Places to photograph from, drawn over the camera picture: a globe that stands around the object, or
 * a ring that turns with the table. Every place is photographed once.
 */
final class GuideView extends View {
    /** What one picture tells about the phone; the first camera is one unit away from the object, Y is up. */
    static final class State {
        boolean tracking;
        long time;
        int pick; // number of the choice that target belongs to
        float[] camera,target; // target is null until the object is found
        final float[] screen=new float[16]; // world to clip space
    }
    static final int GLOBE=0,RING=1,NONE=2;
    private static final int SLOTS=60,HOLD=3;
    private static final double CATCH_TURN=2,FRONT=30; // degrees
    private static final float RING_SIZE=.024f,DOT=.0105f; // radii in widths of the screen; the orange point is twice as large
    private static final int NEXT=0xffff9a3c;
    private static final float MIDDLE=.2f; // radius of the zone for the object, widths of the screen
    private final Paint paint=new Paint(Paint.ANTI_ALIAS_FLAG);
    private final List<float[]> cells=new ArrayList<>();
    private int kind;
    private boolean active;
    private boolean[] done=new boolean[0];
    private State place;
    private float radius;
    private double north,angle; // of the globe; of the turntable, radians
    private long flash;

    interface Picker { void picked(float[] path); }
    private final Picker picker;
    private int pick; // zero: nothing is chosen
    private float[] drawn; // by the finger; pairs of x, y as shares of the picture
    private int drawnSize;
    private float[] border; // of the object in the picture basis
    private float[] stood; // the followed spot when the globe was built
    private boolean pending; // the border is being looked for
    private State basis;
    private int held; // pictures in which the chosen spot was followed
    private final List<float[]> edge=new ArrayList<>(); // the border in the room
    private final float[] shift=new float[3]; // from the followed spot to the middle of the object

    GuideView(Context c,Picker picker) {
        super(c);
        this.picker=picker;
        int[] heights={8,24,40,56,72},counts={36,34,28,20,10};
        for (int r=0;r<heights.length;++r) for (int i=0;i<counts[r];++i) {
            double up=Math.toRadians(heights[r]),around=2*Math.PI*i/counts[r];
            cells.add(new float[]{(float)(Math.cos(up)*Math.cos(around)),(float)(Math.cos(up)*Math.sin(around)),(float)Math.sin(up)});
        }
        cells.add(new float[]{0,0,1});
    }

    /** What to show; nothing is photographed until begin. */
    void show(int what) {
        if (what!=kind) forget();
        kind=what;active=false;
        invalidate();
    }
    /** The object is chosen, the globe stands around it already before the series. */
    void choose(int number,boolean outlined) {
        pick=number;basis=null;border=stood=null;pending=outlined;held=0;
        if (!outlined) drawn=null;
        place=null;radius=0;
        edge.clear();
        java.util.Arrays.fill(shift,0);
        done=new boolean[cells.size()];
        invalidate();
    }
    /** Border found for a choice, empty if there is none. */
    void outline(int number,float[] found) {
        if (number!=pick) return;
        pending=false;drawn=null;
        border=found.length>=6?found:null;
        invalidate();
    }
    void forget() { pick=0;place=null;drawn=null;edge.clear();invalidate(); }
    void begin() {
        active=true;angle=0;
        // The border is right only from the side where it was drawn.
        border=null;
        edge.clear();
        if (kind==RING) done=new boolean[SLOTS];
        invalidate();
    }

    void place(State state) {
        place=kind==GLOBE && pick!=0 && state.pick==pick && state.tracking && state.target!=null?state:null;
        if (place!=null) {
            if (basis==null) basis=state;
            // Noise in the dark looks like details, but only in one picture: the globe would blink.
            if (++held<HOLD) { place=null;return; }
            // The distance becomes more exact until the series begins.
            if (border!=null && (stood==null || !active && apart(stood,state.target)>.01*apart(state.camera,state.target))) stand(state.target.clone());
            for (int k=0;k<3;++k) state.target[k]+=shift[k];
        }
        // The size and the direction are chosen once: the globe must not follow the phone.
        if (place!=null && radius==0) {
            radius=(float)distance()*.33f;
            north=0;
            float[] s=side();
            north=Math.atan2(s[1],s[0]);
        }
        invalidate();
    }
    boolean held() { return held>=HOLD; }
    /** The border and the size of the object in the room, at the distance of the followed spot. */
    private static double apart(float[] a,float[] b) { return Math.sqrt((a[0]-b[0])*(a[0]-b[0])+(a[1]-b[1])*(a[1]-b[1])+(a[2]-b[2])*(a[2]-b[2])); }
    private void stand(float[] target) {
        stood=target;
        float[] m=basis.screen;
        float depth=m[3]*target[0]+m[7]*target[1]+m[11]*target[2]+m[15];
        if (basis.camera==null || depth<=0) return;
        float[] middle=new float[3];
        List<float[]> points=new ArrayList<>();
        for (int i=0;i+1<border.length;i+=2) {
            float[] p=at(m,2*border[i]-1,1-2*border[i+1],depth);
            if (p==null) return;
            points.add(p);
            for (int k=0;k<3;++k) middle[k]+=p[k];
        }
        float size=0,far=0;
        for (int k=0;k<3;++k) { middle[k]/=points.size();far+=(middle[k]-basis.camera[k])*(middle[k]-basis.camera[k]); }
        far=(float)Math.sqrt(far);
        for (float[] p:points) size=Math.max(size,(float)Math.sqrt((p[0]-middle[0])*(p[0]-middle[0])+(p[1]-middle[1])*(p[1]-middle[1])+(p[2]-middle[2])*(p[2]-middle[2])));
        radius=Math.max(.12f*far,Math.min(.5f*far,1.1f*size));
        for (int k=0;k<3;++k) shift[k]=middle[k]-target[k];
        edge.clear();
        edge.addAll(points);
        north=0;
        float[] c=basis.camera;
        north=Math.atan2(target[2]+shift[2]-c[2],c[0]-target[0]-shift[0]);
    }
    /** Point of the room seen at x, y of clip space at a depth. */
    private static float[] at(float[] m,float x,float y,float depth) {
        // Third row of the matrix is not used: the tracker leaves it empty.
        double[][] a={{m[0],m[4],m[8],x*depth-m[12]},{m[1],m[5],m[9],y*depth-m[13]},{m[3],m[7],m[11],depth-m[15]}};
        double d=det(a,0,1,2);
        if (Math.abs(d)<1e-12) return null;
        return new float[]{(float)(det(a,3,1,2)/d),(float)(det(a,0,3,2)/d),(float)(det(a,0,1,3)/d)};
    }
    private static double det(double[][] a,int i,int j,int k) {
        return a[0][i]*(a[1][j]*a[2][k]-a[1][k]*a[2][j])-a[0][j]*(a[1][i]*a[2][k]-a[1][k]*a[2][i])+a[0][k]*(a[1][i]*a[2][j]-a[1][j]*a[2][i]);
    }

    @SuppressLint("ClickableViewAccessibility")
    @Override public boolean onTouchEvent(MotionEvent e) {
        if (kind!=GLOBE || active) return false;
        if (e.getActionMasked()==MotionEvent.ACTION_DOWN) { drawn=new float[2048];drawnSize=0; }
        if (drawn==null) return true;
        for (int i=0;i<e.getHistorySize();++i) add(e.getHistoricalX(i),e.getHistoricalY(i));
        add(e.getX(),e.getY());
        if (e.getActionMasked()==MotionEvent.ACTION_CANCEL) drawn=null;
        if (e.getActionMasked()==MotionEvent.ACTION_UP) {
            float[] path=java.util.Arrays.copyOf(drawn,drawnSize);
            float left=1,right=0,top=1,bottom=0;
            for (int i=0;i<path.length;i+=2) {
                left=Math.min(left,path[i]);right=Math.max(right,path[i]);
                top=Math.min(top,path[i+1]);bottom=Math.max(bottom,path[i+1]);
            }
            // A finger that hardly moved has touched the object.
            picker.picked(right-left<.07f && bottom-top<.07f?new float[]{path[0],path[1]}:path);
        }
        invalidate();
        return true;
    }
    private void add(float x,float y) {
        if (drawnSize+2>drawn.length) return;
        drawn[drawnSize++]=Math.max(0,Math.min(1,x/getWidth()));
        drawn[drawnSize++]=Math.max(0,Math.min(1,y/getHeight()));
    }

    void turn(double turned) { angle=turned;invalidate(); }
    double degrees() { return Math.abs(Math.toDegrees(angle)); }

    /** Side from which the camera sees the object, in the axes of the globe. */
    private float[] side() {
        // Here Z is up, in the State it is Y.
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
        if (kind==GLOBE?place==null:!active) return -1;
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

    /** The place to photograph now, otherwise -1: the orange point touches the ring on the object. */
    int due() {
        if (kind==GLOBE) {
            int k=closest(true);
            return active && k>=0 && touches(k)?k:-1;
        }
        int k=closest(false);
        return k<0 || done[k] || away(k)>CATCH_TURN?-1:k;
    }
    private boolean touches(int k) {
        float[] o=seen(place.target[0],place.target[1],place.target[2]),p=seen(k);
        // A point behind the object may cross the ring as well.
        return o!=null && p!=null && away(k)<FRONT && Math.hypot(p[0]-o[0],p[1]-o[1])<=(RING_SIZE+2*DOT)*getWidth();
    }
    /** Whether the object is in the middle of the picture; a photograph needs it whole. */
    boolean centred() {
        if (kind!=GLOBE || place==null) return true;
        float[] o=seen(place.target[0],place.target[1],place.target[2]);
        return o!=null && Math.hypot(o[0]-getWidth()*.5f,o[1]-getHeight()*.5f)<=MIDDLE*getWidth();
    }
    /** Where a place of the globe or a point of the room is on the screen, null behind the camera. */
    private float[] seen(int k) {
        float[] p=cells.get(k);
        float c=(float)Math.cos(north),s=(float)Math.sin(north);
        return seen(place.target[0]+radius*(c*p[0]-s*p[1]),place.target[1]+radius*p[2],place.target[2]-radius*(s*p[0]+c*p[1]));
    }
    private float[] seen(float x,float y,float z) {
        float[] m=place.screen;
        float w=m[3]*x+m[7]*y+m[11]*z+m[15];
        if (w<=0) return null;
        return new float[]{((m[0]*x+m[4]*y+m[8]*z+m[12])/w+1)*.5f*getWidth(),(1-(m[1]*x+m[5]*y+m[9]*z+m[13])/w)*.5f*getHeight()};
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
            return;
        }
        if (drawn!=null) {
            Path path=new Path();
            for (int i=0;i<drawnSize;i+=2) if (i==0) path.moveTo(drawn[0]*width,drawn[1]*getHeight());else path.lineTo(drawn[i]*width,drawn[i+1]*getHeight());
            line(canvas,path,0xffffffff,width*.008f);
        }
        if (pick==0) {
            if (drawn!=null) return;
            paint.setColor(0xffffffff);
            paint.setStyle(Paint.Style.STROKE);
            paint.setStrokeWidth(width*.006f);
            canvas.drawCircle(width/2,middle,width*.06f,paint);
            paint.setStyle(Paint.Style.FILL);
        } else if (place!=null && !pending) {
            if (!active) border(canvas,width);
            globe(canvas,width);
        }
    }

    private void line(Canvas canvas,Path path,int color,float thick) {
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeJoin(Paint.Join.ROUND);
        paint.setStrokeWidth(thick);
        paint.setColor(color);
        canvas.drawPath(path,paint);
        paint.setStyle(Paint.Style.FILL);
    }
    private void border(Canvas canvas,float width) {
        Path path=new Path();
        float[] at=new float[4],clip=new float[4];
        for (float[] p:edge) {
            at[0]=p[0];at[1]=p[1];at[2]=p[2];at[3]=1;
            Matrix.multiplyMV(clip,0,place.screen,0,at,0);
            if (clip[3]<=0) return;
            float x=(clip[0]/clip[3]+1)*.5f*width,y=(1-clip[1]/clip[3])*.5f*getHeight();
            if (path.isEmpty()) path.moveTo(x,y);else path.lineTo(x,y);
        }
        path.close();
        line(canvas,path,0xa0000000,width*.016f);
        line(canvas,path,NEXT,width*.009f);
        paint.setColor(NEXT&0xffffff|0x30000000);
        canvas.drawPath(path,paint);
    }

    private void dot(Canvas canvas,int k,int next,float x,float y,float size,int alpha) {
        paint.setColor(done[k]?Ui.GREEN:k==next?NEXT:0xffffffff);
        paint.setAlpha(k==next?255:alpha);
        canvas.drawCircle(x,y,k==next?2*size:size,paint);
    }

    /** Shows where the object has to be, only while it is not there. */
    private void middle(Canvas canvas,float width) {
        if (!active || centred()) return;
        Path zone=new Path();
        zone.addCircle(width*.5f,getHeight()*.5f,MIDDLE*width,Path.Direction.CW);
        line(canvas,zone,0x90000000,width*.014f);
        line(canvas,zone,0xffffd24a,width*.008f);
        float[] o=seen(place.target[0],place.target[1],place.target[2]);
        if (o==null) return;
        Path way=new Path();
        way.moveTo(o[0],o[1]);
        way.lineTo(width*.5f,getHeight()*.5f);
        line(canvas,way,0xffffd24a,width*.006f);
    }

    /** The mark on the object that has to meet the orange point. */
    private void ring(Canvas canvas,float width,int next) {
        float[] o=seen(place.target[0],place.target[1],place.target[2]),p=next<0?null:seen(next);
        if (o==null || p==null) return;
        float size=RING_SIZE*width,dx=p[0]-o[0],dy=p[1]-o[1],length=(float)Math.hypot(dx,dy);
        boolean there=touches(next);
        if (!there && length>size) {
            Path way=new Path();
            way.moveTo(o[0]+dx*size/length,o[1]+dy*size/length);
            way.lineTo(p[0],p[1]);
            line(canvas,way,NEXT&0xffffff|0xb0000000,width*.005f);
        }
        Path circle=new Path();
        circle.addCircle(o[0],o[1],size,Path.Direction.CW);
        line(canvas,circle,0x90000000,width*.012f);
        line(canvas,circle,there?Ui.GREEN:0xffffffff,width*.007f);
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
            dot(canvas,k,next,(clip[0]/clip[3]+1)*.5f*width,(1-clip[1]/clip[3])*.5f*getHeight(),width*(front?DOT:.005f),front?230:60);
        }
        ring(canvas,width,next);
        middle(canvas,width);
    }
}
