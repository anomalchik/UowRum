package org.uowrum.app;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.view.View;

/** White circle in a ring; while a series goes on, a red one with the sign of a pause. */
final class ShutterView extends View {
    private final Paint paint=new Paint(Paint.ANTI_ALIAS_FLAG);
    private boolean running;

    ShutterView(Context c) { super(c); }

    void running(boolean now) { running=now;invalidate(); }

    @Override protected void drawableStateChanged() { super.drawableStateChanged();invalidate(); }

    @Override protected void onDraw(Canvas canvas) {
        float x=getWidth()/2f,r=Math.min(x,getHeight()/2f),y=getHeight()/2f;
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(r*.12f);
        paint.setColor(0xffffffff);
        canvas.drawCircle(x,y,r*.94f,paint);
        paint.setStyle(Paint.Style.FILL);
        paint.setColor(running?0xffe0503c:0xffffffff);
        canvas.drawCircle(x,y,r*(isPressed()?.74f:.82f),paint);
        if (!running) return;
        paint.setColor(0xffffffff);
        for (int side=-1;side<=1;side+=2)
            canvas.drawRoundRect(x+side*r*.18f-r*.08f,y-r*.3f,x+side*r*.18f+r*.08f,y+r*.3f,r*.05f,r*.05f,paint);
    }
}
