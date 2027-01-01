package org.uowrum.app;

import android.annotation.SuppressLint;
import android.app.Activity;
import android.content.Context;
import android.content.res.ColorStateList;
import android.content.res.TypedArray;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.graphics.drawable.RippleDrawable;
import android.view.Gravity;
import android.view.View;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.TextView;

/** Colours and parts shared by the screens; the same palette as in the desktop window. */
final class Ui {
    static final int BACK=0xff212326,CARD=0xff2f3236,PRIMARY=0xff395571,ACCENT=0xff7a9fcb,TEXT=0xffe4e5e7,DIM=0xffa4a8ae,GREEN=0xff66d47d;

    static int px(Context c,float dp) { return Math.round(dp*c.getResources().getDisplayMetrics().density); }

    /** As photographers write it: 1/125 · ISO 800. */
    static String exposure(double seconds,int iso) {
        String time=seconds<=0?"":seconds<.3?"1/"+Math.round(1/seconds):String.format(java.util.Locale.ROOT,"%.1f\"",seconds);
        return time+(time.isEmpty() || iso<=0?"":"   ·   ")+(iso>0?"ISO "+iso:"");
    }

    static RippleDrawable plate(Context c,int color,float radius) {
        GradientDrawable shape=new GradientDrawable();
        shape.setColor(color);
        shape.setCornerRadius(px(c,radius));
        return new RippleDrawable(ColorStateList.valueOf(0x40ffffff),shape,null);
    }

    static TextView text(Context c,String value,float size,int color) {
        TextView t=new TextView(c);
        t.setText(value);t.setTextSize(size);t.setTextColor(color);
        return t;
    }

    static TextView button(Context c,String value,int color,Runnable action) {
        TextView b=text(c,value,16,TEXT);
        b.setGravity(Gravity.CENTER);
        b.setMinHeight(px(c,48));
        b.setPadding(px(c,20),0,px(c,20),0);
        b.setBackground(plate(c,color,8));
        b.setOnClickListener(v -> action.run());
        return b;
    }

    /** Common actions look as everywhere in Android: their icons belong to the system. */
    static ImageView settings(Context c,String description,Runnable action) {
        // The public one is a bitmap of old versions.
        @SuppressLint("DiscouragedApi") int image=c.getResources().getIdentifier("ic_settings_24dp","drawable","android");
        return system(icon(c,image!=0?image:android.R.drawable.ic_menu_preferences,description,action));
    }
    static ImageView share(Context c,String description,Runnable action) {
        return system(icon(c,themed(c,0,android.R.attr.actionModeShareDrawable,android.R.drawable.ic_menu_share),description,action));
    }
    static ImageView more(Context c,String description,Runnable action) {
        return system(icon(c,themed(c,android.R.attr.actionOverflowButtonStyle,android.R.attr.src,android.R.drawable.ic_menu_more),description,action));
    }
    private static ImageView system(ImageView v) { v.setImageTintList(ColorStateList.valueOf(TEXT));return v; }
    private static int themed(Context c,int style,int picture,int other) {
        TypedArray a=c.obtainStyledAttributes(null,new int[]{picture},style,0);
        int image=a.getResourceId(0,0);
        a.recycle();
        return image!=0?image:other;
    }

    static ImageView icon(Context c,int image,String description,Runnable action) {
        ImageView v=new ImageView(c);
        v.setImageResource(image);
        v.setContentDescription(description);
        v.setScaleType(ImageView.ScaleType.CENTER_INSIDE);
        int gap=px(c,12);
        v.setPadding(gap,gap,gap,gap);
        v.setBackground(plate(c,0,24));
        v.setOnClickListener(x -> action.run());
        return v;
    }

    /** A large choice: picture, title and a line of explanation. */
    static View tile(Context c,int image,String title,String hint,Runnable action) {
        LinearLayout row=new LinearLayout(c);
        row.setGravity(Gravity.CENTER_VERTICAL);
        int gap=px(c,16);
        row.setPadding(gap,gap,gap,gap);
        row.setBackground(plate(c,CARD,10));
        ImageView picture=new ImageView(c);
        picture.setImageResource(image);
        row.addView(picture,new LinearLayout.LayoutParams(px(c,72),px(c,72)));
        LinearLayout words=column(c);
        words.setPadding(gap,0,0,0);
        words.addView(text(c,title,18,TEXT));
        if (hint!=null) words.addView(text(c,hint,14,DIM));
        row.addView(words,new LinearLayout.LayoutParams(0,-2,1));
        row.setOnClickListener(v -> action.run());
        return row;
    }

    static LinearLayout column(Context c) {
        LinearLayout l=new LinearLayout(c);
        l.setOrientation(LinearLayout.VERTICAL);
        return l;
    }

    static LinearLayout.LayoutParams below(Context c,float gap) {
        LinearLayout.LayoutParams p=new LinearLayout.LayoutParams(-1,-2);
        p.topMargin=px(c,gap);
        return p;
    }

    static LinearLayout bar(Activity a,TextView title,boolean back) {
        LinearLayout bar=new LinearLayout(a);
        bar.setGravity(Gravity.CENTER_VERTICAL);
        bar.setMinimumHeight(px(a,56));
        bar.setPadding(px(a,back?4:20),0,px(a,4),0);
        if (back) bar.addView(icon(a,R.drawable.back,Text.get(a,"close"),a::finish),new LinearLayout.LayoutParams(px(a,48),px(a,48)));
        title.setTextSize(20);
        title.setTypeface(Typeface.create("sans-serif-medium",Typeface.NORMAL));
        title.setMaxLines(1);
        title.setEllipsize(android.text.TextUtils.TruncateAt.END);
        bar.addView(title,new LinearLayout.LayoutParams(0,-2,1));
        return bar;
    }
}
