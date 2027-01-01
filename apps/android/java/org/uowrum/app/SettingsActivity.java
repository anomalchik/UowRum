package org.uowrum.app;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Intent;
import android.content.pm.PackageInfo;
import android.content.pm.PackageManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.view.Gravity;
import android.view.WindowManager;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;
import java.text.DateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;

/** Language, the neural network and the version. */
public final class SettingsActivity extends Activity {
    private static final int FILE=1;
    private final Handler handler=new Handler(Looper.getMainLooper());
    private LinearLayout page,network;
    private int shown;

    @Override protected void onCreate(Bundle saved) {
        super.onCreate(saved);
        LinearLayout all=Ui.column(this);
        all.setBackgroundColor(Ui.BACK);
        all.setFitsSystemWindows(true);
        all.addView(Ui.bar(this,Ui.text(this,Text.get(this,"settings"),20,Ui.TEXT),true));
        ScrollView scroll=new ScrollView(this);
        page=Ui.column(this);
        int gap=Ui.px(this,16);
        page.setPadding(gap,0,gap,gap);
        scroll.addView(page);
        all.addView(scroll,new LinearLayout.LayoutParams(-1,0,1));
        setContentView(all);

        LinearLayout card=section("localization");
        String chosen=Text.chosen(this);
        LinearLayout row=row(card,Text.get(this,"language"),chosen.isEmpty()?Text.get(this,"language_system"):Text.name(this,chosen));
        row.setOnClickListener(v -> language());
        network=section("neural_section");
        card=section("program");
        try {
            // Builds of one version differ only by the time of installation.
            PackageInfo info=getPackageManager().getPackageInfo(getPackageName(),0);
            row(card,Text.get(this,"version"),info.versionName);
            row(card,Text.get(this,"installed_at"),DateFormat.getDateTimeInstance(DateFormat.SHORT,DateFormat.SHORT).format(new Date(info.lastUpdateTime)));
        } catch (PackageManager.NameNotFoundException e) {
            throw new IllegalStateException(e);
        }
    }

    private LinearLayout section(String title) {
        TextView head=Ui.text(this,Text.get(this,title),15,Ui.ACCENT);
        head.setPadding(0,Ui.px(this,20),0,Ui.px(this,8));
        page.addView(head);
        LinearLayout card=Ui.column(this);
        card.setBackground(Ui.plate(this,Ui.CARD,10));
        page.addView(card);
        return card;
    }

    private LinearLayout row(LinearLayout card,String title,String value) {
        LinearLayout row=new LinearLayout(this);
        row.setGravity(Gravity.CENTER_VERTICAL);
        int gap=Ui.px(this,16);
        row.setPadding(gap,0,gap,0);
        row.setMinimumHeight(Ui.px(this,52));
        row.addView(Ui.text(this,title,15,Ui.TEXT),new LinearLayout.LayoutParams(0,-2,1));
        row.addView(Ui.text(this,value,15,Ui.DIM));
        card.addView(row);
        return row;
    }

    private void language() {
        List<String> codes=new ArrayList<>(Text.languages(this)),names=new ArrayList<>();
        for (String code:codes) names.add(Text.name(this,code));
        codes.add(0,"");
        names.add(0,Text.get(this,"language_system"));
        new AlertDialog.Builder(this).setTitle(Text.get(this,"language"))
            .setSingleChoiceItems(names.toArray(new String[0]),codes.indexOf(Text.chosen(this)),(d,i) -> {
                d.dismiss();
                Text.choose(this,codes.get(i));
                recreate();
            }).show();
    }

    /** -1: absent, -2: installed, otherwise the installed share. */
    private int now() { return Network.percent()>=0?Network.percent():Network.ready(this)?-2:-1; }

    private void fill() {
        network.removeAllViews();
        row(network,"IS-Net, "+Text.get(this,"megabytes",Network.megabytes(this)),
            shown>=0?shown+"%":Text.get(this,shown==-2?"model_present":"model_absent"));
        TextView hint=Ui.text(this,Text.get(this,"network_hint"),14,Ui.DIM);
        int gap=Ui.px(this,16);
        hint.setPadding(gap,0,gap,gap);
        network.addView(hint);
        if (shown>=0) { getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);return; }
        getWindow().clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        LinearLayout buttons=new LinearLayout(this);
        buttons.setPadding(gap,0,gap,gap);
        if (shown==-2) buttons.addView(Ui.button(this,Text.get(this,"remove"),Ui.BACK,() -> {
            if (Core.stage()==Core.MASKS) { Toast.makeText(this,Text.get(this,"phone_busy"),Toast.LENGTH_SHORT).show();return; }
            Network.remove(this);
            look();
        }),new LinearLayout.LayoutParams(0,-2,1));
        else {
            buttons.addView(Ui.button(this,Text.get(this,"download"),Ui.PRIMARY,() -> { Network.download(this);look(); }),new LinearLayout.LayoutParams(0,-2,1));
            LinearLayout.LayoutParams next=new LinearLayout.LayoutParams(0,-2,1);
            next.leftMargin=Ui.px(this,12);
            buttons.addView(Ui.button(this,Text.get(this,"from_file"),Ui.BACK,() ->
                startActivityForResult(new Intent(Intent.ACTION_OPEN_DOCUMENT).addCategory(Intent.CATEGORY_OPENABLE).setType("*/*"),FILE)),next);
        }
        network.addView(buttons);
    }

    private void look() {
        handler.removeCallbacksAndMessages(null);
        int now=now();
        if (now!=shown || network.getChildCount()==0) { shown=now;fill(); }
        if (now>=0) handler.postDelayed(this::look,300);
    }

    @Override protected void onResume() { super.onResume();look(); }
    @Override protected void onPause() { super.onPause();handler.removeCallbacksAndMessages(null); }

    @Override protected void onActivityResult(int request,int result,Intent data) {
        super.onActivityResult(request,result,data);
        if (request==FILE && result==RESULT_OK && data!=null && data.getData()!=null)
            Network.install(this,() -> getApplicationContext().getContentResolver().openInputStream(data.getData()));
    }
}
