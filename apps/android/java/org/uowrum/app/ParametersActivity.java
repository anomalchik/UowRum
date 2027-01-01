package org.uowrum.app;

import android.app.Activity;
import android.app.AlertDialog;
import android.os.Bundle;
import android.text.InputType;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.Switch;
import android.widget.TextView;
import android.widget.Toast;
import android.view.Gravity;
import android.view.View;
import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Iterator;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

/** The same parameters of the stages as on the desktop. The list comes from the core. */
public final class ParametersActivity extends Activity {
    private Project project;
    private JSONObject chosen,usual;
    private LinearLayout page;

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        project=Project.find(this,getIntent().getStringExtra("project"));
        if (project==null) { finish();return; }
        LinearLayout all=Ui.column(this);
        all.setBackgroundColor(Ui.BACK);
        all.setFitsSystemWindows(true);
        all.addView(Ui.bar(this,Ui.text(this,Text.get(this,"parameters"),20,Ui.TEXT),true));
        ScrollView scroll=new ScrollView(this);
        page=Ui.column(this);
        int gap=Ui.px(this,16);
        page.setPadding(gap,0,gap,gap);
        scroll.addView(page);
        all.addView(scroll,new LinearLayout.LayoutParams(-1,0,1));
        setContentView(all);
        try {
            chosen=new JSONObject(Core.quality(project.work().getPath()));
            usual=new JSONObject(Core.quality(""));
            fill();
        } catch (JSONException e) {
            throw new IllegalStateException(e);
        }
    }

    private void fill() throws JSONException {
        page.removeAllViews();
        JSONArray list=new JSONArray(Core.parameters(project.mode));
        page.addView(presets());
        LinearLayout card=null;
        int stage=0;
        boolean changed=false;
        for (int i=0;i<list.length();++i) {
            JSONObject p=list.getJSONObject(i),only=p.optJSONObject("only");
            if (only!=null && chosen.getInt(only.getString("key"))!=only.getInt("value")) continue;
            if (p.getInt("stage")!=stage) {
                stage=p.getInt("stage");
                TextView head=Ui.text(this,Text.stage(this,stage),15,Ui.ACCENT);
                head.setPadding(0,Ui.px(this,20),0,Ui.px(this,8));
                page.addView(head);
                card=Ui.column(this);
                card.setBackground(Ui.plate(this,Ui.CARD,10));
                page.addView(card);
            }
            card.addView(row(p));
            changed|=!same(p.getString("key"));
        }
        if (changed) page.addView(Ui.button(this,Text.get(this,"defaults"),Ui.CARD,() -> {
            if (!free()) return;
            chosen=usual;
            project.quality().delete();
            try { chosen=new JSONObject(Core.quality(""));fill(); } catch (JSONException e) { throw new IllegalStateException(e); }
        }),Ui.below(this,20));
    }

    /** Ready sets of values: a choice only fills in the parameters below. */
    private View presets() throws JSONException {
        JSONArray all=new JSONArray(Core.presets());
        String[] names=new String[all.length()];
        int now=-1;
        for (int i=0;i<names.length;++i) {
            JSONObject p=all.getJSONObject(i),values=p.getJSONObject("values");
            names[i]=Text.get(this,p.getString("title"));
            boolean mine=true;
            for (Iterator<String> k=values.keys();k.hasNext();) { String key=k.next();mine&=values.get(key).toString().equals(String.valueOf(chosen.opt(key))); }
            if (mine) now=i;
        }
        String title=Text.get(this,"preset");
        int current=now,gap=Ui.px(this,16);
        LinearLayout block=Ui.column(this),row=line(title,now<0?Text.get(this,"preset_own"):names[now],now==1?Ui.DIM:Ui.ACCENT);
        row.setBackground(Ui.plate(this,Ui.CARD,10));
        row.setOnClickListener(v -> { if (free()) new AlertDialog.Builder(this).setTitle(title).setSingleChoiceItems(names,current,(d,i) -> {
            d.dismiss();
            JSONObject values=all.optJSONObject(i).optJSONObject("values");
            try { for (Iterator<String> k=values.keys();k.hasNext();) { String key=k.next();chosen.put(key,values.get(key)); } } catch (JSONException e) { throw new IllegalStateException(e); }
            save();
        }).show(); });
        block.addView(row,Ui.below(this,12));
        if (now>=0) {
            TextView words=Ui.text(this,Text.get(this,all.getJSONObject(now).getString("hint")),14,Ui.DIM);
            words.setPadding(gap,Ui.px(this,8),gap,0);
            block.addView(words);
        }
        return block;
    }

    private boolean same(String key) { return chosen.opt(key)!=null && chosen.opt(key).toString().equals(String.valueOf(usual.opt(key))); }

    private LinearLayout line(String title,String text,int color) {
        LinearLayout row=new LinearLayout(this);
        row.setGravity(Gravity.CENTER_VERTICAL);
        int gap=Ui.px(this,16);
        row.setPadding(gap,0,gap,0);
        row.setMinimumHeight(Ui.px(this,52));
        row.addView(Ui.text(this,title,15,Ui.TEXT),new LinearLayout.LayoutParams(0,-2,1));
        if (text==null) return row;
        TextView value=Ui.text(this,text,15,color);
        value.setGravity(Gravity.END);
        value.setPadding(gap,0,0,0);
        value.setMaxWidth(Ui.px(this,170));
        row.addView(value);
        return row;
    }
    private View row(JSONObject p) throws JSONException {
        String key=p.getString("key"),title=Text.get(this,p.getString("title"));
        boolean plain=p.has("values") || p.has("low");
        LinearLayout row=line(title,!plain?null:p.has("values")?name(p,index(p)):chosen.getString(key),same(key)?Ui.DIM:Ui.ACCENT);
        if (plain) {
            row.setOnClickListener(v -> { if (free()) try { if (p.has("values")) choose(p,title);else type(p,title); } catch (JSONException e) { throw new IllegalStateException(e); } });
        } else {
            Switch on=new Switch(this);
            on.setChecked(chosen.getBoolean(key));
            on.setClickable(false);
            row.addView(on);
            row.setOnClickListener(v -> { if (free()) set(key,!on.isChecked()); });
        }
        return row;
    }

    private int index(JSONObject p) throws JSONException {
        JSONArray values=p.getJSONArray("values");
        for (int i=0;i<values.length();++i) if (values.getInt(i)==chosen.getInt(p.getString("key"))) return i;
        return -1;
    }
    private String name(JSONObject p,int i) throws JSONException {
        if (i<0) return chosen.getString(p.getString("key"));
        JSONArray texts=p.optJSONArray("texts");
        return texts==null?Text.get(this,p.getString("texts"),p.getJSONArray("values").getInt(i)):Text.get(this,texts.getString(i));
    }

    private void choose(JSONObject p,String title) throws JSONException {
        String[] names=new String[p.getJSONArray("values").length()];
        for (int i=0;i<names.length;++i) names[i]=name(p,i);
        new AlertDialog.Builder(this).setTitle(title).setSingleChoiceItems(names,index(p),(d,i) -> {
            d.dismiss();
            set(p.optString("key"),p.optJSONArray("values").optInt(i));
        }).show();
    }

    private void type(JSONObject p,String title) throws JSONException {
        EditText field=new EditText(this);
        field.setInputType(InputType.TYPE_CLASS_NUMBER);
        field.setText(chosen.getString(p.getString("key")));
        field.selectAll();
        new AlertDialog.Builder(this).setTitle(title).setView(field).setNegativeButton(Text.get(this,"cancel"),null)
            .setPositiveButton(Text.get(this,"save"),(d,w) -> {
                try {
                    set(p.optString("key"),Math.max(p.optLong("low"),Math.min(p.optLong("high"),Long.parseLong(field.getText().toString()))));
                } catch (NumberFormatException e) {
                    // An empty field changes nothing.
                }
            }).show();
    }

    private boolean free() {
        boolean free=!(Core.busy() && Core.current(project.work().getPath()));
        if (!free) Toast.makeText(this,Text.get(this,"phone_busy"),Toast.LENGTH_SHORT).show();
        return free;
    }

    private void set(String key,Object value) {
        try { chosen.put(key,value); } catch (JSONException e) { throw new IllegalStateException(e); }
        save();
    }
    private void save() {
        try {
            File file=project.quality(),fresh=new File(file.getPath()+".tmp");
            file.getParentFile().mkdirs();
            Files.write(fresh.toPath(),chosen.toString().getBytes(StandardCharsets.UTF_8));
            if (!fresh.renameTo(file)) throw new IOException(file.getPath());
            fill();
        } catch (IOException|JSONException e) {
            throw new IllegalStateException(e);
        }
    }
}
