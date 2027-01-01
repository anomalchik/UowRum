package org.uowrum.app;

import android.app.Activity;
import android.content.Intent;
import android.os.Bundle;
import android.widget.LinearLayout;

/** The first step of a new project. */
public final class ModeActivity extends Activity {
    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        LinearLayout page=Ui.column(this);
        page.setBackgroundColor(Ui.BACK);
        page.setFitsSystemWindows(true);
        page.addView(Ui.bar(this,Ui.text(this,Text.get(this,"new_project"),20,Ui.TEXT),true));
        LinearLayout tiles=Ui.column(this);
        int gap=Ui.px(this,16);
        tiles.setPadding(gap,0,gap,gap);
        tiles.addView(Ui.tile(this,R.drawable.scan_object,Text.get(this,"mode_object"),Text.get(this,"mode_object_hint"),() -> create("object")),Ui.below(this,12));
        tiles.addView(Ui.tile(this,R.drawable.scan_table,Text.get(this,"mode_table"),Text.get(this,"mode_table_hint"),() -> create("turntable")),Ui.below(this,12));
        tiles.addView(Ui.tile(this,R.drawable.scan_scene,Text.get(this,"mode_scene"),Text.get(this,"mode_scene_hint"),() -> create("environment")),Ui.below(this,12));
        tiles.addView(Ui.tile(this,R.drawable.folder,Text.get(this,"open_project"),Text.get(this,"open_project_hint"),
            () -> startActivityForResult(new Intent(Intent.ACTION_OPEN_DOCUMENT).addCategory(Intent.CATEGORY_OPENABLE).setType("*/*"),1)),Ui.below(this,12));
        page.addView(tiles);
        setContentView(page);
    }

    @Override protected void onActivityResult(int request,int result,Intent data) {
        super.onActivityResult(request,result,data);
        if (result!=RESULT_OK || data==null || data.getData()==null) return;
        startActivity(new Intent(Intent.ACTION_VIEW,data.getData(),this,MainActivity.class).addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION));
        finish();
    }

    private void create(String mode) {
        if (isFinishing()) return;
        ProjectActivity.open(this,Project.create(this,mode));
        finish();
    }
}
