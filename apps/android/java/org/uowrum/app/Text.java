package org.uowrum.app;

import android.content.Context;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import org.json.JSONObject;

/** Texts from res/strings/, shared with the desktop window. */
final class Text {
    private static JSONObject table;

    static String language(Context context) {
        return context.getResources().getConfiguration().getLocales().get(0).getLanguage().equals("ru")?"ru":"en";
    }

    static String get(Context context,String key,Object... values) {
        try {
            if (table==null) {
                try (InputStream in=context.getAssets().open(language(context)+".json")) {
                    table=new JSONObject(new String(in.readAllBytes(),StandardCharsets.UTF_8));
                }
            }
            String text=table.getString(key);
            for (int i=0;i<values.length;++i) text=text.replace("{"+i+"}",String.valueOf(values[i]));
            return text;
        } catch (Exception e) {
            throw new IllegalStateException(key,e);
        }
    }

    static String stage(Context context,int stage) {
        switch (stage) {
            case 1: return get(context,"matching");
            case 2: return get(context,"sparse_cloud");
            case 3: return get(context,"depth_maps");
            case 4: return get(context,"dense_cloud");
            case 5: return get(context,"mesh");
            default: return get(context,"texture_glb");
        }
    }
}
