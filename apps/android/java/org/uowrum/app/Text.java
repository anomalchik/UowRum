package org.uowrum.app;

import android.content.Context;
import android.content.SharedPreferences;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import org.json.JSONException;
import org.json.JSONObject;

/** Texts from res/strings/, shared with the desktop window. */
final class Text {
    private static JSONObject table;
    private static String loaded;
    private static List<String> all;

    /** Codes of the languages that have texts. */
    static List<String> languages(Context context) {
        if (all==null) try {
            List<String> found=new ArrayList<>();
            for (String name:context.getAssets().list("")) if (name.endsWith(".json")) found.add(name.substring(0,name.length()-5));
            all=found;
        } catch (IOException e) {
            throw new IllegalStateException(e);
        }
        return all;
    }
    private static SharedPreferences settings(Context context) { return context.getSharedPreferences("settings",Context.MODE_PRIVATE); }
    /** The language chosen in the settings; empty for that of the system. */
    static String chosen(Context context) { return settings(context).getString("language",""); }
    static void choose(Context context,String language) { settings(context).edit().putString("language",language).apply(); }

    static String language(Context context) {
        String code=chosen(context);
        if (!languages(context).contains(code)) code=context.getResources().getConfiguration().getLocales().get(0).getLanguage();
        return languages(context).contains(code)?code:"en";
    }
    private static JSONObject read(Context context,String language) throws IOException,JSONException {
        try (InputStream in=context.getAssets().open(language+".json")) {
            return new JSONObject(new String(in.readAllBytes(),StandardCharsets.UTF_8));
        }
    }
    /** How a language calls itself. */
    static String name(Context context,String language) {
        try { return read(context,language).getString("language_name"); } catch (IOException|JSONException e) { throw new IllegalStateException(language,e); }
    }

    static synchronized String get(Context context,String key,Object... values) {
        try {
            String language=language(context);
            if (!language.equals(loaded)) {
                table=read(context,language);
                loaded=language;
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
