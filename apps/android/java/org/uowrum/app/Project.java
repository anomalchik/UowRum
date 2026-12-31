package org.uowrum.app;

import android.content.Context;
import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.text.DateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import org.json.JSONException;
import org.json.JSONObject;

/** Photographs and a description in the shared data folder, results of the calculation in the private one. */
final class Project {
    final String id;
    String name;
    final boolean table;
    private final File folder,results;

    private Project(Context c,String id,String name,boolean table) {
        this.id=id;this.name=name;this.table=table;
        folder=new File(root(c),id);
        results=new File(new File(c.getFilesDir(),"projects"),id);
    }

    private static File root(Context c) { return c.getExternalFilesDir("projects"); }
    File photos() { return new File(folder,"photos"); }
    File work() { return new File(results,"run"); }

    static boolean isMask(String name) { return name.toLowerCase(Locale.ROOT).endsWith("_msk.png"); }
    List<File> list() {
        List<File> found=new ArrayList<>();
        File[] files=photos().listFiles((f,n) -> !isMask(n) && n.toLowerCase(Locale.ROOT).matches(".*\\.(jpe?g|png)"));
        if (files!=null) found.addAll(List.of(files));
        found.sort((a,b) -> a.getName().compareTo(b.getName()));
        return found;
    }

    static Project create(Context c,boolean table) {
        long now=System.currentTimeMillis();
        String name=DateFormat.getDateTimeInstance(DateFormat.SHORT,DateFormat.SHORT).format(new Date(now));
        Project p=new Project(c,String.valueOf(now),name,table);
        if (!p.photos().mkdirs()) throw new IllegalStateException(p.photos().getPath());
        p.save();
        return p;
    }

    static Project find(Context c,String id) {
        // The identifier arrives in an intent and becomes a part of a path.
        if (id==null || !id.matches("[0-9]+")) return null;
        try {
            JSONObject o=new JSONObject(new String(Files.readAllBytes(new File(new File(root(c),id),"project.json").toPath()),StandardCharsets.UTF_8));
            return new Project(c,id,o.getString("name"),o.getString("mode").equals("turntable"));
        } catch (IOException|JSONException e) {
            return null;
        }
    }

    /** Newest first. */
    static List<Project> all(Context c) {
        List<Project> found=new ArrayList<>();
        String[] ids=root(c).list();
        if (ids!=null) for (String id:ids) {
            Project p=find(c,id);
            if (p!=null) found.add(p);
        }
        found.sort((a,b) -> Long.compare(Long.parseLong(b.id),Long.parseLong(a.id)));
        return found;
    }

    void save() {
        try {
            File file=new File(folder,"project.json"),fresh=new File(folder,"project.json.tmp");
            JSONObject o=new JSONObject().put("name",name).put("mode",table?"turntable":"object");
            Files.write(fresh.toPath(),o.toString().getBytes(StandardCharsets.UTF_8));
            if (!fresh.renameTo(file)) throw new IOException(file.getPath());
        } catch (IOException|JSONException e) {
            throw new IllegalStateException(e);
        }
    }

    void delete() { erase(folder);erase(results); }
    private static void erase(File f) {
        File[] inside=Files.isSymbolicLink(f.toPath())?null:f.listFiles();
        if (inside!=null) for (File child:inside) erase(child);
        f.delete();
    }

    /** Versions before projects kept a single series and its results. */
    static void adopt(Context c) {
        File photos=c.getExternalFilesDir("photos"),run=new File(c.getFilesDir(),"run");
        String[] names=photos.list();
        if (names==null || names.length==0) return;
        Project p=create(c,false);
        p.photos().delete();
        if (!photos.renameTo(p.photos())) { p.delete();return; }
        p.results.mkdirs();
        if (run.exists()) run.renameTo(p.work());
    }
}
