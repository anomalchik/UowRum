package org.uowrum.app;

import android.content.Context;
import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.text.DateFormat;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Set;
import java.util.TreeSet;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

/** Photographs and a description in the shared data folder, results of the calculation in the private one. */
final class Project {
    private static final String FILE="project.uow";
    final String id;
    String name;
    final String mode; // as in the files of the desktop: object, turntable or environment
    final boolean table,scene;
    final Set<String> excluded=new TreeSet<>(); // names of photographs that are not used
    private final File folder,results;

    private Project(Context c,String id,String name,String mode) {
        this.id=id;this.name=name;this.mode=mode;
        table=mode.equals("turntable");
        scene=mode.equals("environment");
        folder=new File(root(c),id);
        results=new File(new File(c.getFilesDir(),"projects"),id);
    }

    private static File root(Context c) { return c.getExternalFilesDir("projects"); }
    File photos() { return new File(folder,"photos"); }
    File work() { return new File(results,"run"); }
    /** New masks that the user has not accepted yet. */
    File masks() { return new File(results,"masks"); }
    File quality() { return new File(results,"quality.json"); }
    File maskOf(File photo) { return maskIn(photos(),photo); }
    static File maskIn(File folder,File photo) {
        String name=photo.getName();
        return new File(folder,name.substring(0,name.lastIndexOf('.'))+"_msk.png");
    }
    /** Replaces all masks by the new ones. */
    void acceptMasks() throws IOException {
        for (File photo:list()) {
            File fresh=maskIn(masks(),photo);
            if (fresh.exists()) Files.copy(fresh.toPath(),maskOf(photo).toPath(),java.nio.file.StandardCopyOption.REPLACE_EXISTING);
            else maskOf(photo).delete();
        }
        discardMasks();
    }
    boolean masked() { for (File f:list()) if (maskOf(f).exists()) return true;return false; }
    void discardMasks() { erase(masks()); }

    static boolean isMask(String name) { return name.toLowerCase(Locale.ROOT).endsWith("_msk.png"); }
    List<File> list() {
        List<File> found=new ArrayList<>();
        File[] files=photos().listFiles((f,n) -> !isMask(n) && n.toLowerCase(Locale.ROOT).matches(".*\\.(jpe?g|png)"));
        if (files!=null) found.addAll(List.of(files));
        if (order==null) order=readOrder();
        Map<String,Integer> places=order;
        found.sort(Comparator.comparingInt((File f) -> places.getOrDefault(f.getName(),Integer.MAX_VALUE)).thenComparing(File::getName));
        return found;
    }

    /** Order of the photographs in the project they came with. */
    private Map<String,Integer> order;
    private Map<String,Integer> readOrder() {
        Map<String,Integer> places=new HashMap<>();
        File file=new File(folder,"order.json");
        if (file.exists()) try {
            JSONArray names=new JSONArray(new String(Files.readAllBytes(file.toPath()),StandardCharsets.UTF_8));
            for (int i=0;i<names.length();++i) places.put(names.getString(i),i);
        } catch (IOException|JSONException e) {
            android.util.Log.w("UowRum","Order",e);
        }
        return places;
    }

    /** Places of the cameras by names of the photographs: 1 found, -1 not found, 2 of an older set of photographs. */
    Map<String,Integer> poses() {
        Map<String,Integer> found=new HashMap<>();
        if (!new File(work(),"done-1").exists()) return found;
        try {
            JSONArray cameras=new JSONObject(new String(Files.readAllBytes(new File(work(),"poses/cameras.json").toPath()),StandardCharsets.UTF_8)).getJSONArray("cameras");
            for (int i=0;i<cameras.length();++i) {
                JSONObject camera=cameras.getJSONObject(i);
                found.put(camera.getString("file"),camera.getBoolean("registered")?1:-1);
            }
        } catch (IOException|JSONException e) {
            android.util.Log.w("UowRum","Cameras",e);
            return new HashMap<>();
        }
        Set<String> used=new HashSet<>();
        for (File f:list()) if (!excluded.contains(f.getName())) used.add(f.getName());
        if (!used.equals(found.keySet())) found.replaceAll((name,state) -> 2);
        return found;
    }

    static Project create(Context c,String mode) {
        long now=System.currentTimeMillis();
        String name=DateFormat.getDateTimeInstance(DateFormat.SHORT,DateFormat.SHORT).format(new Date(now));
        Project p=new Project(c,String.valueOf(now),name,mode);
        if (!p.photos().mkdirs()) throw new IllegalStateException(p.photos().getPath());
        p.save();
        return p;
    }

    /** A project from a file of the desktop program or of another phone. */
    static Project unpack(Context c,File source) {
        Project p=create(c,"object");
        try {
            String[] found=Core.unpack(source.getPath(),p.photos().getPath(),p.work().getPath(),c.getCacheDir().getPath(),Text.language(c));
            Project result=new Project(c,p.id,found[0],found[1]);
            for (int i=2;i<found.length;++i) result.excluded.add(found[i]);
            result.save();
            return result;
        } catch (RuntimeException e) {
            p.delete();
            throw e;
        }
    }
    /** The file to hand over. */
    File pack(Context c) {
        File folder=ShareProvider.folder(c);
        erase(folder);
        folder.mkdirs();
        String title=name.replaceAll("[\\\\/:*?\"<>|\\p{Cntrl}]","-").replaceAll("^[. ]+|[. ]+$","");
        File target=new File(folder,(title.isEmpty()?"UowRum":title)+".uwz");
        Core.pack(photos().getPath(),work().getPath(),mode,excluded.toArray(new String[0]),target.getPath(),c.getCacheDir().getPath(),Text.language(c));
        return target;
    }

    static Project find(Context c,String id) {
        // The identifier arrives in an intent and becomes a part of a path.
        if (id==null || !id.matches("[0-9]+")) return null;
        File file=new File(new File(root(c),id),FILE);
        if (!file.exists()) return null;
        try {
            JSONObject o=new JSONObject(new String(Core.read(file.getPath()),StandardCharsets.UTF_8));
            Project p=new Project(c,id,o.getString("name"),o.getString("mode"));
            JSONArray without=o.optJSONArray("excluded");
            for (int i=0;without!=null && i<without.length();++i) p.excluded.add(without.getString(i));
            return p;
        } catch (RuntimeException|JSONException e) {
            android.util.Log.w("UowRum","Project",e);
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
            JSONObject o=new JSONObject().put("name",name).put("mode",mode).put("excluded",new JSONArray(excluded));
            Core.write(new File(folder,FILE).getPath(),o.toString().getBytes(StandardCharsets.UTF_8));
        } catch (JSONException e) {
            throw new IllegalStateException(e);
        }
    }

    void delete() { erase(folder);erase(results); }
    private static void erase(File f) {
        File[] inside=Files.isSymbolicLink(f.toPath())?null:f.listFiles();
        if (inside!=null) for (File child:inside) erase(child);
        f.delete();
    }

    /** Brings what older versions left to the present form. */
    static void adopt(Context c) {
        String[] ids=root(c).list();
        if (ids!=null) for (String id:ids) try {
            Core.modernize(new File(root(c),id).getPath(),new File(new File(c.getFilesDir(),"projects"),id+"/run").getPath());
        } catch (RuntimeException e) {
            android.util.Log.w("UowRum","Project "+id,e);
        }
        // Versions before projects kept a single series and its results.
        File photos=c.getExternalFilesDir("photos"),run=new File(c.getFilesDir(),"run");
        String[] names=photos.list();
        if (names==null || names.length==0) return;
        Project p=create(c,"object");
        p.photos().delete();
        if (!photos.renameTo(p.photos())) { p.delete();return; }
        p.results.mkdirs();
        if (run.exists()) run.renameTo(p.work());
    }
}
