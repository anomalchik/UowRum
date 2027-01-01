package org.uowrum.app;

import android.content.Context;
import android.os.Handler;
import android.os.Looper;
import android.widget.Toast;
import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.file.Files;
import org.json.JSONException;
import org.json.JSONObject;

/** The neural network that finds objects: one file, installed in the settings. */
final class Network {
    interface Source { InputStream open() throws IOException; }

    private static volatile int percent=-1;

    /** Share of the running installation, -1 without one. */
    static int percent() { return percent; }
    private static File folder(Context c) { return new File(c.getFilesDir(),"models"); }
    private static JSONObject about(Context c) {
        Core.models(folder(c).getPath());
        try { return new JSONObject(Core.network()); } catch (JSONException e) { throw new IllegalStateException(e); }
    }
    static boolean ready(Context c) { return about(c).optBoolean("ready"); }
    static long megabytes(Context c) { return about(c).optLong("size")/1000000; }
    static void remove(Context c) { new File(folder(c),about(c).optString("name")).delete(); }

    static void download(Context c) {
        String address=about(c).optString("url");
        install(c,() -> {
            HttpURLConnection link=(HttpURLConnection)new URL(address).openConnection();
            link.setConnectTimeout(15000);
            link.setReadTimeout(30000);
            if (link.getResponseCode()!=200) throw new IOException("HTTP "+link.getResponseCode());
            return link.getInputStream();
        });
    }

    /** Brings the file from anywhere; the core checks it. */
    static void install(Context from,Source source) {
        if (percent>=0) return;
        percent=0;
        Context c=from.getApplicationContext();
        long size=about(c).optLong("size");
        new Thread(() -> {
            File file=new File(c.getCacheDir(),"network.tmp");
            String result;
            try (InputStream in=source.open();OutputStream out=Files.newOutputStream(file.toPath())) {
                if (in==null) throw new IOException(Text.get(c,"err_model_missing"));
                byte[] part=new byte[1<<16];
                long got=0;
                // A longer file is not the right one; the core refuses it.
                for (int n;got<=size && (n=in.read(part))>0;) {
                    out.write(part,0,n);
                    got+=n;
                    percent=(int)Math.min(100,100*got/size);
                }
                out.flush();
                Core.install(file.getPath(),Text.language(c));
                result=Text.get(c,"model_installed");
            } catch (IOException e) {
                result=Text.get(c,"err_download",e.getMessage());
            } catch (RuntimeException e) {
                result=e.getMessage();
            }
            file.delete();
            percent=-1;
            String message=result;
            new Handler(Looper.getMainLooper()).post(() -> Toast.makeText(c,message,Toast.LENGTH_LONG).show());
        },"network").start();
    }
}
